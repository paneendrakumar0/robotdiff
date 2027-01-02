"""Pure-Python self-collision and pairwise clearance detection using convex GJK."""

from __future__ import annotations

import fnmatch
import math
from collections import deque
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

from robotdiff.kinematics import (
    KinematicsSummary,
    compute_kinematics,
    geometry_to_trimesh,
    se3_from_xyz_rpy,
)
from robotdiff.models import Geometry, GeometryKind, JointType, Link, RobotModel

_TOL = 1e-7
_PENETRATION_MARGIN = 1e-5


@dataclass(slots=True)
class CollisionPair:
    """Detected overlapping pair of non-adjacent links."""

    link_a: str
    link_b: str
    min_distance_m: float = 0.0

    @property
    def pair_key(self) -> tuple[str, str]:
        if self.link_a <= self.link_b:
            return (self.link_a, self.link_b)
        return (self.link_b, self.link_a)


@dataclass(slots=True)
class SelfCollisionResult:
    """Self-collision and minimum clearance summary for a robot configuration."""

    colliding_pairs: list[CollisionPair] = field(default_factory=list)
    min_clearance_m: float | None = None
    checked_pairs_count: int = 0
    pair_distances: dict[tuple[str, str], float] = field(default_factory=dict)


@dataclass(slots=True)
class _ConvexShape:
    kind: GeometryKind
    rot: NDArray[np.float64]
    trans: NDArray[np.float64]
    aabb_min: NDArray[np.float64]
    aabb_max: NDArray[np.float64]
    half_extents: tuple[float, float, float] | None = None
    radius: float | None = None
    half_length: float | None = None
    hull_verts_local: NDArray[np.float64] | None = None

    def support(self, direction_world: NDArray[np.float64]) -> NDArray[np.float64]:
        d_loc = self.rot.T @ direction_world
        if self.kind == GeometryKind.BOX and self.half_extents is not None:
            hx, hy, hz = self.half_extents
            s_loc = np.array(
                [
                    hx if d_loc[0] >= 0.0 else -hx,
                    hy if d_loc[1] >= 0.0 else -hy,
                    hz if d_loc[2] >= 0.0 else -hz,
                ],
                dtype=np.float64,
            )
        elif self.kind == GeometryKind.SPHERE and self.radius is not None:
            norm = float(np.linalg.norm(d_loc))
            s_loc = (
                (self.radius / norm) * d_loc
                if norm > 1e-12
                else np.array([self.radius, 0.0, 0.0], dtype=np.float64)
            )
        elif (
            self.kind == GeometryKind.CYLINDER
            and self.radius is not None
            and self.half_length is not None
        ):
            rho = math.hypot(float(d_loc[0]), float(d_loc[1]))
            if rho > 1e-12:
                sx = (self.radius / rho) * float(d_loc[0])
                sy = (self.radius / rho) * float(d_loc[1])
            else:
                sx, sy = self.radius, 0.0
            sz = self.half_length if d_loc[2] >= 0.0 else -self.half_length
            s_loc = np.array([sx, sy, sz], dtype=np.float64)
        elif (
            self.kind == GeometryKind.CAPSULE
            and self.radius is not None
            and self.half_length is not None
        ):
            norm = float(np.linalg.norm(d_loc))
            s_loc = (
                (self.radius / norm) * d_loc
                if norm > 1e-12
                else np.array([self.radius, 0.0, 0.0], dtype=np.float64)
            )
            s_loc[2] += self.half_length if d_loc[2] >= 0.0 else -self.half_length
        elif self.hull_verts_local is not None and len(self.hull_verts_local) > 0:
            idx = int(np.argmax(self.hull_verts_local @ d_loc))
            s_loc = self.hull_verts_local[idx]
        else:
            s_loc = np.zeros(3, dtype=np.float64)

        return self.rot @ s_loc + self.trans


def check_self_collisions(
    model: RobotModel,
    *,
    kinematics: KinematicsSummary | None = None,
    joint_positions: Mapping[str, float] | None = None,
    base_transform: ArrayLike | None = None,
    ignore_links: Iterable[str] = (),
    ignore_pairs: Iterable[tuple[str, str]] = (),
    compute_clearance: bool = True,
) -> SelfCollisionResult:
    """Check pairwise self-collisions across non-adjacent links at a robot pose."""
    kin = (
        kinematics
        if kinematics is not None
        else compute_kinematics(
            model, joint_positions=joint_positions, base_transform=base_transform
        )
    )

    ignore_patterns = [str(p) for p in ignore_links]
    ignored_pair_set = {
        (a, b) if a <= b else (b, a) for a, b in ignore_pairs
    }
    adjacent_pairs = _adjacent_and_fixed_cluster_pairs(model)

    link_shapes: dict[str, list[_ConvexShape]] = {}
    link_names: list[str] = []
    for lname, link in model.links.items():
        if (
            any(fnmatch.fnmatchcase(lname, pat) for pat in ignore_patterns)
            or lname not in kin.link_transforms
        ):
            continue
        shapes = _build_link_shapes(link, kin.link_transforms[lname])
        if shapes:
            link_shapes[lname] = shapes
            link_names.append(lname)

    colliding_pairs: list[CollisionPair] = []
    pair_distances: dict[tuple[str, str], float] = {}
    min_clearance: float | None = None
    checked_count = 0

    for i in range(len(link_names)):
        la = link_names[i]
        shapes_a = link_shapes[la]
        for j in range(i + 1, len(link_names)):
            lb = link_names[j]
            key = (la, lb) if la <= lb else (lb, la)
            if key in adjacent_pairs or key in ignored_pair_set:
                continue

            checked_count += 1
            shapes_b = link_shapes[lb]
            pair_colliding = False
            pair_min_dist: float | None = None

            for sa in shapes_a:
                for sb in shapes_b:
                    aabb_gap = _aabb_distance(sa.aabb_min, sa.aabb_max, sb.aabb_min, sb.aabb_max)
                    if aabb_gap > 0.0:
                        if not compute_clearance:
                            continue
                        if pair_min_dist is not None and aabb_gap >= pair_min_dist:
                            continue

                    collides, dist = _gjk_distance(sa, sb)
                    if collides:
                        pair_colliding = True
                        pair_min_dist = 0.0
                        break
                    if pair_min_dist is None or dist < pair_min_dist:
                        pair_min_dist = dist
                if pair_colliding:
                    break

            if pair_colliding:
                colliding_pairs.append(
                    CollisionPair(link_a=key[0], link_b=key[1], min_distance_m=0.0)
                )
                pair_distances[key] = 0.0
                min_clearance = 0.0
            elif pair_min_dist is not None:
                pair_distances[key] = float(pair_min_dist)
                if min_clearance is None or pair_min_dist < min_clearance:
                    min_clearance = pair_min_dist

    return SelfCollisionResult(
        colliding_pairs=colliding_pairs,
        min_clearance_m=min_clearance,
        checked_pairs_count=checked_count,
        pair_distances=pair_distances,
    )


def _adjacent_and_fixed_cluster_pairs(model: RobotModel) -> set[tuple[str, str]]:
    pairs: set[tuple[str, str]] = set()
    fixed_adj: dict[str, list[str]] = {name: [] for name in model.links}

    for joint in model.joints.values():
        a, b = joint.parent, joint.child
        key = (a, b) if a <= b else (b, a)
        pairs.add(key)
        if joint.joint_type == JointType.FIXED and a in fixed_adj and b in fixed_adj:
            fixed_adj[a].append(b)
            fixed_adj[b].append(a)

    # Links welded together by chains of fixed joints form rigid clusters.
    visited: set[str] = set()
    for start in model.links:
        if start in visited:
            continue
        cluster: list[str] = []
        queue: deque[str] = deque([start])
        visited.add(start)
        while queue:
            curr = queue.popleft()
            cluster.append(curr)
            for nxt in fixed_adj.get(curr, ()):
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append(nxt)
        if len(cluster) > 1:
            for i in range(len(cluster)):
                for j in range(i + 1, len(cluster)):
                    ca, cb = cluster[i], cluster[j]
                    pairs.add((ca, cb) if ca <= cb else (cb, ca))
    return pairs


def _build_link_shapes(link: Link, t_link: NDArray[np.float64]) -> list[_ConvexShape]:
    geoms = link.collisions if link.collisions else link.visuals
    shapes: list[_ConvexShape] = []
    for geom in geoms:
        shape = _geometry_to_convex_shape(geom, t_link)
        if shape is not None:
            shapes.append(shape)
    return shapes


def _geometry_to_convex_shape(
    geom: Geometry,
    t_link: NDArray[np.float64],
) -> _ConvexShape | None:
    t_geom = t_link @ se3_from_xyz_rpy(geom.origin_xyz, geom.origin_rpy)
    rot = t_geom[:3, :3].copy()
    trans = t_geom[:3, 3].copy()

    if geom.kind == GeometryKind.BOX and geom.size is not None:
        hx = max(abs(geom.size[0]) * 0.5 - _PENETRATION_MARGIN, 0.0)
        hy = max(abs(geom.size[1]) * 0.5 - _PENETRATION_MARGIN, 0.0)
        hz = max(abs(geom.size[2]) * 0.5 - _PENETRATION_MARGIN, 0.0)
        half_ext = np.abs(rot) @ np.array([hx, hy, hz], dtype=np.float64)
        return _ConvexShape(
            kind=GeometryKind.BOX,
            rot=rot,
            trans=trans,
            aabb_min=trans - half_ext,
            aabb_max=trans + half_ext,
            half_extents=(hx, hy, hz),
        )

    if geom.kind == GeometryKind.SPHERE and geom.radius is not None:
        r = max(abs(geom.radius) - _PENETRATION_MARGIN, 0.0)
        ext = np.array([r, r, r], dtype=np.float64)
        return _ConvexShape(
            kind=GeometryKind.SPHERE,
            rot=rot,
            trans=trans,
            aabb_min=trans - ext,
            aabb_max=trans + ext,
            radius=r,
        )

    if geom.kind == GeometryKind.CYLINDER and geom.radius is not None and geom.length is not None:
        r = max(abs(geom.radius) - _PENETRATION_MARGIN, 0.0)
        hl = max(abs(geom.length) * 0.5 - _PENETRATION_MARGIN, 0.0)
        half_ext = np.array(
            [
                hl * abs(rot[k, 2]) + r * math.hypot(float(rot[k, 0]), float(rot[k, 1]))
                for k in range(3)
            ],
            dtype=np.float64,
        )
        return _ConvexShape(
            kind=GeometryKind.CYLINDER,
            rot=rot,
            trans=trans,
            aabb_min=trans - half_ext,
            aabb_max=trans + half_ext,
            radius=r,
            half_length=hl,
        )

    if geom.kind == GeometryKind.CAPSULE and geom.radius is not None and geom.length is not None:
        r = max(abs(geom.radius) - _PENETRATION_MARGIN, 0.0)
        hl = abs(geom.length) * 0.5
        half_ext = np.array([hl * abs(rot[k, 2]) + r for k in range(3)], dtype=np.float64)
        return _ConvexShape(
            kind=GeometryKind.CAPSULE,
            rot=rot,
            trans=trans,
            aabb_min=trans - half_ext,
            aabb_max=trans + half_ext,
            radius=r,
            half_length=hl,
        )

    if geom.kind == GeometryKind.MESH and geom.mesh_exists:
        try:
            mesh = geometry_to_trimesh(geom)
            if mesh is not None and len(mesh.vertices) > 0:
                hull_verts = np.asarray(mesh.convex_hull.vertices, dtype=np.float64)
                world_verts = (rot @ hull_verts.T).T + trans
                return _ConvexShape(
                    kind=GeometryKind.MESH,
                    rot=rot,
                    trans=trans,
                    aabb_min=world_verts.min(axis=0),
                    aabb_max=world_verts.max(axis=0),
                    hull_verts_local=hull_verts,
                )
        except Exception:
            return None

    return None


def _aabb_distance(
    a_min: NDArray[np.float64],
    a_max: NDArray[np.float64],
    b_min: NDArray[np.float64],
    b_max: NDArray[np.float64],
) -> float:
    gap = np.maximum(0.0, np.maximum(a_min - b_max, b_min - a_max))
    return float(np.linalg.norm(gap))


def _gjk_distance(a: _ConvexShape, b: _ConvexShape) -> tuple[bool, float]:
    """Compute whether shapes a and b intersect and their minimum separation distance."""
    if a.kind == GeometryKind.SPHERE and b.kind == GeometryKind.SPHERE:
        ra = a.radius or 0.0
        rb = b.radius or 0.0
        dist = float(np.linalg.norm(a.trans - b.trans)) - (ra + rb)
        return (dist <= 0.0, max(dist, 0.0))

    d = b.trans - a.trans
    if float(np.linalg.norm(d)) < 1e-12:
        d = np.array([1.0, 0.0, 0.0], dtype=np.float64)

    w0 = a.support(d) - b.support(-d)
    simplex: list[NDArray[np.float64]] = [w0]
    v = w0.copy()

    for _ in range(48):
        v_sq = float(np.dot(v, v))
        if v_sq < 1e-14:
            return True, 0.0
        search_dir = -v
        w = a.support(search_dir) - b.support(-search_dir)
        # Near contact, a coarse absolute threshold can stop before a shallow
        # penetration is enclosed by the simplex (a false negative collision).
        if v_sq - float(np.dot(v, w)) <= 1e-12 * max(v_sq, 1.0):
            return False, math.sqrt(v_sq)
        if any(float(np.linalg.norm(w - s)) < 1e-10 for s in simplex):
            return False, math.sqrt(v_sq)

        simplex.append(w)
        inside, simplex, v = _reduce_simplex(simplex)
        if inside:
            return True, 0.0

    return False, float(np.linalg.norm(v))


def _reduce_simplex(
    simplex: list[NDArray[np.float64]],
) -> tuple[bool, list[NDArray[np.float64]], NDArray[np.float64]]:
    n = len(simplex)
    if n == 1:
        return False, simplex, simplex[0]
    if n == 2:
        a, b = simplex[1], simplex[0]
        ab = b - a
        denom = float(np.dot(ab, ab))
        if denom < 1e-14:
            return False, [a], a
        t = float(np.clip(-np.dot(a, ab) / denom, 0.0, 1.0))
        if t <= 0.0:
            return False, [a], a
        if t >= 1.0:
            return False, [b], b
        return False, [b, a], a + t * ab
    if n == 3:
        c, b, a = simplex[0], simplex[1], simplex[2]
        keep, closest = _closest_on_triangle(a, b, c)
        return False, list(reversed(keep)), closest

    # n == 4: tetrahedron with newest vertex a = simplex[3]
    d, c, b, a = simplex[0], simplex[1], simplex[2], simplex[3]
    if _origin_in_tetrahedron(a, b, c, d):
        return True, simplex, np.zeros(3, dtype=np.float64)

    best_dist_sq = float("inf")
    best_keep: list[NDArray[np.float64]] = [a]
    best_pt = a
    for tri in ((a, b, c), (a, c, d), (a, d, b)):
        keep, pt = _closest_on_triangle(*tri)
        dist_sq = float(np.dot(pt, pt))
        if dist_sq < best_dist_sq:
            best_dist_sq = dist_sq
            best_keep = keep
            best_pt = pt
    return False, list(reversed(best_keep)), best_pt


def _closest_on_triangle(
    a: NDArray[np.float64],
    b: NDArray[np.float64],
    c: NDArray[np.float64],
) -> tuple[list[NDArray[np.float64]], NDArray[np.float64]]:
    """Return minimal active vertices and closest point on triangle abc to the origin."""
    ab = b - a
    ac = c - a
    ap = -a

    d1 = float(np.dot(ab, ap))
    d2 = float(np.dot(ac, ap))
    if d1 <= 0.0 and d2 <= 0.0:
        return [a], a

    bp = -b
    d3 = float(np.dot(ab, bp))
    d4 = float(np.dot(ac, bp))
    if d3 >= 0.0 and d4 <= d3:
        return [b], b

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        v = d1 / (d1 - d3)
        return [a, b], a + v * ab

    cp = -c
    d5 = float(np.dot(ab, cp))
    d6 = float(np.dot(ac, cp))
    if d6 >= 0.0 and d5 <= d6:
        return [c], c

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        w = d2 / (d2 - d6)
        return [a, c], a + w * ac

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return [b, c], b + w * (c - b)

    denom = 1.0 / (va + vb + vc)
    v = vb * denom
    w = vc * denom
    return [a, b, c], a + ab * v + ac * w


def _origin_in_tetrahedron(
    a: NDArray[np.float64],
    b: NDArray[np.float64],
    c: NDArray[np.float64],
    d: NDArray[np.float64],
) -> bool:
    # Test barycentric coordinates in one orientation. Face-sign products can
    # underflow for an almost coplanar simplex and incorrectly accept a remote
    # origin as enclosed (a false collision for separated mesh hulls).
    u, v, w = a - d, b - d, c - d
    cross_vw = np.cross(v, w)
    det = float(np.dot(u, cross_vw))
    scale = float(np.linalg.norm(u) * np.linalg.norm(v) * np.linalg.norm(w))
    if scale == 0.0 or abs(det) <= 1e-12 * scale:
        return False
    target = -d
    weights = (
        float(np.dot(target, cross_vw)) / det,
        float(np.dot(u, np.cross(target, w))) / det,
        float(np.dot(u, np.cross(v, target))) / det,
    )
    last = 1.0 - sum(weights)
    return all(-1e-10 <= value <= 1.0 + 1e-10 for value in (*weights, last))
