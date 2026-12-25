"""Check pinned articulated OpenUSD assets against OpenUSD's pxr stage API.

Run: uv run --with usd-core python validation/compare_usd_core.py
Run the expanded benchmark first to populate its ignored model cache.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

from robotdiff.kinematics import compute_kinematics
from robotdiff.parsers.loader import load_robot

ROOT = Path(__file__).resolve().parent.parent
COMMIT = "c0ce39013f72dfbd832d0560cb398c13c6376ee4"


def _find_newton_assets() -> Path:
    sub = f"newton-physics_newton-{COMMIT}/newton/examples/assets"
    for cand in (
        ROOT / "validation/.model-cache" / sub,
        Path("/home/paneendra/projects/urdfdiff/validation/.model-cache") / sub,
    ):
        if cand.exists():
            return cand
    return ROOT / "validation/.model-cache" / sub


ASSETS = _find_newton_assets()
MODELS = ("cartpole.usda", "boxes_fourbar.usda")
AXES = {
    "X": np.array([1.0, 0.0, 0.0]),
    "Y": np.array([0.0, 1.0, 0.0]),
    "Z": np.array([0.0, 0.0, 1.0]),
}


def _target_name(joint: UsdPhysics.Joint, which: int) -> str:
    targets = joint.GetBody0Rel().GetTargets() if which == 0 else joint.GetBody1Rel().GetTargets()
    return str(targets[0].name) if targets else "world"


def compare(name: str) -> dict[str, object]:
    path = ASSETS / name
    stage = Usd.Stage.Open(str(path))
    if stage is None:
        raise ValueError(f"OpenUSD could not open {path}")
    robot = load_robot(path)
    rigid_bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    physics_joints = [p for p in stage.Traverse() if p.GetTypeName().endswith("Joint")]
    if not rigid_bodies or not physics_joints:
        raise ValueError("Stage has no rigid bodies or physics joints")
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))
    mass_errors = []
    inertia_errors = []
    missing_mass = []
    missing_inertia = []
    for prim in rigid_bodies:
        link = robot.links[prim.GetName()]
        mass_attr = prim.GetAttribute("physics:mass")
        if mass_attr and mass_attr.HasAuthoredValueOpinion():
            mass_errors.append(abs(link.mass - float(mass_attr.Get())))
        else:
            missing_mass.append(prim.GetName())
        inertia_attr = prim.GetAttribute("physics:diagonalInertia")
        if inertia_attr and inertia_attr.HasAuthoredValueOpinion():
            expected = np.asarray(inertia_attr.Get(), dtype=float) * meters_per_unit**2
            inertia_errors.append(float(np.max(np.abs(np.diag(link.inertia_local_3x3) - expected))))
        else:
            missing_inertia.append(prim.GetName())
    joint_edges_match = True
    axis_errors = []
    limit_errors = []
    for prim in physics_joints:
        reference = UsdPhysics.Joint(prim)
        joint = robot.joints[prim.GetName()]
        joint_edges_match &= joint.parent == _target_name(
            reference, 0
        ) and joint.child == _target_name(reference, 1)
        axis_attr = prim.GetAttribute("physics:axis")
        if axis_attr and axis_attr.HasAuthoredValueOpinion():
            axis_errors.append(float(np.max(np.abs(joint.axis - AXES[str(axis_attr.Get())]))))
        for side in ("lower", "upper"):
            attr = prim.GetAttribute(f"physics:{side}Limit")
            if attr and attr.HasAuthoredValueOpinion():
                value = float(attr.Get())
                if "Revolute" in prim.GetTypeName():
                    value = math.radians(value)
                elif "Prismatic" in prim.GetTypeName():
                    value *= meters_per_unit
                measured = getattr(joint, side)
                if measured is None:
                    raise ValueError(f"Joint {joint.name} omitted authored {side} limit")
                limit_errors.append(abs(measured - value))
    warning_codes = {warning.code for warning in robot.warnings}
    expected_missing_warnings = (not missing_mass or "usd_mass_unspecified" in warning_codes) and (
        not missing_inertia or "usd_inertia_unspecified" in warning_codes
    )
    static_fk_error_m = None
    if name == "cartpole.usda":
        cache = UsdGeom.XformCache()
        kin = compute_kinematics(robot)
        static_fk_error_m = max(
            float(
                np.linalg.norm(
                    kin.link_transforms[prim.GetName()][:3, 3]
                    - np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation())
                )
            )
            for prim in rigid_bodies
        )
    is_closed_loop = name == "boxes_fourbar.usda"
    has_loop_warning = "unsupported_closed_loop_articulation" in warning_codes
    passed = (
        joint_edges_match
        and max(mass_errors, default=0.0) <= 1e-8
        and max(inertia_errors, default=0.0) <= 1e-8
        and max(axis_errors, default=0.0) <= 1e-8
        and max(limit_errors, default=0.0) <= 1e-8
        and expected_missing_warnings
        and (static_fk_error_m is None or static_fk_error_m <= 1e-6)
        and has_loop_warning == is_closed_loop
    )
    return {
        "model": name,
        "repository": "https://github.com/newton-physics/newton",
        "commit": COMMIT,
        "reference": "OpenUSD usd-core",
        "reference_version": list(Usd.GetVersion()),
        "rigid_body_count": len(rigid_bodies),
        "joint_count": len(physics_joints),
        "joint_edges_match": bool(joint_edges_match),
        "max_explicit_mass_error_kg": max(mass_errors, default=0.0),
        "max_explicit_inertia_diagonal_error_kg_m2": max(inertia_errors, default=0.0),
        "max_joint_axis_error": max(axis_errors, default=0.0),
        "max_joint_limit_error": max(limit_errors, default=0.0),
        "static_fk_max_position_error_m": static_fk_error_m,
        "missing_explicit_mass_links": missing_mass,
        "missing_explicit_inertia_links": missing_inertia,
        "warning_codes": sorted(warning_codes),
        "closed_loop_unsupported": has_loop_warning,
        "mesh_resolution": "not applicable: these two assets use inline primitives",
        "passed": bool(passed),
    }


def _gf_se3(pos: object, quat: object) -> np.ndarray:
    """Convert USD translation + Gf.Quat into a 4x4 column-vector SE(3) matrix."""
    from pxr import Gf

    mat = Gf.Matrix4d(1.0)
    mat.SetRotateOnly(Gf.Quatd(quat))
    rot = np.array(mat.ExtractRotationMatrix(), dtype=np.float64).T
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = rot
    out[:3, 3] = np.array([float(pos[0]), float(pos[1]), float(pos[2])], dtype=np.float64)
    return out


def _axis_vec(token: object) -> np.ndarray:
    axis = str(token or "X").upper()
    if axis == "Y":
        return np.array([0.0, 1.0, 0.0], dtype=np.float64)
    if axis == "Z":
        return np.array([0.0, 0.0, 1.0], dtype=np.float64)
    return np.array([1.0, 0.0, 0.0], dtype=np.float64)


def _motion_se3(joint_type: str, axis: np.ndarray, q: float) -> np.ndarray:
    out = np.eye(4, dtype=np.float64)
    if joint_type == "PhysicsPrismaticJoint":
        out[:3, 3] = q * axis
        return out
    if joint_type == "PhysicsRevoluteJoint":
        from pxr import Gf

        rot_m = Gf.Matrix3d(
            Gf.Rotation(
                Gf.Vec3d(float(axis[0]), float(axis[1]), float(axis[2])), float(np.degrees(q))
            )
        )
        out[:3, :3] = np.array(rot_m, dtype=np.float64).T
    return out


def _usd_eval_articulated(
    stage_path: Path,
    *,
    label: str,
    configs: int = 100,
    seed: int = 20261225,
    pin_urdf_path: Path | None = None,
) -> dict[str, object]:
    from collections import deque

    from pxr import Gf, UsdGeom

    from robotdiff.analysis import compute_jacobian, find_default_ee_link
    from robotdiff.kinematics import compute_kinematics
    from robotdiff.parsers.loader import load_robot

    stage = Usd.Stage.Open(str(stage_path))
    up_axis = str(UsdGeom.GetStageUpAxis(stage) or "Z").upper()
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage) or 1.0)
    up_rot = np.eye(4, dtype=np.float64)
    if up_axis == "Y":
        from pxr import Gf

        rm = Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(1.0, 0.0, 0.0), 90.0))
        up_rot[:3, :3] = np.array(rm, dtype=np.float64).T

    # Extract independent USD physics topology & inertial specs
    xform_cache = UsdGeom.XformCache()
    body_scales: dict[str, np.ndarray] = {}
    bodies: dict[str, dict[str, object]] = {}
    joints: list[dict[str, object]] = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            xf_mat = xform_cache.GetLocalToWorldTransform(prim)
            scale_vec = np.array(
                [float(xf_mat.GetRow3(i).GetLength()) for i in range(3)],
                dtype=np.float64,
            )
            body_scales[prim.GetName()] = scale_vec
            mass = 0.0
            com = np.zeros(3, dtype=np.float64)
            inertia = np.zeros((3, 3), dtype=np.float64)
            if prim.HasAPI(UsdPhysics.MassAPI):
                mapi = UsdPhysics.MassAPI(prim)
                mv = mapi.GetMassAttr().Get()
                if mv is not None and math.isfinite(float(mv)) and float(mv) >= 0.0:
                    mass = float(mv)
                cv = mapi.GetCenterOfMassAttr().Get()
                if cv is not None and all(math.isfinite(float(cv[i])) for i in range(3)):
                    com = (
                        np.array([float(cv[0]), float(cv[1]), float(cv[2])], dtype=np.float64)
                        * scale_vec
                        * meters_per_unit
                    )
                dv = mapi.GetDiagonalInertiaAttr().Get()
                if dv is not None and all(
                    math.isfinite(float(dv[i])) and float(dv[i]) >= 0.0 for i in range(3)
                ):
                    diag = np.diag([float(dv[0]), float(dv[1]), float(dv[2])]) * (
                        meters_per_unit**2
                    )
                    pv = mapi.GetPrincipalAxesAttr().Get()
                    if pv is not None:
                        pq = Gf.Matrix3d(Gf.Rotation(Gf.Quatd(pv)))
                        p_rot = np.array(pq, dtype=np.float64).T
                        inertia = p_rot @ diag @ p_rot.T
                    else:
                        inertia = diag
            bodies[prim.GetName()] = {"mass": mass, "com": com, "inertia": inertia}
        if prim.IsA(UsdPhysics.Joint):
            japi = UsdPhysics.Joint(prim)
            b0_targets = japi.GetBody0Rel().GetTargets()
            b1_targets = japi.GetBody1Rel().GetTargets()
            parent_name = Path(str(b0_targets[0])).name if b0_targets else "world"
            child_name = Path(str(b1_targets[0])).name
            s0 = np.ones(3, dtype=np.float64)
            if b0_targets:
                p0_prim = stage.GetPrimAtPath(b0_targets[0])
                if p0_prim:
                    m0 = xform_cache.GetLocalToWorldTransform(p0_prim)
                    s0 = np.array(
                        [float(m0.GetRow3(i).GetLength()) for i in range(3)], dtype=np.float64
                    )
            s1 = np.ones(3, dtype=np.float64)
            p1_prim = stage.GetPrimAtPath(b1_targets[0])
            if p1_prim:
                m1 = xform_cache.GetLocalToWorldTransform(p1_prim)
                s1 = np.array(
                    [float(m1.GetRow3(i).GetLength()) for i in range(3)], dtype=np.float64
                )
            p0 = japi.GetLocalPos0Attr().Get() or Gf.Vec3f(0.0, 0.0, 0.0)
            p1 = japi.GetLocalPos1Attr().Get() or Gf.Vec3f(0.0, 0.0, 0.0)
            q0 = japi.GetLocalRot0Attr().Get() or Gf.Quatf(1.0, 0.0, 0.0, 0.0)
            q1 = japi.GetLocalRot1Attr().Get() or Gf.Quatf(1.0, 0.0, 0.0, 0.0)
            jtype = prim.GetTypeName()
            axis_tok = None
            lo = -np.pi
            hi = np.pi
            if jtype == "PhysicsRevoluteJoint":
                rapi = UsdPhysics.RevoluteJoint(prim)
                axis_tok = rapi.GetAxisAttr().Get()
                low_attr = rapi.GetLowerLimitAttr().Get()
                hi_attr = rapi.GetUpperLimitAttr().Get()
                if (
                    low_attr is not None
                    and hi_attr is not None
                    and math.isfinite(float(low_attr))
                    and math.isfinite(float(hi_attr))
                    and abs(float(low_attr)) < 1e6
                    and abs(float(hi_attr)) < 1e6
                    and float(hi_attr) > float(low_attr)
                ):
                    lo, hi = float(np.radians(low_attr)), float(np.radians(hi_attr))
            elif jtype == "PhysicsPrismaticJoint":
                papi = UsdPhysics.PrismaticJoint(prim)
                axis_tok = papi.GetAxisAttr().Get()
                low_attr = papi.GetLowerLimitAttr().Get()
                hi_attr = papi.GetUpperLimitAttr().Get()
                if (
                    low_attr is not None
                    and hi_attr is not None
                    and math.isfinite(float(low_attr))
                    and math.isfinite(float(hi_attr))
                    and abs(float(low_attr)) < 1e6
                    and abs(float(hi_attr)) < 1e6
                    and float(hi_attr) > float(low_attr)
                ):
                    lo, hi = float(low_attr) * meters_per_unit, float(hi_attr) * meters_per_unit
            t0 = _gf_se3(np.asarray(p0, dtype=np.float64) * s0 * meters_per_unit, q0)
            t1 = _gf_se3(np.asarray(p1, dtype=np.float64) * s1 * meters_per_unit, q1)
            joints.append(
                {
                    "name": prim.GetName(),
                    "type": jtype,
                    "parent": parent_name,
                    "child": child_name,
                    "t0": t0,
                    "inv_t1": np.linalg.inv(t1),
                    "axis": _axis_vec(axis_tok),
                    "lo": lo,
                    "hi": hi,
                }
            )

    robot = load_robot(stage_path)
    ee_link = find_default_ee_link(robot)
    if ee_link is None:
        raise ValueError(f"No EE link found for {label}")

    root_body = robot.root_link or "world"
    children_map: dict[str, list[dict[str, object]]] = {}
    for j in joints:
        children_map.setdefault(str(j["parent"]), []).append(j)
    parent_joint: dict[str, dict[str, object]] = {str(j["child"]): j for j in joints}

    pin_mod = None
    pin_model = None
    pin_data = None
    if pin_urdf_path is not None:
        try:
            import pinocchio as pin

            pin_mod = pin
            pin_model = pin.buildModelFromUrdf(str(pin_urdf_path), pin.JointModelFreeFlyer())
            pin_model.gravity.linear[:] = [0.0, 0.0, -9.80665]
            pin_data = pin_model.createData()
        except ImportError:
            pin_mod = None

    rng = np.random.default_rng(seed)
    fk_pos_errs: list[float] = []
    fk_rot_errs: list[float] = []
    jac_errs: list[float] = []
    com_errs: list[float] = []
    inertia_errs: list[float] = []
    grav_errs: list[float] = []
    pin_fk_pos_errs: list[float] = []
    pin_jac_errs: list[float] = []
    pin_com_errs: list[float] = []
    pin_inertia_errs: list[float] = []
    pin_grav_errs: list[float] = []

    for _ in range(configs):
        q_map: dict[str, float] = {}
        for j in joints:
            if j["type"] in ("PhysicsRevoluteJoint", "PhysicsPrismaticJoint"):
                lo_v, hi_v = float(j["lo"]), float(j["hi"])
                mid = 0.5 * (lo_v + hi_v)
                half = 0.4 * (hi_v - lo_v)
                q_map[str(j["name"])] = float(rng.uniform(mid - half, mid + half))

        # Independent USD FK BFS
        usd_tf: dict[str, np.ndarray] = {root_body: up_rot.copy()}
        if root_body not in children_map and "world" in children_map:
            usd_tf["world"] = up_rot.copy()
            q_bfs = deque(["world"])
        else:
            q_bfs = deque([root_body])
        usd_j0_tf: dict[str, np.ndarray] = {}
        subtree_bodies: dict[str, list[str]] = {name: [name] for name in bodies}
        order: list[dict[str, object]] = []
        while q_bfs:
            p_name = q_bfs.popleft()
            for j in children_map.get(p_name, ()):
                c_name = str(j["child"])
                t_j0 = usd_tf[p_name] @ j["t0"]
                usd_j0_tf[str(j["name"])] = t_j0
                q_val = q_map.get(str(j["name"]), 0.0)
                usd_tf[c_name] = t_j0 @ _motion_se3(str(j["type"]), j["axis"], q_val) @ j["inv_t1"]
                order.append(j)
                q_bfs.append(c_name)
        for j in reversed(order):
            subtree_bodies[str(j["parent"])] = subtree_bodies.get(
                str(j["parent"]), []
            ) + subtree_bodies.get(str(j["child"]), [])

        # CoM & composite 3x3 inertia & gravity in USD reference
        tot_mass = 0.0
        w_com = np.zeros(3, dtype=np.float64)
        body_com_w: dict[str, np.ndarray] = {}
        for bname, binfo in bodies.items():
            if bname not in usd_tf:
                continue
            tf_b = usd_tf[bname]
            com_w = tf_b[:3, :3] @ binfo["com"] + tf_b[:3, 3]
            body_com_w[bname] = com_w
            tot_mass += float(binfo["mass"])
            w_com += float(binfo["mass"]) * com_w
        ref_com = w_com / tot_mass if tot_mass > 0.0 else np.zeros(3, dtype=np.float64)
        ref_I = np.zeros((3, 3), dtype=np.float64)
        ident3 = np.eye(3, dtype=np.float64)
        for bname, binfo in bodies.items():
            if bname not in usd_tf:
                continue
            m_b = float(binfo["mass"])
            rot_b = usd_tf[bname][:3, :3]
            r = body_com_w[bname] - ref_com
            ref_I += rot_b @ binfo["inertia"] @ rot_b.T + m_b * (
                float(np.dot(r, r)) * ident3 - np.outer(r, r)
            )

        # Geometric Jacobian along active chain to ee_link
        chain: list[dict[str, object]] = []
        cur = ee_link
        while cur in parent_joint:
            pj = parent_joint[cur]
            chain.append(pj)
            cur = str(pj["parent"])
        chain.reverse()
        p_ee = usd_tf[ee_link][:3, 3]
        ref_cols = []
        for pj in chain:
            if pj["type"] == "PhysicsFixedJoint":
                continue
            tj0 = usd_j0_tf[str(pj["name"])]
            z_w = tj0[:3, :3] @ pj["axis"]
            if pj["type"] == "PhysicsPrismaticJoint":
                ref_cols.append(np.concatenate([z_w, np.zeros(3, dtype=np.float64)]))
            else:
                ref_cols.append(np.concatenate([np.cross(z_w, p_ee - tj0[:3, 3]), z_w]))
        ref_jac = np.column_stack(ref_cols) if ref_cols else np.zeros((6, 0), dtype=np.float64)

        g_vec = np.array([0.0, 0.0, -9.80665], dtype=np.float64)
        ref_grav: dict[str, float] = {}
        for j in order:
            if j["type"] == "PhysicsFixedJoint":
                continue
            tj0 = usd_j0_tf[str(j["name"])]
            z_w = tj0[:3, :3] @ j["axis"]
            if j["type"] == "PhysicsPrismaticJoint":
                tau = sum(
                    float(bodies[bn]["mass"]) * float(np.dot(g_vec, z_w))
                    for bn in subtree_bodies[str(j["child"])]
                )
            else:
                p_j = tj0[:3, 3]
                tau = sum(
                    float(
                        np.dot(
                            z_w, np.cross(body_com_w[bn] - p_j, float(bodies[bn]["mass"]) * g_vec)
                        )
                    )
                    for bn in subtree_bodies[str(j["child"])]
                )
            ref_grav[str(j["name"])] = tau

        kin = compute_kinematics(robot, joint_positions=q_map)
        jac = compute_jacobian(robot, ee_link=ee_link, kinematics=kin)
        if jac is None:
            raise ValueError(f"No RobotDiff Jacobian for {label}")

        fk_pos_errs.append(
            max(
                float(np.linalg.norm(kin.link_transforms[bn][:3, 3] - usd_tf[bn][:3, 3]))
                for bn in bodies
                if bn in kin.link_transforms
            )
        )
        fk_rot_errs.append(
            max(
                float(np.max(np.abs(kin.link_transforms[bn][:3, :3] - usd_tf[bn][:3, :3])))
                for bn in bodies
                if bn in kin.link_transforms
            )
        )
        jac_errs.append(float(np.max(np.abs(jac.jacobian - ref_jac))))
        com_errs.append(float(np.linalg.norm(kin.com_world_m - ref_com)))
        inertia_errs.append(float(np.max(np.abs(kin.inertia_total_3x3 - ref_I))))
        grav_errs.append(
            max(abs(kin.gravity_loads[jn].torque_nm - ref_grav[jn]) for jn in ref_grav)
        )

        if pin_mod is not None and pin_model is not None and pin_data is not None:
            q_pin = pin_mod.neutral(pin_model)
            for jn, qv in q_map.items():
                if pin_model.existJointName(jn):
                    q_pin[pin_model.idx_qs[pin_model.getJointId(jn)]] = qv
            pin_mod.forwardKinematics(pin_model, pin_data, q_pin)
            pin_mod.updateFramePlacements(pin_model, pin_data)
            pin_mod.computeJointJacobians(pin_model, pin_data, q_pin)
            pin_com = pin_mod.centerOfMass(pin_model, pin_data, q_pin)
            pin_mod.ccrba(pin_model, pin_data, q_pin, np.zeros(pin_model.nv))
            pin_grav = pin_mod.computeGeneralizedGravity(pin_model, pin_data, q_pin)
            ee_fid = pin_model.getFrameId(ee_link)
            p_jac = pin_mod.getFrameJacobian(
                pin_model, pin_data, ee_fid, pin_mod.LOCAL_WORLD_ALIGNED
            )[:, 6:]
            pin_fk_pos_errs.append(
                max(
                    float(
                        np.linalg.norm(
                            kin.link_transforms[ln][:3, 3]
                            - pin_data.oMf[pin_model.getFrameId(ln)].translation
                        )
                    )
                    for ln in bodies
                    if ln in kin.link_transforms
                )
            )
            pin_jac_errs.append(float(np.max(np.abs(jac.jacobian - p_jac))))
            pin_com_errs.append(float(np.linalg.norm(kin.com_world_m - pin_com)))
            pin_inertia_errs.append(
                float(np.max(np.abs(kin.inertia_total_3x3 - pin_data.Ig.inertia)))
            )
            pin_grav_errs.append(
                max(
                    abs(
                        kin.gravity_loads[jn].torque_nm
                        + float(pin_grav[pin_model.idx_vs[pin_model.getJointId(jn)]])
                    )
                    for jn in kin.gravity_loads
                )
            )

    def _stats(vals: list[float]) -> dict[str, float]:
        arr = np.asarray(vals, dtype=np.float64)
        return {
            "maximum": float(np.max(arr)),
            "mean": float(np.mean(arr)),
            "rms": float(np.sqrt(np.mean(arr * arr))),
        }

    usd_tol = (
        1e-5  # OpenUSD Stage physics attributes (point3f/quatf/float) use 32-bit float precision
    )
    usd_summary = {
        "fk_position_error_m": _stats(fk_pos_errs),
        "fk_rotation_error": _stats(fk_rot_errs),
        "jacobian_error": _stats(jac_errs),
        "com_error_m": _stats(com_errs),
        "composite_inertia_error_kg_m2": _stats(inertia_errs),
        "gravity_load_error_nm": _stats(grav_errs),
    }
    passed = all(v["maximum"] <= usd_tol for v in usd_summary.values())
    out: dict[str, object] = {
        "model": label,
        "reference": "OpenUSD usd-core (articulated pxr.UsdPhysics)",
        "reference_version": list(Usd.GetVersion()),
        "configuration_count": configs,
        "seed": seed,
        "usd_tolerance": usd_tol,
        "summary_vs_usd_physics": usd_summary,
        "passed": passed,
    }
    if pin_fk_pos_errs:
        pin_tol = 1e-10
        pin_summary = {
            "fk_position_error_m": _stats(pin_fk_pos_errs),
            "jacobian_error": _stats(pin_jac_errs),
            "com_error_m": _stats(pin_com_errs),
            "composite_inertia_error_kg_m2": _stats(pin_inertia_errs),
            "gravity_load_error_nm": _stats(pin_grav_errs),
        }
        out["pinocchio_urdf_cross_check_tolerance"] = pin_tol
        out["summary_vs_pinocchio_urdf"] = pin_summary
        out["passed"] = passed and all(v["maximum"] <= pin_tol for v in pin_summary.values())
    return out


if __name__ == "__main__":
    rows = []
    for model_name in MODELS:
        try:
            row = compare(model_name)
        except Exception as exc:
            row = {"model": model_name, "passed": False, "error": f"{type(exc).__name__}: {exc}"}
        rows.append(row)
        print(f"{model_name}: {'PASS' if row['passed'] else 'FAIL'}", flush=True)

    root = Path(__file__).resolve().parent.parent
    articulated_targets = [
        (ASSETS / "cartpole.usda", "cartpole.usda (articulated 100 poses)", None),
        (
            root / "examples/six_dof_arm/v1.usda",
            "examples/six_dof_arm/v1.usda (articulated 100 poses)",
            root / "examples/six_dof_arm/v1.urdf",
        ),
    ]
    for usd_path, label, urdf_ref in articulated_targets:
        try:
            row = _usd_eval_articulated(usd_path, label=label, configs=100, pin_urdf_path=urdf_ref)
        except Exception as exc:
            row = {"model": label, "passed": False, "error": f"{type(exc).__name__}: {exc}"}
        rows.append(row)
        print(f"{label}: {'PASS' if row['passed'] else 'FAIL'}", flush=True)

    output = Path(__file__).with_name("numerical_usd_results.json")
    output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    if not all(row["passed"] for row in rows):
        raise SystemExit(1)
