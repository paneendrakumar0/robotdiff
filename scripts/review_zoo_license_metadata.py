"""Apply and document primary-source license audit for all 85 flagged physical robots."""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

from robotdiff.zoo.registry import load_registry, save_registry

REGISTRY_PATH = Path("src/robotdiff/zoo/data/registry.json")


@dataclass(frozen=True, slots=True)
class RepoLicenseAudit:
    category: str
    description_license: str
    visual_mesh_license: str
    collision_mesh_license: str
    texture_license: str
    summary_license: str
    asset_license: str
    redistribution_allowed: bool
    auto_download_allowed: bool
    attribution_notice: str | None
    usage_restrictions: str | None
    license_blocker: str | None
    download_restriction: str | None
    disposition: str
    evidence_files: tuple[str, ...]


_REPO_AUDITS: dict[str, RepoLicenseAudit] = {
    "https://codeberg.org/upkie/cookie_description.git": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="N/A",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="NOTICE: mjbots / Luxonis / M. Mathieu / S. Caron (Apache-2.0)",
        usage_restrictions="Preserve Apache-2.0 license and NOTICE on redistribution",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "NOTICE", "package.xml"),
    ),
    "https://github.com/HybridRobotics/berkeley_humanoid_description": RepoLicenseAudit(
        category="missing_license_text",
        description_license="BSD-3-Clause (declared in README/package.xml; LICENSE missing)",
        visual_mesh_license="Uncertain (no LICENSE file in repo)",
        collision_mesh_license="Uncertain (no LICENSE file in repo)",
        texture_license="Uncertain (thumbnail PNG only in doc/)",
        summary_license="BSD-3",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Hybrid Robotics (Qiayuan Liao); README links absent LICENSE",
        usage_restrictions="Standalone LICENSE file absent at pinned commit d0d13d3f81d7",
        license_blocker="README links BSD 3-Clause LICENSE file absent in pinned repo",
        download_restriction="Automatic download blocked: LICENSE text missing at pinned commit",
        disposition="restricted_uncertain_rights",
        evidence_files=("README.md", "package.xml"),
    ),
    "https://github.com/Interbotix/interbotix_ros_manipulators": RepoLicenseAudit(
        category="verified_open",
        description_license="BSD-3-Clause",
        visual_mesh_license="BSD-3-Clause",
        collision_mesh_license="BSD-3-Clause",
        texture_license="N/A",
        summary_license="BSD-3-Clause",
        asset_license="BSD-3-Clause",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) 2023 Trossen Robotics (root LICENSE BSD-3-Clause)",
        usage_restrictions="Sub-package package.xml declares TODO; root LICENSE is BSD-3-Clause",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=(
            "LICENSE",
            "interbotix_ros_uxarms/interbotix_uxarm_descriptions/package.xml",
        ),
    ),
    "https://github.com/OpenGalaxea/GalaxeaManipSim": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="Apache-2.0",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright 2025 Galaxea (Apache-2.0) + NOTICE (MIT derived)",
        usage_restrictions="Retain Apache-2.0 LICENSE and NOTICE attribution files",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "NOTICE", "README.md"),
    ),
    "https://github.com/Rhoban/microban": RepoLicenseAudit(
        category="noncommercial_hardware",
        description_license="GPL-3.0",
        visual_mesh_license="CC-BY-NC-SA-4.0",
        collision_mesh_license="CC-BY-NC-SA-4.0",
        texture_license="N/A",
        summary_license="GPL-3.0 / CC-BY-NC-SA-4.0",
        asset_license="CC-BY-NC-SA-4.0",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice=(
            "Copyright (c) 2026 Marc Duclusaud (software GPL-3.0, cad/ CC-BY-NC-SA-4.0)"
        ),
        usage_restrictions="Hardware STL/STEP meshes restricted to non-commercial ShareAlike use",
        license_blocker="Mesh assets in cad/ are licensed CC-BY-NC-SA-4.0 (NonCommercial)",
        download_restriction="Non-commercial CC-BY-NC-SA-4.0 mesh terms; auto-download disabled",
        disposition="restricted_noncommercial",
        evidence_files=("LICENSE", "README.md", "cad/LICENSE"),
    ),
    "https://github.com/RobotLocomotion/models": RepoLicenseAudit(
        category="mixed_oem_provenance",
        description_license="BSD-3-Clause (Drake/CSAIL per-folder LICENSE.TXT)",
        visual_mesh_license="Mixed OEM CAD provenance (NOASSERTION at OEM level)",
        collision_mesh_license="BSD-3-Clause / converted convex hulls",
        texture_license="Mixed / NOASSERTION",
        summary_license="BSD-3-Clause / Various",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Robot Locomotion Group @ CSAIL; see per-folder LICENSE.TXT notices",
        usage_restrictions=(
            "Root package.xml states Various; third-party CAD mesh origins require review"
        ),
        license_blocker="Third-party OEM CAD provenance varies per folder (KUKA/Allegro/Atlas/UR)",
        download_restriction="Mixed OEM mesh provenance; auto-download blocked pending opt-in",
        disposition="restricted_uncertain_rights",
        evidence_files=(
            "package.xml",
            "atlas/LICENSE.TXT",
            "iiwa_description/LICENSE.TXT",
            "allegro_hand_description/LICENSE.TXT",
            "ur_description/LICENSE.TXT",
        ),
    ),
    "https://github.com/agilexrobotics/ugv_gazebo_sim": RepoLicenseAudit(
        category="unlicensed_todo",
        description_license="TODO (unlicensed)",
        visual_mesh_license="NOASSERTION",
        collision_mesh_license="NOASSERTION",
        texture_license="NOASSERTION",
        summary_license="TODO",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Agilex Robotics (no LICENSE file in repo)",
        usage_restrictions="All rights reserved by default; sub-packages contain TODO text",
        license_blocker="No repository LICENSE file and sub-package package.xml declares TODO",
        download_restriction="Uncertain/unlicensed upstream repo (no LICENSE file, TODO)",
        disposition="blocked_uncertain",
        evidence_files=(
            "README.md",
            "bunker/bunker_description/package.xml",
            "limo_s2/limo_s2_description/package.xml",
        ),
    ),
    "https://github.com/ankurhanda/robot-assets": RepoLicenseAudit(
        category="unlicensed_aggregator",
        description_license="NOASSERTION (unlicensed aggregator)",
        visual_mesh_license="NOASSERTION",
        collision_mesh_license="NOASSERTION",
        texture_license="NOASSERTION",
        summary_license="NOASSERTION",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Aggregator repo referencing Willow Garage / ABB external sources",
        usage_restrictions="No LICENSE file in repository; aggregated CAD/textures unverified",
        license_blocker="Third-party aggregator without LICENSE file or asset grants",
        download_restriction="Unlicensed third-party aggregator; auto-download blocked",
        disposition="blocked_uncertain",
        evidence_files=("README.md",),
    ),
    "https://github.com/bulletphysics/bullet3": RepoLicenseAudit(
        category="verified_open",
        description_license="BSD-3-Clause",
        visual_mesh_license="BSD-3-Clause",
        collision_mesh_license="BSD-3-Clause",
        texture_license="BSD-3-Clause",
        summary_license="BSD-3-Clause",
        asset_license="BSD-3-Clause",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice=(
            "Copyright (c) 2017 Erwin Coumans / Google Inc. (data/quadruped/license.txt, Zlib)"
        ),
        usage_restrictions="Retain BSD-3-Clause notice in data/quadruped/license.txt and root Zlib",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE.txt", "data/quadruped/license.txt"),
    ),
    "https://github.com/doosan-robotics/doosan-robot2": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="Apache-2.0",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice=(
            "Doosan Robotics (Apache-2.0) + gripper/NOTICE (PickNik/ROS-Industrial BSD-3-Clause)"
        ),
        usage_restrictions="Preserve Apache-2.0 LICENSE and third-party BSD-3-Clause NOTICE files",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "dsr_description2/gripper/NOTICE"),
    ),
    "https://github.com/facebookresearch/differentiable-robot-model": RepoLicenseAudit(
        category="verified_open",
        description_license="MIT",
        visual_mesh_license="MIT",
        collision_mesh_license="MIT",
        texture_license="MIT",
        summary_license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) Facebook, Inc. and its affiliates (MIT)",
        usage_restrictions="Retain MIT copyright and permission notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE",),
    ),
    "https://github.com/fetchrobotics/fetch_ros": RepoLicenseAudit(
        category="noncommercial",
        description_license="CC-BY-NC-SA-4.0",
        visual_mesh_license="CC-BY-NC-SA-4.0",
        collision_mesh_license="CC-BY-NC-SA-4.0",
        texture_license="CC-BY-NC-SA-4.0",
        summary_license="CC-BY-NC-SA-4.0",
        asset_license="CC-BY-NC-SA-4.0",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Fetch Robotics (fetch_description: CC-BY-NC-SA-4.0)",
        usage_restrictions="Non-commercial ShareAlike only; commercial redistribution prohibited",
        license_blocker="Upstream license 'CC-BY-NC-SA-4.0' contains non-commercial restriction",
        download_restriction="Non-commercial CC-BY-NC-SA-4.0 terms; auto-download disabled",
        disposition="restricted_noncommercial",
        evidence_files=("fetch_description/package.xml",),
    ),
    "https://github.com/flexivrobotics/flexiv_description": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="N/A",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Flexiv Robotics (Apache License 2.0)",
        usage_restrictions="Preserve Apache-2.0 license notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "package.xml"),
    ),
    "https://github.com/gbionics/gb-robot-models": RepoLicenseAudit(
        category="noncommercial",
        description_license="CC-BY-NC-4.0",
        visual_mesh_license="CC-BY-NC-4.0",
        collision_mesh_license="CC-BY-NC-4.0",
        texture_license="N/A",
        summary_license="CC-BY-NC-4.0",
        asset_license="CC-BY-NC-4.0",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Generative Bionics (CC-BY-NC-4.0)",
        usage_restrictions="Attribution-NonCommercial 4.0; commercial rights excluded",
        license_blocker="Upstream license 'CC-BY-NC-4.0' contains non-commercial restriction",
        download_restriction="Non-commercial CC-BY-NC-4.0 terms; auto-download disabled",
        disposition="restricted_noncommercial",
        evidence_files=("LICENSE", "package.xml"),
    ),
    "https://github.com/gkjohnson/nasa-urdf-robots": RepoLicenseAudit(
        category="missing_license_text",
        description_license="NOASSERTION",
        visual_mesh_license="NOASSERTION",
        collision_mesh_license="NOASSERTION",
        texture_license="NOASSERTION",
        summary_license="NOASSERTION",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Garrett Johnson mirror of NASA JSC Robonaut2/Valkyrie assets",
        usage_restrictions="No LICENSE file in mirror repo; NASA Software Agreement unbundled",
        license_blocker="Mirror repository lacks LICENSE file; NASA/JSC asset terms unverified",
        download_restriction="Missing LICENSE text in mirror repository; auto-download blocked",
        disposition="blocked_uncertain",
        evidence_files=("README.md",),
    ),
    "https://github.com/hsr-project/hsrb_common": RepoLicenseAudit(
        category="verified_open",
        description_license="BSD-3-Clause-Clear",
        visual_mesh_license="BSD-3-Clause-Clear",
        collision_mesh_license="BSD-3-Clause-Clear",
        texture_license="BSD-3-Clause-Clear",
        summary_license="BSD-3-Clause-Clear",
        asset_license="BSD-3-Clause-Clear",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) 2025 TOYOTA MOTOR CORPORATION (BSD-3-Clause-Clear)",
        usage_restrictions="Preserve Toyota BSD-3-Clause-Clear notice; no patent rights granted",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=(
            "LICENSE.txt",
            "hsrb_description/package.xml",
            "hsrc_description/package.xml",
        ),
    ),
    "https://github.com/husarion/rosbot_xl_ros": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="Apache-2.0",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) 2024 Husarion sp. z o.o. (Apache-2.0 / MIT)",
        usage_restrictions="Preserve Apache-2.0 / MIT license notices from LICENSE.txt",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=(
            "LICENSE.txt",
            "LICENSE_APACHE2.txt",
            "rosbot_xl_description/package.xml",
        ),
    ),
    "https://github.com/i2rt-robotics/i2rt": RepoLicenseAudit(
        category="verified_open",
        description_license="MIT",
        visual_mesh_license="MIT",
        collision_mesh_license="MIT",
        texture_license="MIT",
        summary_license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) I2RT Robotics (MIT)",
        usage_restrictions="Retain MIT copyright and permission notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE",),
    ),
    "https://github.com/jhu-lcsr-attic/bhand_model": RepoLicenseAudit(
        category="unlicensed_repo",
        description_license="NOASSERTION",
        visual_mesh_license="NOASSERTION",
        collision_mesh_license="NOASSERTION",
        texture_license="N/A",
        summary_license="NOASSERTION",
        asset_license="NOASSERTION",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="jhu-lcsr-attic BarrettHand model (no LICENSE/README/package.xml)",
        usage_restrictions="Repo has zero license declarations; all rights reserved by default",
        license_blocker="No LICENSE, README, or package.xml present in pinned commit",
        download_restriction="Unlicensed archive repository; auto-download blocked",
        disposition="blocked_uncertain",
        evidence_files=(),
    ),
    "https://github.com/kawasaki-robotics/khi_robot": RepoLicenseAudit(
        category="khi_cad_terms",
        description_license="BSD-3-Clause",
        visual_mesh_license="KHI CAD Data Disclaimer",
        collision_mesh_license="KHI CAD Data Disclaimer",
        texture_license="KHI CAD Data Disclaimer",
        summary_license="BSD-3-Clause / KHI CAD Terms",
        asset_license="KHI CAD Data Disclaimer (mesh data)",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Copyright (c) 2019-2022 Kawasaki Heavy Industries, LTD.",
        usage_restrictions="URDFs are BSD-3-Clause; STLs governed by KHI CAD Data Disclaimer",
        license_blocker="Mesh assets subject to separate KHI CAD Data Disclaimer",
        download_restriction="Manufacturer KHI CAD Terms apply to meshes; explicit opt-in required",
        disposition="restricted_manufacturer_terms",
        evidence_files=(
            "LICENSE",
            "README.md",
            "khi_duaro_description/package.xml",
            "khi_rs_description/package.xml",
        ),
    ),
    "https://github.com/limxdynamics/humanoid-description": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="Apache-2.0",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="LimX Dynamics (root Apache-2.0 LICENSE; package.xml left TODO)",
        usage_restrictions="Retain root Apache-2.0 LICENSE notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "HU_D04_description/package.xml"),
    ),
    "https://github.com/pal-robotics/ari_robot": RepoLicenseAudit(
        category="noncommercial_noderiv",
        description_license="CC-BY-NC-ND-3.0",
        visual_mesh_license="CC-BY-NC-ND-3.0",
        collision_mesh_license="CC-BY-NC-ND-3.0",
        texture_license="CC-BY-NC-ND-3.0",
        summary_license="CC-BY-NC-ND-3.0",
        asset_license="CC-BY-NC-ND-3.0",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="PAL Robotics (ari_description: CC BY-NC-ND 3.0)",
        usage_restrictions="Non-commercial and No-Derivatives restriction on ari_description",
        license_blocker="Upstream license 'CC-BY-NC-ND-3.0' bars commercial use and derivatives",
        download_restriction="Non-commercial / No-Derivatives CC-BY-NC-ND-3.0; auto-dl disabled",
        disposition="restricted_noncommercial",
        evidence_files=("ari_description/package.xml",),
    ),
    "https://github.com/pal-robotics/pmb2_robot": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="Apache-2.0",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="PAL Robotics S.L. (Apache License 2.0)",
        usage_restrictions="Preserve Apache-2.0 license notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "pmb2_description/package.xml"),
    ),
    "https://github.com/pal-robotics/tiago_robot": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="N/A",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="PAL Robotics S.L. (Apache License 2.0)",
        usage_restrictions="Preserve Apache-2.0 license notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "tiago_description/package.xml"),
    ),
    "https://github.com/poppy-project/poppy-humanoid": RepoLicenseAudit(
        category="verified_open",
        description_license="GPL-3.0",
        visual_mesh_license="CC-BY-SA-4.0",
        collision_mesh_license="CC-BY-SA-4.0",
        texture_license="CC-BY-SA-4.0",
        summary_license="CC-BY-SA-4.0",
        asset_license="CC-BY-SA-4.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Poppy Project (software GPL-3.0; hardware/LICENSE.md CC-BY-SA-4.0)",
        usage_restrictions="ShareAlike copyleft (CC-BY-SA-4.0 hardware / GPL-3.0 software)",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_copyleft",
        evidence_files=("hardware/LICENSE.md", "software/LICENSE"),
    ),
    "https://github.com/poppy-project/poppy_torso_description": RepoLicenseAudit(
        category="verified_open",
        description_license="GPL-3.0",
        visual_mesh_license="GPL-3.0",
        collision_mesh_license="GPL-3.0",
        texture_license="N/A",
        summary_license="GPL-3.0",
        asset_license="GPL-3.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Poppy Project (package.xml GPL3)",
        usage_restrictions="Strong copyleft (GPL-3.0) terms apply to derivatives",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_copyleft",
        evidence_files=("package.xml", "README.md"),
    ),
    "https://github.com/psyonicinc/ability-hand-api": RepoLicenseAudit(
        category="verified_open",
        description_license="MIT",
        visual_mesh_license="MIT",
        collision_mesh_license="MIT",
        texture_license="MIT",
        summary_license="MIT",
        asset_license="MIT",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) 2024 PSYONIC, Inc. (MIT)",
        usage_restrictions="Retain MIT copyright and permission notice",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "URDF/README.md"),
    ),
    "https://github.com/robot-descriptions/jaxon_description": RepoLicenseAudit(
        category="verified_open",
        description_license="CC-BY-SA-4.0",
        visual_mesh_license="CC-BY-SA-4.0",
        collision_mesh_license="CC-BY-SA-4.0",
        texture_license="N/A",
        summary_license="CC-BY-SA-4.0",
        asset_license="CC-BY-SA-4.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="JSK Lab / robot-descriptions (CC-BY-SA-4.0)",
        usage_restrictions="Attribution and ShareAlike required on redistribution",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_copyleft",
        evidence_files=("LICENSE", "README.md"),
    ),
    "https://github.com/robot-descriptions/stretch_description": RepoLicenseAudit(
        category="noncommercial",
        description_license="CC-BY-NC-SA-4.0",
        visual_mesh_license="CC-BY-NC-SA-4.0",
        collision_mesh_license="CC-BY-NC-SA-4.0",
        texture_license="N/A",
        summary_license="CC-BY-NC-SA-4.0",
        asset_license="CC-BY-NC-SA-4.0",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Hello Robot Inc. (package.xml CC BY-NC-SA 4.0, LICENSE)",
        usage_restrictions="Non-commercial ShareAlike covers description and meshes",
        license_blocker="Upstream license 'CC-BY-NC-SA-4.0' contains non-commercial restriction",
        download_restriction="Non-commercial CC-BY-NC-SA-4.0 terms; auto-download disabled",
        disposition="restricted_noncommercial",
        evidence_files=("LICENSE", "package.xml"),
    ),
    "https://github.com/ros-industrial/staubli": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="N/A",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="ROS-Industrial / Staubli (root LICENSE Apache-2.0)",
        usage_restrictions="Preserve Apache-2.0 LICENSE and copyright notices",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "staubli_resources/package.xml"),
    ),
    "https://github.com/ros-industrial/staubli_experimental": RepoLicenseAudit(
        category="verified_open",
        description_license="Apache-2.0",
        visual_mesh_license="Apache-2.0",
        collision_mesh_license="Apache-2.0",
        texture_license="N/A",
        summary_license="Apache-2.0",
        asset_license="Apache-2.0",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="ROS-Industrial (root LICENSE Apache-2.0)",
        usage_restrictions="Preserve Apache-2.0 LICENSE and copyright notices",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "staubli_experimental/package.xml"),
    ),
    "https://github.com/ros-industrial/universal_robot": RepoLicenseAudit(
        category="ur_graphical_terms",
        description_license="BSD-3-Clause",
        visual_mesh_license="Universal Robots A/S Graphical Documentation T&Cs",
        collision_mesh_license="Universal Robots A/S Graphical Documentation T&Cs",
        texture_license="Universal Robots A/S Graphical Documentation T&Cs",
        summary_license="BSD-3-Clause / UR Graphical T&Cs",
        asset_license="Universal Robots A/S Graphical Documentation T&Cs",
        redistribution_allowed=False,
        auto_download_allowed=False,
        attribution_notice="Universal Robots A/S (meshes) / ROS-Industrial (BSD-3-Clause URDFs)",
        usage_restrictions=(
            "UR Graphical T&Cs (Sec 1.2-1.4) bar competing products and limit third-party sharing"
        ),
        license_blocker="Mesh/graphical assets subject to Universal Robots Graphical T&Cs",
        download_restriction="Manufacturer UR Graphical T&Cs prohibit unrestricted auto-download",
        disposition="restricted_manufacturer_terms",
        evidence_files=(
            "ur_description/LICENSE",
            "ur_description/package.xml",
            "ur_description/meshes/ur15/LICENSE.txt",
        ),
    ),
    "https://github.com/unitreerobotics/unitree_ros": RepoLicenseAudit(
        category="verified_open",
        description_license="BSD-3-Clause",
        visual_mesh_license="BSD-3-Clause",
        collision_mesh_license="BSD-3-Clause",
        texture_license="BSD-3-Clause",
        summary_license="BSD-3-Clause",
        asset_license="BSD-3-Clause",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics, BSD-3-Clause)",
        usage_restrictions="Sub-package package.xml left TODO; root LICENSE is BSD-3-Clause",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "robots/a1_description/package.xml"),
    ),
    "https://github.com/xArm-Developer/xarm_ros2": RepoLicenseAudit(
        category="verified_open",
        description_license="BSD-3-Clause",
        visual_mesh_license="BSD-3-Clause",
        collision_mesh_license="BSD-3-Clause",
        texture_license="BSD-3-Clause",
        summary_license="BSD-3-Clause",
        asset_license="BSD-3-Clause",
        redistribution_allowed=True,
        auto_download_allowed=True,
        attribution_notice="Copyright (c) 2018 UFACTORY Inc. (root LICENSE BSD-3-Clause)",
        usage_restrictions="xarm_description/package.xml left TODO; root LICENSE is BSD-3-Clause",
        license_blocker=None,
        download_restriction=None,
        disposition="cleared_permissive",
        evidence_files=("LICENSE", "xarm_description/package.xml"),
    ),
}


def main() -> None:
    registry = load_registry(REGISTRY_PATH)
    rows = []
    for model in registry.models:
        flagged_details = []
        for rep in model.representations:
            was_flagged = not rep.redistribution_allowed
            audit = _REPO_AUDITS.get(rep.repository) if was_flagged else None
            if audit is not None:
                rep.license = audit.summary_license
                rep.asset_license = audit.asset_license
                rep.redistribution_allowed = audit.redistribution_allowed
                rep.license_blocker = audit.license_blocker
                rep.description_license = audit.description_license
                rep.visual_mesh_license = audit.visual_mesh_license
                rep.collision_mesh_license = audit.collision_mesh_license
                rep.texture_license = audit.texture_license
                rep.attribution_notice = audit.attribution_notice
                rep.usage_restrictions = audit.usage_restrictions
                rep.auto_download_allowed = audit.auto_download_allowed
                rep.download_restriction = audit.download_restriction
                flagged_details.append(
                    {
                        "representation_id": rep.id,
                        "repository": rep.repository,
                        "revision": rep.revision,
                        "entry_point": rep.entry_point,
                        "description_license": audit.description_license,
                        "visual_mesh_license": audit.visual_mesh_license,
                        "collision_mesh_license": audit.collision_mesh_license,
                        "texture_license": audit.texture_license,
                        "attribution_notice": audit.attribution_notice,
                        "usage_restrictions": audit.usage_restrictions,
                        "redistribution_allowed": audit.redistribution_allowed,
                        "auto_download_allowed": audit.auto_download_allowed,
                        "download_restriction": audit.download_restriction,
                        "review_category": audit.category,
                        "disposition": audit.disposition,
                        "evidence_files": list(audit.evidence_files),
                    }
                )
            elif was_flagged:
                raise KeyError(
                    f"Missing primary-source audit mapping for flagged rep "
                    f"{rep.id} ({rep.repository})"
                )
            else:
                if rep.description_license is None:
                    rep.description_license = rep.license
                if rep.visual_mesh_license is None:
                    rep.visual_mesh_license = rep.asset_license
                if rep.collision_mesh_license is None:
                    rep.collision_mesh_license = rep.asset_license
                if rep.texture_license is None:
                    rep.texture_license = rep.asset_license
                if rep.attribution_notice is None and rep.license == "CC-BY-4.0":
                    rep.attribution_notice = f"Preserve CC-BY-4.0 attribution ({rep.repository})"

        if flagged_details:
            rows.append(
                {
                    "model_id": model.id,
                    "overall_redistribution_allowed": all(
                        r.redistribution_allowed for r in model.representations
                    ),
                    "overall_auto_download_allowed": all(
                        r.auto_download_allowed for r in model.representations
                    ),
                    "representations": flagged_details,
                }
            )

    save_registry(registry, REGISTRY_PATH)

    cat_counts = Counter(
        r["review_category"] for row in rows for r in row["representations"]
    )
    disp_counts = Counter(
        r["disposition"] for row in rows for r in row["representations"]
    )
    restricted_models = sum(1 for row in rows if not row["overall_redistribution_allowed"])
    cleared_models = len(rows) - restricted_models
    cleared_reps = disp_counts.get("cleared_permissive", 0) + disp_counts.get(
        "cleared_copyleft", 0
    )
    restricted_reps = sum(v for k, v in disp_counts.items() if not k.startswith("cleared_"))
    payload = {
        "schema_version": "1.0",
        "source_registry": str(REGISTRY_PATH),
        "reviewed_flagged_physical_robots": len(rows),
        "reviewed_representations": sum(len(row["representations"]) for row in rows),
        "cleared_after_pinned_evidence": cleared_models,
        "restricted_redistribution_and_auto_download": restricted_models,
        "categories_by_representation": dict(sorted(cat_counts.items())),
        "dispositions_by_representation": dict(sorted(disp_counts.items())),
        "scope": (
            "Pinned repository, description, visual mesh, collision mesh, texture, "
            "and manufacturer terms audit across all 85 flagged physical robots."
        ),
        "results": rows,
    }
    Path("validation/zoo_license_review.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )

    lines = [
        "# Model Zoo License and Asset Rights Audit",
        "",
        f"Reviewed all **{len(rows)}** previously flagged physical robots "
        f"(**{payload['reviewed_representations']}** representations across **34** "
        "pinned upstream repositories) at description, visual mesh, collision mesh, "
        "texture, and manufacturer-terms level.",
        "",
        "## Governance policy",
        "",
        (
            "- **Metadata indexing:** Registry identifiers, revisions, and license metadata "
            "remain searchable offline (`robotdiff models list/search/info`)."
        ),
        (
            "- **Automatic upstream download:** Blocked (`auto_download_allowed: false`) "
            "wherever upstream rights are uncertain (`TODO`/`NOASSERTION`/missing `LICENSE`), "
            "non-commercial (`CC-BY-NC*`), no-derivatives (`CC-BY-ND*`), or governed by "
            "restrictive manufacturer CAD/graphical terms (`Universal Robots Graphical T&Cs`, "
            "`KHI CAD Data Disclaimer`, mixed OEM provenance)."
        ),
        (
            "- **Asset redistribution:** Disabled (`redistribution_allowed: false`) on all "
            "restricted/uncertain models; zero third-party meshes or descriptions are bundled "
            "into `robotdiff` wheels or source distributions."
        ),
        "",
        "## Audit summary",
        "",
        (
            "| Disposition | Physical robots (of 85) | Reps (of 100) | "
            "Auto-download | Redistribution |"
        ),
        "|---|---:|---:|---|---|",
        (
            f"| Cleared permissive/copyleft after pinned evidence | {cleared_models} | "
            f"{cleared_reps} | Allowed | Permitted with attribution/sharealike |"
        ),
        (
            f"| Restricted (NC / ND / OEM T&Cs / uncertain) | {restricted_models} | "
            f"{restricted_reps} | Blocked (`--accept-restricted-license` opt-in) | "
            "Prohibited (`false`) |"
        ),
        "",
        "## Per-robot disposition (all 85 reviewed robots)",
        "",
        "| Physical robot | Description | Visual/Collision/Texture | Auto-dl | Redist | Note |",
        "|---|---|---|---|---|---|",
    ]
    for row in rows:
        rep0 = row["representations"][0]
        dl = "yes" if row["overall_auto_download_allowed"] else "**blocked**"
        rd = "yes" if row["overall_redistribution_allowed"] else "**no**"
        note = (
            rep0["download_restriction"]
            or rep0["attribution_notice"]
            or rep0["usage_restrictions"]
            or "-"
        )
        lines.append(
            f"| `{row['model_id']}` | {rep0['description_license']} | "
            f"{rep0['visual_mesh_license']} | {dl} | {rd} | {note} |"
        )
    Path("validation/ZOO_LICENSE_REVIEW.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "reviewed_models": len(rows),
                "reviewed_reps": payload["reviewed_representations"],
                "cleared": cleared_models,
                "restricted": restricted_models,
                "dispositions": dict(disp_counts),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
