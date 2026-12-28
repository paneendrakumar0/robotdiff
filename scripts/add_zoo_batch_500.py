"""Add eleven distinct physical robots from pinned upstream descriptions.

Source paths and revisions were cross-checked with robot_descriptions.py's
catalog at its pinned checkout; each source is fetched independently by Zoo.
"""

from __future__ import annotations

from datetime import datetime, timezone

from robotdiff.zoo.registry import load_registry, save_registry
from robotdiff.zoo.schema import (
    DependencySpec,
    IntegrityInfo,
    ModelRepresentation,
    ZooModelEntry,
)

CATALOG_REVISION = "ba8a87787683f7fb4afabc1b06a2d4379b8d6407"

# id, name, manufacturer, category, dof, repository, revision, entry, license, assets
SOURCES = [
    (
        "i2rt_big_yam",
        "Big YAM",
        "I2RT Robotics",
        "manipulator",
        None,
        "https://github.com/i2rt-robotics/i2rt",
        "120c3c81400171174604e503943f8d1ebc891058",
        "i2rt/robot_models/arm/big_yam/v1/big_yam.urdf",
        "MIT",
        ["i2rt/robot_models/arm/big_yam/v1"],
    ),
    (
        "i2rt_yam_pro",
        "YAM Pro",
        "I2RT Robotics",
        "manipulator",
        None,
        "https://github.com/i2rt-robotics/i2rt",
        "120c3c81400171174604e503943f8d1ebc891058",
        "i2rt/robot_models/arm/yam_pro/v1/yam_pro.urdf",
        "MIT",
        ["i2rt/robot_models/arm/yam_pro/v1"],
    ),
    (
        "i2rt_yam_ultra_v1",
        "YAM Ultra v1",
        "I2RT Robotics",
        "manipulator",
        None,
        "https://github.com/i2rt-robotics/i2rt",
        "120c3c81400171174604e503943f8d1ebc891058",
        "i2rt/robot_models/arm/yam_ultra/v1/yam_ultra.urdf",
        "MIT",
        ["i2rt/robot_models/arm/yam_ultra/v1"],
    ),
    (
        "i2rt_yam_ultra_v2",
        "YAM Ultra v2",
        "I2RT Robotics",
        "manipulator",
        None,
        "https://github.com/i2rt-robotics/i2rt",
        "120c3c81400171174604e503943f8d1ebc891058",
        "i2rt/robot_models/arm/yam_ultra/v2/yam_ultra.urdf",
        "MIT",
        ["i2rt/robot_models/arm/yam_ultra/v2"],
    ),
    (
        "psyonic_ability_hand",
        "Ability Hand",
        "PSYONIC",
        "robotic_hand",
        None,
        "https://github.com/psyonicinc/ability-hand-api",
        "89407424edfc22faceaedcd7c3ea2b7947cbbb2c",
        "URDF/ability_hand_left_large.urdf",
        "MIT",
        ["URDF"],
    ),
    (
        "galaxea_r1_pro",
        "R1 Pro",
        "Galaxea AI",
        "mobile_manipulator",
        22,
        "https://github.com/OpenGalaxea/GalaxeaManipSim",
        "abe7f5161eeaa150e6eaffdf443af5df7f23f356",
        "galaxea_sim/assets/r1_pro/robot.urdf",
        "Apache-2.0",
        ["galaxea_sim/assets/r1_pro"],
    ),
    (
        "upkie_cookie",
        "Cookie",
        "Upkie Project",
        "legged_wheeled",
        6,
        "https://codeberg.org/upkie/cookie_description.git",
        "564352e35a0aba0d5e239d4341b851231175dbdc",
        "urdf/cookie.urdf",
        "Apache-2.0",
        ["urdf", "meshes"],
    ),
    (
        "meta_trifinger_edu",
        "TriFingerEdu",
        "Meta Research",
        "robotic_hand",
        9,
        "https://github.com/facebookresearch/differentiable-robot-model",
        "d7bd1b3b8ef1d6dabe9b68474a622185c510e112",
        "diff_robot_data/trifinger_edu_description/trifinger_edu.urdf",
        "MIT",
        ["diff_robot_data/trifinger_edu_description"],
    ),
    (
        "flexiv_enlight_l",
        "Enlight-L",
        "Flexiv Robotics",
        "manipulator",
        7,
        "https://github.com/flexivrobotics/flexiv_description",
        "d0ece5a5d2c5e434b57e21506d4c0e8659438991",
        "urdf/flexiv.urdf.xacro",
        "Apache-2.0",
        ["urdf", "meshes", "config"],
    ),
    (
        "flexiv_rizon10",
        "Rizon10",
        "Flexiv Robotics",
        "manipulator",
        7,
        "https://github.com/flexivrobotics/flexiv_description",
        "d0ece5a5d2c5e434b57e21506d4c0e8659438991",
        "urdf/flexiv.urdf.xacro",
        "Apache-2.0",
        ["urdf", "meshes", "config"],
    ),
    (
        "poppy_humanoid",
        "Poppy Humanoid",
        "Poppy Project",
        "humanoid",
        25,
        "https://github.com/poppy-project/poppy-humanoid",
        "7e2d9c73c51d5868aeea4b2a9f4c6892d328c149",
        "hardware/URDF/robots/Poppy_Humanoid.URDF",
        "CC-BY-SA-4.0",
        ["hardware/URDF"],
    ),
]


def main() -> None:
    registry = load_registry()
    existing = {model.id for model in registry.models}
    for (
        robot_id,
        name,
        manufacturer,
        category,
        dof,
        repo,
        revision,
        entry,
        license_id,
        assets,
    ) in SOURCES:
        if robot_id in existing:
            continue
        is_xacro = entry.endswith(".xacro")
        dependencies = DependencySpec()
        if is_xacro:
            dependencies.package_map = {"flexiv_description": "."}
            dependencies.xacro_args = {
                "robot_type": "Enlight-L" if robot_id == "flexiv_enlight_l" else "Rizon10"
            }
        if robot_id == "poppy_humanoid":
            dependencies.package_map = {"meshes": "hardware/URDF/meshes"}
        rep = ModelRepresentation(
            id=f"{robot_id}@{'xacro' if is_xacro else 'urdf'}",
            format="xacro" if is_xacro else "urdf",
            source_ecosystem="robot_descriptions",
            source_type="git",
            repository=repo,
            revision=revision,
            entry_point=entry,
            asset_dirs=assets,
            dependencies=dependencies,
            license=license_id,
            asset_license="NOASSERTION",
            redistribution_allowed=False,
            license_blocker="Pinned asset license scope requires per-repository review",
            dof=dof,
            integrity=IntegrityInfo(revision=revision),
        )
        registry.models.append(
            ZooModelEntry(
                id=robot_id,
                name=name,
                manufacturer=manufacturer,
                category=category,
                dof=dof,
                variants=[],
                primary_format=rep.format,
                representations=[rep],
            )
        )
    registry.generated_at = datetime.now(timezone.utc).isoformat()
    save_registry(registry)
    print(registry.compute_summary()["unique_physical_robots"])


if __name__ == "__main__":
    main()
