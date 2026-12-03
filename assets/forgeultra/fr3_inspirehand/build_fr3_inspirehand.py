# Copyright (c) 2026
#
# Build the composed ``fr3_inspirehand`` robot asset: Franka FR3 arm +
# Inspire right hand, with the articulation root at the Franka base.
#
# Pipeline (one script, three stages):
#   1. Extract the official Inspire right-hand subtree (root link
#      ``R_base_link``) into a standalone hand URDF.  Link/joint names are
#      translated to the stable forgeUltra policy contract while all official
#      geometry, inertials, joint frames, limits, and mimic parameters remain
#      unchanged.  The FR3 arm USD is vendored alongside it.
#      vendor the FR3 arm USD (``fr3_no_hand.usd`` + its schema sublayer)
#      from the dextrah_lab checkout.
#   2. Convert the hand URDF with Isaac Lab's UrdfConverter using the SAME
#      provenance settings as the active tiangong2pro asset (fully-actuated
#      mimic conversion, fixed joints kept, convex decomposition,
#      instanceable) so the runtime software-mimic contract carries over.
#   3. Compose ``fr3_inspirehand.usd``: a root Xform referencing the arm USD
#      (which carries PhysicsArticulationRootAPI at the Franka base), the
#      converted hand referenced as a child subtree with any nested
#      articulation-root API stripped, and one PhysicsFixedJoint under
#      ``fr3_link8`` (the FR3 flange) binding ``palm`` — the same graft
#      anatomy as dextrah_lab's FR3_tekkenadof_left.usd.
#
# Run headless (from the repo root, inside the env_isaaclab_510 env):
#   python -u assets/fr3_inspirehand/build_fr3_inspirehand.py --headless

from __future__ import annotations

import argparse
import copy
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from isaaclab.app import AppLauncher


MODULE_DIR = Path(__file__).resolve().parent
REPO_ROOT = MODULE_DIR.parents[1]
DEFAULT_SOURCE_URDF = (
    REPO_ROOT.parent
    / "forgeUltra"
    / "reference"
    / "tiangong2pro_urdf"
    / "urdf"
    / "tiangong2.0_pro_with_hands.urdf"
)
# The already-vendored FR3 arm is the reproducible default.  A different arm
# source directory may still be supplied explicitly when refreshing it.
DEFAULT_FR3_SOURCE_DIR = MODULE_DIR
HAND_ROOT_LINK = "palm"
SOURCE_HAND_ROOT_LINK = "R_base_link"
HAND_ROBOT_NAME = "inspirehand_right"
FR3_FLANGE_LINK = "fr3_link8"
COMPOSED_ROOT = "fr3_inspirehand"
HAND_CHILD_PRIM = "inspirehand"

# Current physical installation (verified against the ROS/MuJoCo asset): a
# 10 mm axial spacer separates fr3_link8 from the palm, and the official
# Tiangong right-hand frame is mounted with a pi yaw. This is clocked 90 degrees
# from the legacy forgeUltra Rz(-pi/2) adapter.
DEFAULT_MOUNT_XYZ = (0.0, 0.0, 0.010)
DEFAULT_MOUNT_QUAT_WXYZ = (0.0, 0.0, 0.0, 1.0)
ADAPTER_FLANGE_RADIUS_M = 0.038
ADAPTER_FLANGE_HEIGHT_M = 0.010
ADAPTER_FLANGE_COLOR = (0.025, 0.025, 0.025)

# Preserve the established generic names used by checkpoints, trajectory
# files, and task code.  This is a name-only compatibility layer over the
# official right-hand links and joints.
OFFICIAL_LINK_NAME_MAP = {
    "R_base_link": "palm",
    "right_thumb_1": "thumb_link_0",
    "right_thumb_2": "thumb_link_1",
    "right_thumb_3": "thumb_link_2",
    "right_thumb_4": "thumb_link_3",
    "right_index_1": "index_link_0",
    "right_index_2": "index_link_1",
    "right_middle_1": "middle_link_0",
    "right_middle_2": "middle_link_1",
    "right_ring_1": "ring_link_0",
    "right_ring_2": "ring_link_1",
    "right_little_1": "little_link_0",
    "right_little_2": "little_link_1",
}
OFFICIAL_JOINT_NAME_MAP = {
    "right_thumb_1_joint": "thumb_joint_0",
    "right_thumb_2_joint": "thumb_joint_1",
    "right_thumb_3_joint": "thumb_joint_2",
    "right_thumb_4_joint": "thumb_joint_3",
    "right_index_1_joint": "index_joint_0",
    "right_index_2_joint": "index_joint_1",
    "right_middle_1_joint": "middle_joint_0",
    "right_middle_2_joint": "middle_joint_1",
    "right_ring_1_joint": "ring_joint_0",
    "right_ring_2_joint": "ring_joint_1",
    "right_little_1_joint": "little_joint_0",
    "right_little_2_joint": "little_joint_1",
}

# forgeUltra defines grasp frames on explicit tip links.  The official URDF
# ends at the distal rigid bodies, so retain those five massless fixed frames.
# These offsets are the existing calibrated contact points transformed into
# the official distal-link coordinate frames (the meshes are geometrically
# identical apart from their official local transforms).
TIP_LINK_SPECS = {
    "thumb_tip": ("thumb_link_3", (0.002144443, 0.017899759, -0.007450000)),
    "index_tip": ("index_link_1", (0.015744429, 0.031656168, -0.006050000)),
    "middle_tip": ("middle_link_1", (0.015745034, 0.031655867, -0.006050000)),
    "ring_tip": ("ring_link_1", (0.015743672, 0.031656544, -0.006050000)),
    "little_tip": ("little_link_1", (0.015739593, 0.031658573, -0.005050000)),
}


parser = argparse.ArgumentParser(description="Compose the fr3_inspirehand USD asset.")
parser.add_argument(
    "--source-urdf",
    type=Path,
    default=DEFAULT_SOURCE_URDF,
    help="Tiangong2Pro URDF carrying the renamed Inspire right-hand subtree.",
)
parser.add_argument(
    "--fr3-source-dir",
    type=Path,
    default=DEFAULT_FR3_SOURCE_DIR,
    help="Directory holding fr3_no_hand.usd + configuration/fr3_robot_schema.usd.",
)
parser.add_argument(
    "--mount-xyz",
    type=float,
    nargs=3,
    default=list(DEFAULT_MOUNT_XYZ),
    help="Palm origin offset in the fr3_link8 (flange) frame, metres.",
)
parser.add_argument(
    "--mount-quat",
    type=float,
    nargs=4,
    default=list(DEFAULT_MOUNT_QUAT_WXYZ),
    help="Palm orientation in the fr3_link8 frame as a wxyz quaternion.",
)
parser.add_argument(
    "--skip-convert",
    action="store_true",
    help="Reuse an existing converted hand USD (only re-run the composition).",
)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402


def extract_hand_urdf(source_urdf: Path, out_urdf: Path) -> list[str]:
    """Extract and compatibility-rename the official standalone right hand."""
    tree = ET.parse(source_urdf)
    robot = tree.getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = list(robot.findall("joint"))

    keep_links: set[str] = set()
    keep_joints: list[ET.Element] = []
    frontier = [SOURCE_HAND_ROOT_LINK]
    while frontier:
        link_name = frontier.pop()
        if link_name in keep_links:
            continue
        keep_links.add(link_name)
        for joint in joints:
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            if parent == link_name and child not in keep_links:
                keep_joints.append(joint)
                frontier.append(child)

    hand = ET.Element("robot", {"name": HAND_ROBOT_NAME})
    mesh_files: list[str] = []
    for link_name in sorted(keep_links):
        link = copy.deepcopy(links[link_name])
        link.set("name", OFFICIAL_LINK_NAME_MAP[link_name])
        for mesh in link.iter("mesh"):
            filename = mesh.get("filename")
            mesh_files.append(Path(filename).name)
            mesh.set("filename", f"../meshes/{Path(filename).name}")
        hand.append(link)
    for joint in keep_joints:
        renamed = copy.deepcopy(joint)
        renamed.set("name", OFFICIAL_JOINT_NAME_MAP[joint.get("name")])
        parent = renamed.find("parent")
        child = renamed.find("child")
        parent.set("link", OFFICIAL_LINK_NAME_MAP[parent.get("link")])
        child.set("link", OFFICIAL_LINK_NAME_MAP[child.get("link")])
        mimic = renamed.find("mimic")
        if mimic is not None:
            mimic.set("joint", OFFICIAL_JOINT_NAME_MAP[mimic.get("joint")])
        hand.append(renamed)

    for tip_name, (parent_name, xyz) in TIP_LINK_SPECS.items():
        tip = ET.SubElement(hand, "link", {"name": tip_name})
        inertial = ET.SubElement(tip, "inertial")
        ET.SubElement(inertial, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(inertial, "mass", {"value": "1e-6"})
        ET.SubElement(
            inertial,
            "inertia",
            {"ixx": "1e-9", "ixy": "0", "ixz": "0", "iyy": "1e-9", "iyz": "0", "izz": "1e-9"},
        )
        fixed = ET.SubElement(hand, "joint", {"name": f"{tip_name}_fixed", "type": "fixed"})
        ET.SubElement(fixed, "origin", {"xyz": " ".join(str(value) for value in xyz), "rpy": "0 0 0"})
        ET.SubElement(fixed, "parent", {"link": parent_name})
        ET.SubElement(fixed, "child", {"link": tip_name})

    out_urdf.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(hand).write(out_urdf, encoding="unicode", xml_declaration=True)
    return sorted(set(mesh_files))


def vendor_arm_usd(source_dir: Path) -> None:
    """Copy fr3_no_hand.usd + its relative schema sublayer next to this module."""
    targets = {
        source_dir / "fr3_no_hand.usd": MODULE_DIR / "fr3_no_hand.usd",
        source_dir / "configuration" / "fr3_robot_schema.usd": (
            MODULE_DIR / "configuration" / "fr3_robot_schema.usd"
        ),
    }
    for src, dst in targets.items():
        if not src.is_file():
            raise FileNotFoundError(f"FR3 source file missing: {src}")
        if src.resolve() == dst.resolve():
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)


def convert_hand_urdf(hand_urdf: Path, usd_dir: Path) -> Path:
    """UrdfConverter call mirroring the active tiangong2pro asset provenance."""
    # The source URDF keeps the physical tendon/mimic description, but FR3's
    # runtime control contract is the same fully-actuated/software-expanded
    # contract as Tiangong2Pro.  Import from a temporary sibling with mimic
    # tags stripped so the checked-in URDF remains mechanically descriptive.
    tree = ET.parse(hand_urdf)
    for joint in tree.getroot().findall("joint"):
        mimic = joint.find("mimic")
        if mimic is not None:
            joint.remove(mimic)
    with tempfile.NamedTemporaryFile(
        mode="w",
        suffix=".urdf",
        prefix=f".{HAND_ROBOT_NAME}_fully_actuated_",
        dir=hand_urdf.parent,
        delete=False,
    ) as stream:
        import_urdf = Path(stream.name)
        tree.write(stream, encoding="unicode", xml_declaration=True)
    try:
        cfg = UrdfConverterCfg(
            asset_path=str(import_urdf),
            usd_dir=str(usd_dir),
            usd_file_name=f"{HAND_ROBOT_NAME}.usd",
            fix_base=False,
            merge_fixed_joints=False,
            force_usd_conversion=True,
            make_instanceable=True,
            convert_mimic_joints_to_normal_joints=False,
            joint_drive=None,
            collision_from_visuals=False,
            collider_type="convex_decomposition",
            self_collision=True,
            replace_cylinders_with_capsules=True,
        )
        converter = UrdfConverter(cfg)
        config_path = Path(converter.usd_path).parent / "config.yaml"
        if config_path.is_file():
            config_path.write_text(config_path.read_text().replace(str(import_urdf), str(hand_urdf)))
        return Path(converter.usd_path)
    finally:
        import_urdf.unlink(missing_ok=True)


def author_hand_drive_gains(hand_usd: Path) -> int:
    """Bake the runtime finger gains into the hand USD drives.

    The ImplicitActuatorCfg overrides these at spawn; baking the same values
    keeps the USD baseline from silently diverging from the python cfg (the
    dextrah exp_02 failure class).
    """
    import sys

    sys.path.insert(0, str(REPO_ROOT))
    from assets.fr3_inspirehand.robot import (  # noqa: PLC0415
        _HAND_DAMPING,
        _HAND_EFFORT_LIMITS,
        _HAND_STIFFNESS,
    )

    stage = Usd.Stage.Open(str(hand_usd))
    updated = 0
    for prim in stage.Traverse():
        if "PhysicsDriveAPI:angular" not in [str(a) for a in prim.GetAppliedSchemas()]:
            continue
        name = prim.GetName()
        if name not in _HAND_STIFFNESS:
            continue
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        drive.GetStiffnessAttr().Set(float(_HAND_STIFFNESS[name]))
        drive.GetDampingAttr().Set(float(_HAND_DAMPING[name]))
        if name in _HAND_EFFORT_LIMITS:
            drive.CreateMaxForceAttr().Set(float(_HAND_EFFORT_LIMITS[name]))
        drive.GetTypeAttr().Set("force")
        updated += 1
    stage.GetRootLayer().Save()
    return updated


def _strip_articulation_roots(stage: Usd.Stage, subtree_path: str) -> list[str]:
    stripped = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(subtree_path):
            continue
        schemas = [str(a) for a in prim.GetAppliedSchemas()]
        if "PhysicsArticulationRootAPI" in schemas:
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            stripped.append(path)
        if "PhysxArticulationAPI" in schemas:
            prim.RemoveAppliedSchema("PhysxArticulationAPI")
    return stripped


def compose(hand_usd: Path, mount_xyz, mount_quat) -> Path:
    out_path = MODULE_DIR / f"{COMPOSED_ROOT}.usd"
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, f"/{COMPOSED_ROOT}")
    stage.SetDefaultPrim(root.GetPrim())
    # Arm reference: brings the FR3 links/joints AND the articulation root API
    # (authored on /fr3 in fr3_no_hand.usd) onto the composed root = the
    # articulation root sits at the Franka base, as required.
    root.GetPrim().GetReferences().AddReference("./fr3_no_hand.usd", "/fr3")

    # Visual-only model of the black physical mounting spacer.  Keeping this
    # procedural avoids introducing another mesh dependency into the portable
    # USD bundle.  Its centre is 5 mm above link8, so it spans the full 0--10 mm
    # gap to the translated palm.
    adapter_path = f"/{COMPOSED_ROOT}/{FR3_FLANGE_LINK}/hand_adapter_flange"
    adapter = UsdGeom.Cylinder.Define(stage, adapter_path)
    adapter.CreateAxisAttr(UsdGeom.Tokens.z)
    adapter.CreateRadiusAttr(ADAPTER_FLANGE_RADIUS_M)
    adapter.CreateHeightAttr(ADAPTER_FLANGE_HEIGHT_M)
    adapter.CreateDisplayColorAttr([Gf.Vec3f(*ADAPTER_FLANGE_COLOR)])
    adapter_xform = UsdGeom.Xformable(adapter.GetPrim())
    adapter_xform.AddTranslateOp().Set(
        Gf.Vec3d(0.0, 0.0, 0.5 * ADAPTER_FLANGE_HEIGHT_M)
    )

    hand_prim = stage.DefinePrim(f"/{COMPOSED_ROOT}/{HAND_CHILD_PRIM}", "Xform")
    hand_rel = hand_usd.relative_to(MODULE_DIR)
    hand_stage = Usd.Stage.Open(str(hand_usd))
    hand_default = hand_stage.GetDefaultPrim().GetName()
    hand_prim.GetReferences().AddReference(f"./{hand_rel.as_posix()}", f"/{hand_default}")

    # Exactly one articulation root: strip any nested root API the hand import
    # authored (tekken pattern: the grafted hand keeps IsaacRobotAPI only).
    stripped = _strip_articulation_roots(stage, f"/{COMPOSED_ROOT}/{HAND_CHILD_PRIM}")

    # Cosmetic assembled pose: place the hand subtree near the flange snapshot
    # position. PhysX assembles the articulation from joint frames at spawn, so
    # this only affects the raw stage view.
    hand_xform = UsdGeom.Xformable(hand_prim)
    hand_xform.ClearXformOpOrder()
    translate_op = hand_xform.AddTranslateOp()
    translate_op.Set(
        Gf.Vec3d(
            0.088 + mount_xyz[0],
            mount_xyz[1],
            0.926 + mount_xyz[2],
        )
    )
    orient_op = hand_xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    orient_op.Set(Gf.Quatd(mount_quat[0], Gf.Vec3d(*mount_quat[1:])))

    # The flange mount: one fixed joint under fr3_link8 (the FR3 flange link),
    # transform authored on the flange side, palm side identity.
    joint = UsdPhysics.FixedJoint.Define(
        stage, f"/{COMPOSED_ROOT}/{FR3_FLANGE_LINK}/inspirehand_mount_joint"
    )
    joint.CreateBody0Rel().SetTargets([Sdf.Path(f"/{COMPOSED_ROOT}/{FR3_FLANGE_LINK}")])
    joint.CreateBody1Rel().SetTargets(
        [Sdf.Path(f"/{COMPOSED_ROOT}/{HAND_CHILD_PRIM}/{HAND_ROOT_LINK}")]
    )
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*mount_xyz))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(mount_quat[0], Gf.Vec3f(*mount_quat[1:])))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))

    stage.GetRootLayer().Save()
    print(f"Stripped nested articulation-root APIs at: {stripped or 'none found'}")
    return out_path


def verify(out_path: Path, mount_xyz, mount_quat) -> None:
    """Reopen the composed stage and assert the structural contract."""
    stage = Usd.Stage.Open(str(out_path))
    roots, links, joints, mimic_joints = [], [], [], []
    for prim in stage.Traverse():
        schemas = [str(a) for a in prim.GetAppliedSchemas()]
        if "PhysicsArticulationRootAPI" in schemas:
            roots.append(str(prim.GetPath()))
        if "PhysicsRigidBodyAPI" in schemas and prim.IsActive():
            links.append(prim.GetName())
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.IsActive():
            joints.append(prim.GetName())
            if any(str(schema).startswith("PhysxMimicJointAPI:") for schema in prim.GetAppliedSchemas()):
                mimic_joints.append(prim.GetName())

    expected_links = {f"fr3_link{i}" for i in range(9)} | {
        "palm",
        "thumb_tip",
        "index_tip",
        "middle_tip",
        "ring_tip",
        "little_tip",
        "thumb_link_3",
        "index_link_1",
    }
    expected_joints = {f"fr3_joint{i}" for i in range(1, 8)} | {
        "index_joint_0",
        "index_joint_1",
        "middle_joint_0",
        "middle_joint_1",
        "ring_joint_0",
        "ring_joint_1",
        "little_joint_0",
        "little_joint_1",
        "thumb_joint_0",
        "thumb_joint_1",
        "thumb_joint_2",
        "thumb_joint_3",
    }
    missing_links = expected_links - set(links)
    missing_joints = expected_joints - set(joints)

    mount = UsdPhysics.FixedJoint.Get(
        stage, f"/{COMPOSED_ROOT}/{FR3_FLANGE_LINK}/inspirehand_mount_joint"
    )
    actual_pos = tuple(mount.GetLocalPos0Attr().Get())
    actual_rot = mount.GetLocalRot0Attr().Get()
    actual_quat = (actual_rot.GetReal(), *actual_rot.GetImaginary())
    adapter = UsdGeom.Cylinder.Get(
        stage, f"/{COMPOSED_ROOT}/{FR3_FLANGE_LINK}/hand_adapter_flange"
    )

    print("=" * 70)
    print(f"Composed asset: {out_path}")
    print(f"Articulation roots: {roots}")
    print(f"Active rigid-body links ({len(links)}): {sorted(set(links))}")
    print(f"Active revolute joints ({len(joints)}): {sorted(set(joints))}")
    assert roots == [f"/{COMPOSED_ROOT}"], f"expected exactly one root, got {roots}"
    assert not missing_links, f"missing links: {sorted(missing_links)}"
    assert not missing_joints, f"missing joints: {sorted(missing_joints)}"
    assert not mimic_joints, f"fully-actuated FR3 asset retained physical mimics: {sorted(mimic_joints)}"
    assert all(abs(a - b) < 1e-7 for a, b in zip(actual_pos, mount_xyz)), (
        f"mount position mismatch: expected {mount_xyz}, got {actual_pos}"
    )
    assert all(abs(a - b) < 1e-7 for a, b in zip(actual_quat, mount_quat)), (
        f"mount orientation mismatch: expected {mount_quat}, got {actual_quat}"
    )
    assert adapter.GetPrim().IsValid(), "physical adapter flange visual is missing"
    assert abs(adapter.GetRadiusAttr().Get() - ADAPTER_FLANGE_RADIUS_M) < 1e-7
    assert abs(adapter.GetHeightAttr().Get() - ADAPTER_FLANGE_HEIGHT_M) < 1e-7
    print("VERIFY OK: single articulation root at the Franka base; all "
          "FR3 + Inspire hand links/joints present.")
    print("=" * 70)


def main() -> None:
    hand_urdf = MODULE_DIR / "urdf" / f"{HAND_ROBOT_NAME}.urdf"
    hand_usd_dir = MODULE_DIR / "urdf" / HAND_ROBOT_NAME

    source_urdf = args_cli.source_urdf.resolve()
    source_mesh_dir = source_urdf.parent.parent / "meshes"
    mesh_files = extract_hand_urdf(source_urdf, hand_urdf)
    mesh_dir = MODULE_DIR / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for mesh_name in mesh_files:
        src = source_mesh_dir / mesh_name
        if not src.is_file():
            raise FileNotFoundError(f"Hand mesh missing: {src}")
        shutil.copy2(src, mesh_dir / mesh_name)
    print(f"Extracted hand URDF -> {hand_urdf} ({len(mesh_files)} meshes vendored)")

    vendor_arm_usd(args_cli.fr3_source_dir.resolve())
    print(f"Vendored FR3 arm USD -> {MODULE_DIR / 'fr3_no_hand.usd'}")

    if args_cli.skip_convert and (hand_usd_dir / f"{HAND_ROBOT_NAME}.usd").is_file():
        hand_usd = hand_usd_dir / f"{HAND_ROBOT_NAME}.usd"
        print(f"Reusing converted hand USD: {hand_usd}")
    else:
        hand_usd = convert_hand_urdf(hand_urdf, hand_usd_dir)
        updated = author_hand_drive_gains(hand_usd)
        print(f"Converted hand USD -> {hand_usd} (baked gains on {updated} drives)")

    out_path = compose(hand_usd, tuple(args_cli.mount_xyz), tuple(args_cli.mount_quat))
    verify(out_path, tuple(args_cli.mount_xyz), tuple(args_cli.mount_quat))


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
