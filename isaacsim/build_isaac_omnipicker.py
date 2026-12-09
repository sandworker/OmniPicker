"""Import the experimental OmniPicker model and author PhysX mimic constraints."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from isaacsim import SimulationApp

APP = SimulationApp({"headless": True})
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

from build_isaac_omnipicker import FOLLOWER_MULTIPLIERS, build_isaac_urdf


def main(scratch):
    urdf = build_isaac_urdf()
    output_dir = ROOT / "isaacsim" / "converted"
    importer = URDFImporter(URDFImporterConfig(
        urdf_path=str(urdf),
        usd_path=scratch,
        merge_fixed_joints=False,
        merge_mesh=False,
        allow_self_collision=False,
        fix_base=True,
        joint_drive_type="force",
        joint_target_type="position",
        run_asset_transformer=False,
        run_multi_physics_conversion=False,
    ))
    usd_path = Path(importer.import_urdf())
    stage = Usd.Stage.Open(str(usd_path))
    if not stage:
        raise RuntimeError(f"Could not open imported stage: {usd_path}")

    joints = {prim.GetName(): prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Joint)}
    master = joints.get("finger_joint")
    if master is None:
        raise RuntimeError("URDF importer dropped finger_joint")
    master_drive = UsdPhysics.DriveAPI.Apply(master, "angular")
    master_drive.GetStiffnessAttr().Set(20.0 / (180.0 / 3.141592653589793))
    master_drive.GetDampingAttr().Set(10.0 / (180.0 / 3.141592653589793))
    master_drive.GetMaxForceAttr().Set(20.0)
    master_drive.GetTargetPositionAttr().Set(0.0)

    root_api = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath("/omnipicker/Geometry/base_link"))
    root_api.CreateSolverPositionIterationCountAttr(64)
    root_api.CreateSolverVelocityIterationCountAttr(16)
    for prim in joints.values():
        if prim.IsA(UsdPhysics.RevoluteJoint):
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr(.001)

    for name, multiplier in FOLLOWER_MULTIPLIERS.items():
        follower = joints.get(name)
        if follower is None:
            raise RuntimeError(f"URDF importer dropped follower joint {name}")
        mimic = PhysxSchema.PhysxMimicJointAPI.Apply(follower, UsdPhysics.Tokens.rotZ)
        mimic.GetReferenceJointRel().SetTargets([master.GetPath()])
        mimic.GetGearingAttr().Set(-multiplier)
        mimic.GetOffsetAttr().Set(0.0)
        mimic.GetReferenceJointAxisAttr().Set(UsdPhysics.Tokens.rotZ)
        mimic.GetNaturalFrequencyAttr().Set(300.0)
        mimic.GetDampingRatioAttr().Set(1.0)

    # The fourth (massless) CAD frame marks the second pivot on each jaw.
    # Close the loop with a ball joint outside the articulation tree: the
    # original revolutes already constrain the motion to the linkage plane.
    cache = UsdGeom.XformCache()
    for side in ("narrow", "wide"):
        bodies = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdGeom.Xform)}
        jaw = bodies[f"hand_{side}3_Link"]
        loop = bodies[f"hand_{side}_loop_Link"]
        pin = cache.GetLocalToWorldTransform(bodies[f"hand_{side}4_Link"]).ExtractTranslation()
        joint = UsdPhysics.SphericalJoint.Define(stage, f"/omnipicker/Physics/{side}_pin")
        joint.CreateExcludeFromArticulationAttr(True)
        for body, rel, pos in ((jaw, joint.CreateBody0Rel(), joint.CreateLocalPos0Attr()),
                               (loop, joint.CreateBody1Rel(), joint.CreateLocalPos1Attr())):
            rel.SetTargets([body.GetPath()])
            pos.Set(Gf.Vec3f(cache.GetLocalToWorldTransform(body).GetInverse().Transform(pin)))
    # Only the master should apply a position drive.
    for follower in joints.values():
        if follower != master and follower.HasAPI(UsdPhysics.DriveAPI, "angular"):
            follower.RemoveAPI(UsdPhysics.DriveAPI, "angular")
    usd_path = output_dir / "omnipicker_isaac/omnipicker_isaac.usda"
    usd_path.parent.mkdir(parents=True, exist_ok=True)
    stage.GetRootLayer().Export(str(usd_path))
    print(f"OMNIPICKER_USD={usd_path}")
    print(f"OMNIPICKER_ROOT={stage.GetDefaultPrim().GetPath()}")
    print(f"OMNIPICKER_JOINTS={len(joints)}")
    print(f"OMNIPICKER_DRIVER={master.GetPath()}")
    print(f"OMNIPICKER_MIMICS={len(FOLLOWER_MULTIPLIERS)}")


try:
    with TemporaryDirectory() as scratch:
        main(scratch)
except Exception:
    traceback.print_exc()
    APP.close(exit_code=1)
    raise
else:
    APP.close()
