"""Optional: run after manual import, in Isaac Sim's Script Editor, while stopped.
Sets all twelve drives and adds a Physics Scene if absent. Does not save or play.
"""
import math
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

assert omni.timeline.get_timeline_interface().is_stopped(), 'Press Stop before running.'
stage = omni.usd.get_context().get_stage()
assert stage, 'Import quadruped_full_test.urdf first.'
assert abs(UsdGeom.GetStageMetersPerUnit(stage) - 1) < 1e-9, 'Expected a metre-based imported stage.'

expected = {leg + '_' + part + '_joint' for leg in ('FL', 'FR', 'RL', 'RR') for part in ('hip', 'thigh', 'knee')}
matches = [p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint) and p.GetName() in expected]
assert len(matches) == 12 and {p.GetName() for p in matches} == expected, 'Expected exactly one full robot with 12 joints.'

roots = {p.GetPath().GetParentPath().GetParentPath() for p in matches}
assert len(roots) == 1, 'Joints must belong to the same imported robot.'
root = next(iter(roots))

# --- Replaced the old fixed joint check with the new explicit check ---
root_joint = UsdPhysics.FixedJoint(
    stage.GetPrimAtPath(root.AppendPath("Physics/root_joint"))
)

assert root_joint, "Root fixed joint was not found."
assert root_joint.GetJointEnabledAttr().Get(), "Root joint is disabled."
assert not stage.GetPrimAtPath(root).HasAPI(UsdPhysics.RigidBodyAPI), \
    "Robot container unexpectedly has rigid-body physics."
assert root_joint.GetBody0Rel().GetTargets() == [root], \
    "Unexpected root-joint Body 0."
assert root_joint.GetBody1Rel().GetTargets() == [
    root.AppendPath("Geometry/trunk")
], "Unexpected root-joint Body 1."
# ---------------------------------------------------------------------

scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
assert len(scenes) <= 1, 'Multiple Physics Scenes: use a clean stage for this test.'

with Usd.EditContext(stage, stage.GetRootLayer()):
    for p in matches:
        drive = UsdPhysics.DriveAPI.Apply(p, 'angular')
        drive.CreateTypeAttr('force')
        drive.CreateMaxForceAttr(1.0)
        drive.CreateStiffnessAttr(10.0 * math.pi / 180)
        drive.CreateDampingAttr(.5 * math.pi / 180)
        drive.CreateTargetPositionAttr(0.0)
        drive.CreateTargetVelocityAttr(0.0)
    if not scenes:
        assert not stage.GetPrimAtPath('/PhysicsScene'), 'PhysicsScene path is already used.'
        scene = UsdPhysics.Scene.Define(stage, '/PhysicsScene')
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)

print('Configured 12 position drives. Save the stage, then test one joint at a time at +5, -5, 0 degrees.')