# Full quadruped: 12-joint bench test

This extends the front-left leg model whose movement you tested successfully.
It contains the trunk and four legs: 13 rigid links and 12 revolute joints.
The original trunk and front-left geometry, mass properties and joints are preserved.
The other legs use their actual Fusion occurrences and reference poses.

## Import and test in Isaac Sim 6.0.1

1. Save your working front-left test scene. Extract this ZIP into a separate folder.
2. In a fresh stage, choose File > Import > `quadruped_full_test.urdf`.
3. Use Base Type **Fixed**. Leave Collision From Visuals, Allow Self-Collision
   and Merge Mesh **off**. The URDF already supplies collision shapes.
4. Configure all 12 revolute joints with the successful bench drive settings:

   | Drive > Angular field | Value shown in USD Properties |
   |---|---|
   | Type | force |
   | Max Force | 1.0 |
   | Target Position | 0 |
   | Target Velocity | 0 |
   | Stiffness | 0.1745329252 |
   | Damping | 0.00872664626 |

   These USD angular gains correspond to 10 Nm/rad and 0.5 Nm s/rad.
   Do not enter 10 and 0.5 in the USD Properties fields.
5. Add one Physics Scene if the stage has none. No ground plane yet.
   Alternatively, open `setup_bench.py` in Isaac Sim's Script Editor and run it
   while stopped: it performs steps 4 and 5 for this imported robot. It does not
   save or start simulation. This optional script is syntax-checked but has not
   been executed in Isaac Sim here.
6. Save As `full_robot_bench_v01.usd` inside this folder. Keep all generated
   files together because the saved USD can reference other files.
7. Press Play. The trunk should stay fixed. Test one joint at a time:
   target +5 degrees, then -5, then 0. Start FR knee, thigh, hip; repeat RL and RR.
   Confirm calf-only, thigh+calf, and whole-leg motion respectively.
8. Stop if links separate, jump, or oscillate strongly. Record which joint and
   any Console error. Otherwise return every target to zero and save while stopped.

The four-leg model has passed offline checks but still needs this Isaac Sim test.
No Fusion editing or further group selection is required for this version.

## Frames and mechanism

+X forward, +Y robot-left, +Z up. FL/FR are front-left/front-right;
RL/RR are rear-left/rear-right. Every leg has:

`trunk -> hip (X rotation) -> thigh (Y rotation) -> calf (Y rotation)`

All link axes are parallel to the root axes at q=0. Signs use the right-hand rule,
not physical servo polarity. The CAD reference pose defines zero individually
for each leg. Left and right poses differ slightly in the source CAD; this model
preserves them. A balanced standing pose and ground clearance are a later step.
The thigh pivot spacing is 79 mm in every leg.

The new thigh/knee pivots are transferred from the confirmed FL pivots through
the same native upper-leg part. Hip pivot lines use the matching 22-mm bearing
frames. The chosen point along a rotation axis need not be at the width centre.

Knees are directly actuated for this simplified model. The 35:39 belt transmission
is not simulated physically. Drive gears are included in hip mass/visuals; idlers
in thigh; 39T pulley in calf. Do not interpret simulated joint targets as physical
servo angles. A later hardware mapping must account for thigh motion and gearing.

## Masses, collisions and limits

PLA 1240 kg/m3; aluminium leg plates 2700; rubber 1100; bearings 7850.
Each of the 12 servos is 63 g. A single 300-g electronics/battery allowance is
added to the trunk at the CAD origin. These are assumptions, not measured robot
mass or inertia. See `model_report.json` and `mass_assignments.csv` for details.

Collisions use boxes around major components and 10-mm foot spheres; no detailed
gear contact or rubber deformation. Keep self-collision off for the bench test.
Visual meshes use 0.35-mm vertex clustering; inertias use exact CAD properties
rescaled to the assumed materials. Two nested housing occurrences are excluded
so each leg has one intended outer housing, without duplicate casing mass.

Limits +/-10 degrees, 1 Nm effort and 0.5 rad/s velocity are **test settings**,
not measured servo ratings or the robot's full motion range. The fixed-base test
does not demonstrate balance, walking or realistic actuator performance.

## Reproduction

`python validate_asset.py` checks the delivered URDF and meshes without Isaac Sim.
`python build_robot_asset.py PATH_TO_FUSION_EXPORT` rebuilds from the original
export directory containing `robot_geometry.json` and `native_meshes`.
The builder uses the saved root-context proxy transforms, not the original
precombined group meshes. Generated files go into `Quadruped_Full_Test` beside
the builder. The raw export is not modified or included in this small package.

Documentation:
- https://docs.isaacsim.omniverse.nvidia.com/6.0.1/importer_exporter/ext_isaacsim_asset_importer_urdf.html
- https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.2/dev_guide/schemas/usdphysics.html
