QUADRUPED EXTRACT - version 1

Run inside Autodesk Fusion with Quadruped_Simulation_Prep active.
This script only reads the design and writes a timestamped JSON file.
It does not alter geometry, joints, visibility, grounding, materials or saved documents.

1. Keep this folder intact: QuadrupedExtract.py and QuadrupedExtract.manifest
   must remain together in a folder named QuadrupedExtract.
2. In Fusion open Utilities > Scripts and Add-Ins.
3. Click + > Script or add-in from device (older UI: + on Scripts tab).
4. Select this QuadrupedExtract folder.
5. Select QuadrupedExtract and click Run/play.
6. Choose a folder for the JSON output; the project folder is suitable.
7. Send the resulting quadruped_extract_*.json to ChatGPT.

No external Python installation or packages are required: Fusion runs the script.
If an API property is unavailable, its warning is recorded and other reads continue.
If a fatal error appears, send its message/screenshot.

Contains exact rigid-group members, occurrence transforms in their reported assembly
contexts, native body properties, visibility, and existing joint endpoint references.
It does not export meshes or infer joint axes, mechanical limits, real servo masses,
or motor parameters. CAD materials and hidden/duplicate bodies need review.
Raw inertia is about the component origin, not a ready-to-use URDF COM tensor.
Native component bodies and occurrence instances must be mapped without double counting.

Validation: static review; live Fusion execution still needs to be performed by you.
