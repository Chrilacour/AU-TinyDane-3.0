QUADRUPED GEOMETRY EXPORT

1. Extract the ZIP. Register the QuadrupedExport folder containing the .py
   and .manifest in Fusion Scripts and Add-Ins, as with QuadrupedExtract.
2. Open Quadruped_Simulation_Prep. Activate the top-level component.
   Keep its current pose. Existing joints can remain untouched.
3. Run QuadrupedExport. Select three CIRCULAR EDGES on the FRONT-LEFT leg:
   - Hip swing: central body-fixed servo output / shoulder support bearing rim.
   - Thigh: upper-leg pivot rim, coaxial with the 35T shoulder pulley.
   - Knee: knee axle rim, coaxial with the 39T knee pulley.
   Select a shaft/bearing rim, never a bolt hole or tooth.
   Orbit/zoom as needed. Escape cancels selection without writing an export.
4. Choose an output folder. Send back quadruped_geometry_<timestamp>.zip.

Does not edit/save the CAD, alter joints, or apply materials.
Requires top-level RG_trunk, FL_hip, FL_thigh, FL_calf rigid groups.
Rejects overlapping group members. Includes descendant occurrences of members.
The selections must be on the respective parent/child group components.

OUTPUT
Four group preview meshes in the root frame, in METRES (STL is unitless).
All native solid body meshes (including ungrouped and hidden bodies) for later
assembly and duplicate review. Do not import native meshes without transforms.
JSON records native physical properties, occurrence transforms and axes.
Hidden bodies are recorded individually, excluded from group preview meshes.
Default CAD masses are NOT accepted physical robot masses.

The model is not yet a validated URDF. Axis positions, group placement,
hidden duplicates, material overrides, collisions and joint limits need review.
Joint axis sign is standardized geometrically, not calibrated to servo angle.
Flexible assembly placements require checking against recorded proxy matrices.

Validated locally: Python syntax and pure geometry/STL helpers.
Full Fusion execution must be checked on the user's open assembly.

API references consulted:
https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_MeshManager_createMeshCalculator.htm
https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_TriangleMeshCalculator.htm
https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/core_UserInterface_selectEntity.htm
https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/SelectionFilters_UM.htm
https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_Occurrence_transform2.htm
