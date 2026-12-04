"""Read-only Fusion inventory. Run inside Fusion, not standalone Python.

Does not edit, save, move, hide, suppress or export geometry in the design.
Writes one timestamped JSON file to a folder selected by the user.
"""
import datetime
import json
import os
import traceback
import adsk.core
import adsk.fusion


def items(collection):
    return [collection.item(i) for i in range(collection.count)]


def point(p):
    return [p.x, p.y, p.z]


def occurrence_ref(occ):
    if not occ:
        return None
    return {"path": occ.fullPathName, "name": occ.name,
            "component_name": occ.component.name}


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    warnings = []

    def read(label, callback):
        try:
            return callback()
        except Exception as exc:
            warnings.append(label + ": " + str(exc))
            return None

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("Open Quadruped_Simulation_Prep in the Design workspace first.")
            return
        dialog = ui.createFolderDialog()
        dialog.title = "Choose folder for the quadruped extraction JSON"
        if dialog.showDialog() != adsk.core.DialogResults.DialogOK:
            return

        root = design.rootComponent
        result = {
            "schema_version": 1,
            "document": app.activeDocument.name,
            "fusion_version": app.version,
            "created_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "notes": [
                "Read-only inventory, not a URDF or mesh export.",
                "Transforms are transform2 matrices in each occurrence's reported assembly context.",
                "Matrix entries are rows from getCell(row, column); translations are in cm.",
                "Group members are explicit API members; descendants are not silently added.",
                "Body physical properties are in the native component frame, using CAD materials.",
                "Inertia values are raw API output about component-frame origin, NOT a URDF COM tensor.",
                "Do not sum both parent and child mass. Only native direct solid bodies are measured here.",
                "Hidden bodies are inventoried too; visibility is not an instruction to discard mass.",
                "Joint endpoints are recorded as references, not validated mechanical connections."
            ],
            "units": {"length": "cm", "mass": "kg", "volume": "cm^3", "inertia": "kg*cm^2"},
            "occurrences": [], "components": [], "rigid_groups": [],
            "joint_references": [], "warnings": warnings
        }

        for occ in items(root.allOccurrences):
            row = occurrence_ref(occ)
            label = row["path"]
            row["assembly_context"] = read(label + " context", lambda: occurrence_ref(occ.assemblyContext))
            row["transform2"] = read(label + " transform", lambda: [
                [occ.transform2.getCell(r, c) for c in range(4)] for r in range(4)])
            for attr in ("isVisible", "isGrounded", "isReferencedComponent"):
                row[attr] = read(label + " " + attr, lambda a=attr: getattr(occ, a))
            row["child_paths"] = read(label + " children", lambda: [o.fullPathName for o in items(occ.childOccurrences)])
            result["occurrences"].append(row)

        # Component definitions are listed separately from their repeated instances.
        for index, comp in enumerate(items(design.allComponents)):
            record = {"index": index, "name": comp.name, "is_root": comp == root, "bodies": []}
            for body in items(comp.bRepBodies):
                br = {"name": body.name, "is_solid": body.isSolid}
                br["is_visible"] = read(body.name + " visibility", lambda: body.isVisible)
                br["material"] = read(body.name + " material", lambda: body.material.name if body.material else None)
                br["bounds_cm"] = read(body.name + " bounds", lambda: [point(body.boundingBox.minPoint), point(body.boundingBox.maxPoint)])
                if body.isSolid:
                    def physical():
                        pp = body.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
                        return {"mass_kg": pp.mass, "volume_cm3": pp.volume,
                                "center_of_mass_cm": point(pp.centerOfMass),
                                "xyz_inertia_raw_api": list(pp.getXYZMomentsOfInertia())}
                    br["physical_properties_component_frame"] = read(comp.name + "/" + body.name + " physical", physical)
                record["bodies"].append(br)
            result["components"].append(record)

            groups = read(comp.name + " rigid groups", lambda: items(comp.rigidGroups)) or []
            for group in groups:
                result["rigid_groups"].append({
                    "owner_component_index": index, "owner_component": comp.name,
                    "name": group.name,
                    "is_suppressed": read(group.name + " suppression", lambda: group.isSuppressed),
                    "members": read(group.name + " members", lambda: [occurrence_ref(o) for o in items(group.occurrences)])
                })
            for collection_name in ("joints", "asBuiltJoints"):
                joints = read(comp.name + " " + collection_name, lambda n=collection_name: items(getattr(comp, n))) or []
                for joint in joints:
                    jr = {"owner_component_index": index, "owner_component": comp.name,
                          "name": joint.name, "collection": collection_name}
                    for attr in ("occurrenceOne", "occurrenceTwo"):
                        jr[attr] = read(joint.name + " " + attr, lambda a=attr: occurrence_ref(getattr(joint, a)))
                    jr["is_suppressed"] = read(joint.name + " suppression", lambda: joint.isSuppressed)
                    result["joint_references"].append(jr)

        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = os.path.join(dialog.folder, "quadruped_extract_" + stamp + ".json")
        with open(path, "x", encoding="utf-8") as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        top_groups = [g["name"] for g in result["rigid_groups"] if g["owner_component"] == root.name]
        ui.messageBox("Extraction complete. The CAD model was not changed.\n\n"
                      + str(len(result["occurrences"])) + " occurrences\n"
                      + "Top-level groups: " + (", ".join(top_groups) or "NONE FOUND")
                      + "\nWarnings: " + str(len(warnings)) + " (recorded in JSON)\n\n"
                      + path + "\n\nSend this JSON file back to ChatGPT.")
    except Exception:
        ui.messageBox("Extraction failed; the CAD model was not changed.\n\n" + traceback.format_exc())
