"""Read-only Fusion geometry export and three user-selected pivot axes.
Run in Fusion. No CAD joints, materials, placements or documents are modified.
"""
import datetime
import json
import math
import os
import struct
import traceback
import zipfile
import adsk.core
import adsk.fusion

GROUPS = ('RG_trunk', 'FL_hip', 'FL_thigh', 'FL_calf')
IDENTITY = [[float(i == j) for j in range(4)] for i in range(4)]


def items(c):
    return [c.item(i) for i in range(c.count)]


def xyz(p):
    return [p.x, p.y, p.z]


def matrix(m):
    return [[m.getCell(i, j) for j in range(4)] for i in range(4)]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(m, p, vector=False):
    return [sum(m[i][j]*p[j] for j in range(3)) + (0 if vector else m[i][3]) for i in range(3)]


def normal(a, b, c):
    u, v = [b[i]-a[i] for i in range(3)], [c[i]-a[i] for i in range(3)]
    n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
    length = math.sqrt(sum(x*x for x in n))
    return [x/length for x in n] if length else [0., 0., 0.]


def write_stl(path, pieces):
    count = sum(len(indices)//3 for vertices, indices in pieces)
    with open(path, 'xb') as f:
        f.write(b'QuadrupedExport: metres, Fusion root axes'.ljust(80, b' '))
        f.write(struct.pack('<I', count))
        for vertices, indices in pieces:
            for i in range(0, len(indices), 3):
                a, b, c = [vertices[indices[i+j]] for j in range(3)]
                f.write(struct.pack('<12fH', *(normal(a, b, c)+a+b+c), 0))
    return count


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    progress = None
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open Quadruped_Simulation_Prep in Design first.')
            return
        root = design.rootComponent
        if design.activeComponent != root:
            ui.messageBox('Activate the top-level robot component in the Browser, then run again.')
            return
        groups = {g.name: g for g in items(root.rigidGroups) if g.name in GROUPS}
        missing = set(GROUPS)-set(groups)
        if missing:
            raise ValueError('Missing top-level rigid groups: '+', '.join(sorted(missing)))

        # allOccurrences returns occurrence proxies. Resolve their native local
        # transforms through the full path, so nested transforms are applied once.
        occs = {o.fullPathName: o for o in items(root.allOccurrences)}
        transforms = {}
        def world(path):
            if path not in transforms:
                occ = occs[path]
                native = occ.nativeObject or occ
                local = matrix(native.transform2)
                parent = path.rsplit('+', 1)[0] if '+' in path else None
                transforms[path] = multiply(world(parent), local) if parent else local
            return transforms[path]
        for path in occs:
            world(path)
        members = {}
        for name, group in groups.items():
            explicit = [o.fullPathName for o in items(group.occurrences)]
            if any(p not in occs for p in explicit):
                raise ValueError('Cannot resolve group members for '+name)
            members[name] = sorted(p for p in occs if any(p == m or p.startswith(m+'+') for m in explicit))
        for path in occs:
            owners = [g for g in GROUPS if path in members[g]]
            if len(owners) > 1:
                raise ValueError('Occurrence belongs to multiple link groups: '+path+'\n'+str(owners))

        ui.messageBox('Select THREE circular edges on the FRONT-LEFT leg, one at a time.\n\n'
                      '1. Hip swing: centre of the body-fixed servo output / shoulder support bearing.\n'
                      '2. Thigh: centre of the upper-leg pivot (coaxial with the 35-tooth pulley).\n'
                      '3. Knee: centre of the knee axle / 39-tooth pulley.\n\n'
                      'Choose the central shaft or bearing rim, NOT a bolt hole or gear tooth.\n'
                      'You can orbit and zoom between selections. Escape cancels.\n'
                      'The model will not be changed.')
        axes = []
        specs = [('FL_hip_joint', 'HIP SWING', ('RG_trunk', 'FL_hip')),
                 ('FL_thigh_joint', 'THIGH PIVOT', ('FL_hip', 'FL_thigh')),
                 ('FL_knee_joint', 'KNEE PIVOT', ('FL_thigh', 'FL_calf'))]
        for name, label, allowed in specs:
            while True:
                try:
                    sel = ui.selectEntity(label+': select the CENTRAL shaft/bearing circular edge', 'CircularEdges')
                except RuntimeError:
                    ui.messageBox('Selection cancelled. No export was written and the model was not changed.')
                    return
                edge = adsk.fusion.BRepEdge.cast(sel.entity)
                occurrence = edge.assemblyContext
                path = occurrence.fullPathName if occurrence else ''
                if path not in occs or not any(path in members[g] for g in allowed):
                    ui.messageBox('Choose an edge on one of these groups: '+', '.join(allowed)+
                                  '\nFor the thigh axis, a circular rim on the thigh plate is suitable.')
                    continue
                native = edge.nativeObject or edge
                curve = native.geometry
                circle = adsk.core.Circle3D.cast(curve) or adsk.core.Arc3D.cast(curve)
                if not circle:
                    ui.messageBox('This edge is not a geometric circle. Select another circular rim.')
                    continue
                centre = transform(world(path), xyz(circle.center))
                direction = transform(world(path), xyz(circle.normal), True)
                length = math.sqrt(sum(x*x for x in direction))
                direction = [x/length for x in direction]
                dominant = max(range(3), key=lambda i: abs(direction[i]))
                if direction[dominant] < 0:
                    direction = [-x for x in direction]
                axes.append({'name': name, 'parent_group': allowed[0], 'child_group': allowed[1],
                             'point_root_m': [x*.01 for x in centre], 'axis_root': direction,
                             'selected_occurrence': path, 'edge_token': native.entityToken,
                             'selected_radius_m': circle.radius*.01,
                             'sign_convention': 'Largest root-axis component positive; not servo polarity.'})
                break

        dialog = ui.createFolderDialog()
        dialog.title = 'Choose output folder for quadruped export ZIP'
        if dialog.showDialog() != adsk.core.DialogResults.DialogOK:
            return
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        out = os.path.join(dialog.folder, 'quadruped_geometry_'+stamp)
        os.makedirs(os.path.join(out, 'native_meshes'))
        os.makedirs(os.path.join(out, 'group_meshes'))
        result = {'schema_version': 1, 'document': app.activeDocument.name,
                  'fusion_version': app.version, 'robot_axes': {'forward': '+X', 'left': '+Y', 'up': '+Z'},
                  'joint_axes': axes, 'group_members': members, 'body_definitions': [], 'occurrences': [],
                  'notes': ['No CAD edits. Existing joints are not exported as robot joints.',
                            'STL coordinates are METRES. Group STL meshes use the Fusion ROOT frame.',
                            'Native meshes and mass properties use the native component frame.',
                            'Current assembly pose is the geometric reference, not calibrated servo zero.',
                            'All solid native bodies exported individually, including hidden bodies.',
                            'Group preview STLs include only bodies with native isVisible=True.',
                            'Visibility is not a final mass inclusion decision. Check hidden duplicates.',
                            'World transforms compose native local transforms along occurrence paths.',
                            'Also record proxy transform2 for placement review, especially flexible assemblies.',
                            'CAD material masses are uncorrected. Servo mass must be overridden to 0.063 kg.',
                            'Limits, actuators, collisions and transmission coupling remain to be defined.']}
        cache = {}
        pieces = {name: [] for name in GROUPS}
        progress = ui.createProgressDialog()
        progress.isCancelButtonShown = False
        progress.show('Quadruped geometry export', 'Occurrence %v of %m', 0, len(occs), 0)
        for number, (path, occ) in enumerate(occs.items()):
            progress.progressValue = number
            row = {'path': path, 'component_name': occ.component.name,
                   'transform_root_cm': world(path), 'proxy_transform2_cm': matrix(occ.transform2),
                   'is_visible': occ.isVisible, 'body_ids': []}
            for body in items(occ.component.bRepBodies):
                if not body.isSolid:
                    continue
                token = body.entityToken
                if token not in cache:
                    ident = 'body_%03d' % len(cache)
                    calc = body.meshManager.createMeshCalculator()
                    calc.surfaceTolerance = 0.01  # 0.1 mm surface deviation
                    calc.maxNormalDeviation = math.radians(15)
                    mesh = calc.calculate()
                    vertices = [xyz(p) for p in mesh.nodeCoordinates]
                    indices = list(mesh.nodeIndices)
                    if not indices or len(indices) % 3:
                        raise ValueError('Invalid mesh for '+path+'/'+body.name)
                    cache[token] = (ident, vertices, indices)
                    meshpath = 'native_meshes/'+ident+'.stl'
                    write_stl(os.path.join(out, meshpath), [([[v*.01 for v in p] for p in vertices], indices)])
                    pp = body.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
                    result['body_definitions'].append({'id': ident, 'component_name': occ.component.name,
                        'name': body.name, 'token': token, 'native_visible': body.isVisible, 'mesh': meshpath,
                        'material': body.material.name if body.material else None,
                        'volume_cm3': pp.volume, 'cad_mass_kg': pp.mass,
                        'com_native_cm': xyz(pp.centerOfMass),
                        'xyz_inertia_raw_api_kg_cm2': list(pp.getXYZMomentsOfInertia())})
                ident, vertices, indices = cache[token]
                row['body_ids'].append(ident)
                owners = [g for g in GROUPS if path in members[g]]
                if owners and body.isVisible:
                    verts = [[v*.01 for v in transform(world(path), p)] for p in vertices]
                    pieces[owners[0]].append((verts, indices))
            result['occurrences'].append(row)
        result['group_meshes'] = {}
        for name in GROUPS:
            meshpath = 'group_meshes/'+name+'.stl'
            count = write_stl(os.path.join(out, meshpath), pieces[name])
            if count == 0:
                raise ValueError('Empty mesh for '+name+'. Ensure group bodies are visible and run again.')
            result['group_meshes'][name] = {'file': meshpath, 'triangles': count}
        with open(os.path.join(out, 'robot_geometry.json'), 'x', encoding='utf-8') as f:
            json.dump(result, f, indent=2, ensure_ascii=False, allow_nan=False)
        archive = out+'.zip'
        with zipfile.ZipFile(archive, 'x', zipfile.ZIP_DEFLATED) as z:
            for folder, dirs, files in os.walk(out):
                for name in files:
                    full = os.path.join(folder, name)
                    z.write(full, os.path.relpath(full, out))
        progress.hide()
        ui.messageBox('Export complete. The CAD model was not changed.\n\n'+archive+
                      '\n\nSend this ZIP to ChatGPT. It contains meshes and the three selected axes.')
    except Exception:
        if progress:
            progress.hide()
        ui.messageBox('Export stopped. The CAD model was not changed.\n'
                      'Any output folder may be incomplete. Send this error message:\n\n'+traceback.format_exc())
