"""Build the four-leg bench asset from read-only Fusion export. Standard library only."""
import argparse
import csv
import json
import math
import pathlib
import struct
import xml.etree.ElementTree as ET

BASE = pathlib.Path(__file__).resolve().parent
OUT = BASE/'Quadruped_Full_Test'
GROUPS = {'RG_trunk':'trunk', **{leg+'_'+part:leg+'_'+part for leg in ('FL','FR','RL','RR') for part in ('hip','thigh','calf')}}
CELL = .00035  # visual-only vertex clustering; inertia uses exact CAD properties


def vsub(a,b): return [a[i]-b[i] for i in range(3)]
def dot(a,b): return sum(x*y for x,y in zip(a,b))
def cross(a,b): return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def tr(m,p): return [dot(m[i][:3],p)+m[i][3] for i in range(3)]
def transpose(m): return list(map(list,zip(*m)))
def mm(a,b): return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def add(a,b): return [[a[i][j]+b[i][j] for j in range(3)] for i in range(3)]
def scale(a,s): return [[v*s for v in row] for row in a]
def pat(m,c): return [[m*((dot(c,c) if i==j else 0)-c[i]*c[j]) for j in range(3)] for i in range(3)]
def nums(a): return ' '.join('%.12g'%v for v in a)
def det(a): return dot(a[0],cross(a[1],a[2]))
def positive(a): return a[0][0]>0 and a[0][0]*a[1][1]-a[0][1]**2>0 and det(a)>0


def simplify(file):
    """Snap visual vertices to 0.35-mm cells, remove degenerate/duplicate faces.
    Full source bounds retained for collision proxies. Never used for inertia.
    """
    vertices=[]; keys={}; faces=[]; seen=set()
    lo=[float('inf')]*3; hi=[-float('inf')]*3
    with open(file,'rb') as f:
        f.read(80); n=struct.unpack('<I',f.read(4))[0]
        for chunk_start in range(0,n,10000):
            data=f.read(min(10000,n-chunk_start)*50)
            for rec in struct.iter_unpack('<12fH',data):
                face=[]
                for off in (3,6,9):
                    p=rec[off:off+3]
                    for j in range(3): lo[j]=min(lo[j],p[j]); hi[j]=max(hi[j],p[j])
                    key=tuple(round(x/CELL) for x in p)
                    idx=keys.get(key)
                    if idx is None:
                        idx=len(vertices); keys[key]=idx; vertices.append([k*CELL for k in key])
                    face.append(idx)
                if len(set(face))<3: continue
                key=tuple(sorted(face))
                if key in seen: continue
                seen.add(key)
                a,b,c=[vertices[i] for i in face]
                if dot(cross(vsub(b,a),vsub(c,a)),cross(vsub(b,a),vsub(c,a)))<1e-22: continue
                faces.append(face)
    return vertices,faces,lo,hi,n


def write_stl(file,vertices,faces):
    with open(file,'wb') as f:
        f.write(b'FL bench test; metres; link-local coordinates'.ljust(80,b' '))
        f.write(struct.pack('<I',len(faces)))
        for ids in faces:
            a,b,c=[vertices[i] for i in ids]
            normal=cross(vsub(b,a),vsub(c,a)); length=math.sqrt(dot(normal,normal))
            normal=[v/length for v in normal]
            f.write(struct.pack('<12fH',*(normal+a+b+c),0))


def body_inertia(b,m):
    ok,xx,yy,zz,xy,yz,xz=b['xyz_inertia_raw_api_kg_cm2']
    assert ok
    # Fusion values are inertia tensor entries about the native origin.
    tensor=[[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]]
    tensor=add(tensor,scale(pat(b['cad_mass_kg'],b['com_native_cm']),-1))
    tensor=scale(tensor,m/b['cad_mass_kg']*1e-4)  # kg cm2 -> kg m2
    assert positive(tensor), ('Non-positive body inertia',b['id'])
    return tensor


def rpy(r):
    return [math.atan2(r[2][1],r[2][2]),math.atan2(-r[2][0],math.hypot(r[0][0],r[1][0])),math.atan2(r[1][0],r[0][0])]



def inverse_point(m, p):
    return [sum(m[j][i]*(p[j]-m[j][3]) for j in range(3)) for i in range(3)]


def expand_legs(d):
    """Map verified FL membership to matching native parts in the other legs.
    Pivot points are transferred in native coordinates, NOT mirrored as meshes.
    Original FL axes and all actual CAD placements remain unchanged.
    """
    import copy
    occ = {o['path']:o for o in d['occurrences']}
    fl_prefix = 'ben_subassembly_mirror:2+'
    layouts = {
        'FL': (fl_prefix, 'Hylster(Mirror) (1):1', 3),
        'FR': ('ben_subassembly:1+', 'Hylster:1', 1),
        'RL': ('ben_subassembly_mirror:1+', 'Hylster(Mirror)(Mirror):1', 4),
        'RR': ('ben_subassembly:2+', 'Hylster(Mirror):1', 2),
    }
    originals = copy.deepcopy(d['group_members'])
    original_axes = copy.deepcopy(d['joint_axes'])
    extras = []
    for leg,(prefix,housing,index) in layouts.items():
        def mapped(path):
            if path.startswith(fl_prefix): return prefix + path[len(fl_prefix):]
            return {'Hylster(Mirror) (1):1':housing, '22mm leje:3':'22mm leje:'+str(index),
                    'servo_discPizzadiskinleg - Part 1:3':'servo_discPizzadiskinleg - Part 1:'+str(index)}[path]
        for part in ('hip','thigh','calf'):
            paths = [mapped(p) for p in originals['FL_'+part]]
            assert all(p in occ for p in paths)
            d['group_members'][leg+'_'+part] = paths
        drive = [prefix+'servo_discPizzadiskinleg - Part 1:1',
                 prefix+'tandhjul2:1+Component2:1',
                 prefix+'Tandhjul_Drive3:1+Healical Gear (29L@30.00):1']
        assert all(p in occ for p in drive)
        d['group_members'][leg+'_hip'].extend(drive)
        extras.extend(drive)
        if leg == 'FL': continue
        for a in original_axes:
            new_axis = copy.deepcopy(a)
            old_occ = occ[a['selected_occurrence']]
            point_cm = [v*100 for v in a['point_root_m']]
            native = inverse_point(old_occ['transform_root_cm'], point_cm)
            if a['name'] == 'FL_hip_joint':
                # All four 22-mm bearing occurrences share the same CAD body.
                # Transfer the confirmed hip axis using their local frames.
                corrected = tr(old_occ['proxy_transform2_cm'], native)
                native = inverse_point(occ['22mm leje:3']['proxy_transform2_cm'], corrected)
                target_path = '22mm leje:'+str(index)
                world_axis = [1.,0.,0.]
            else:
                target_path = mapped(a['selected_occurrence'])
                assert occ[target_path]['body_ids'] == old_occ['body_ids']
                world_axis = [0.,1.,0.]
            target = occ[target_path]
            # Encode the original exporter convention: main() subsequently
            # corrects point and axis using the actual root-context placement.
            new_axis['point_root_m'] = [v*.01 for v in tr(target['transform_root_cm'], native)]
            local_axis = [sum(target['proxy_transform2_cm'][j][i]*world_axis[j] for j in range(3)) for i in range(3)]
            new_axis['axis_root'] = [dot(target['transform_root_cm'][i][:3],local_axis) for i in range(3)]
            for key in ('name','parent_group','child_group'):
                new_axis[key] = a[key].replace('FL_',leg+'_')
            new_axis['selected_occurrence'] = target_path
            new_axis.pop('edge_token',None)
            new_axis['provenance'] = 'Transferred from confirmed FL pivot through matching native CAD component; hip uses shared 22-mm bearing frame.'
            if a['name']=='FL_hip_joint': new_axis.pop('selected_radius_m',None)
            d['joint_axes'].append(new_axis)
    assigned = [p for paths in d['group_members'].values() for p in paths]
    assert len(assigned)==len(set(assigned)), 'An occurrence belongs to multiple links'
    omitted = [o['path'] for o in d['occurrences'] if o['body_ids'] and o['path'] not in assigned]
    # Nested Hylsters duplicate the top-level casing at FR and are the wrong
    # handed casing at RR. Use exactly one designated outer casing per leg.
    assert set(omitted)=={'ben_subassembly:1+Hylster:1','ben_subassembly:2+Hylster:1'}, omitted
    d['full_model_audit'] = {'layouts':layouts,'omitted_nested_casings':omitted,
                            'assigned_occurrences':len(assigned),
                            'extra_drive_parts_lumped_in_hip':extras}
    return d


def main(source):
    OUT.mkdir(exist_ok=True); (OUT/'meshes').mkdir(exist_ok=True)
    d=expand_legs(json.loads((source/'robot_geometry.json').read_text(encoding='utf-8')))
    occ={o['path']:o for o in d['occurrences']}; bodies={b['id']:b for b in d['body_definitions']}
    axes=[]
    for a in d['joint_axes']:
        o=occ[a['selected_occurrence']]; old=o['transform_root_cm']; new=o['proxy_transform2_cm']
        native=[sum(old[j][i]*(a['point_root_m'][j]*100-old[j][3]) for j in range(3)) for i in range(3)]
        axis_native=[sum(old[j][i]*a['axis_root'][j] for j in range(3)) for i in range(3)]
        a['point_root_m']=[v*.01 for v in tr(new,native)]
        vec=[dot(new[i][:3],axis_native) for i in range(3)]
        a['axis_root']=[0. if abs(v)<1e-10 else v/math.sqrt(dot(vec,vec)) for v in vec]
        a.pop('edge_token',None); axes.append(a)
    origins={'trunk':[0.,0.,0.]}
    for a in axes: origins[GROUPS[a['child_group']]]=a['point_root_m']
    members={GROUPS[g]:list(m) for g,m in d['group_members'].items()}
    extras=d['full_model_audit']['extra_drive_parts_lumped_in_hip']
    used={bid for paths in members.values() for p in paths for bid in occ[p]['body_ids'] if bodies[bid]['native_visible']}
    cache={}; mesh_audit=[]
    for bid in sorted(used):
        b=bodies[bid]; mesh=simplify(source/b['mesh']); cache[bid]=mesh
        mesh_audit.append({'body':bid,'original_triangles':mesh[4],'visual_triangles':len(mesh[1])})
        print('Reduced',bid,mesh[4],'->',len(mesh[1]),flush=True)
    report={'frame':'+X forward, +Y left, +Z up','axes':axes,'links':{},'body_assignments':[],
            'visual_mesh_reduction':mesh_audit,'extra_drive_parts_lumped_in_hip':extras,
            'mapping_audit':d['full_model_audit'], 'note':'Four-leg fixed-base bench test. Estimated full mass; no real actuator calibration. Original left/right CAD reference poses differ.'}
    robot=ET.Element('robot',name='quadruped_full_bench')
    robot.append(ET.Comment('Four-leg bench asset. Limits +/-10 degrees and effort/velocity are TEST settings, not hardware specifications.'))
    colors={'trunk':'0.32 0.36 0.40 1','FL_hip':'0.22 0.46 0.68 1','FL_thigh':'0.72 0.75 0.78 1','FL_calf':'0.38 0.65 0.48 1'}
    previews={}
    for link,paths in members.items():
        origin=origins[link]; parts=[]; verts=[]; faces=[]; colliders=[]
        for path in paths:
            o=occ[path]; m=[row[:] for row in o['proxy_transform2_cm']]
            for i in range(3): m[i][3]*=.01
            rot=[row[:3] for row in m[:3]]
            assert abs(det(rot)-1)<1e-7, ('Non-rigid transform',path)
            bids=[bid for bid in o['body_ids'] if bodies[bid]['native_visible']]
            total_cad=sum(bodies[bid]['cad_mass_kg'] for bid in bids)
            for bid in bids:
                b=bodies[bid]; name=b['component_name'].lower()
                if 'cls6336' in name: mass=.063*b['cad_mass_kg']/total_cad; material='Servo: supplied 63 g per occurrence'
                elif name in ('overlaarv2','underlaar'): mass=b['volume_cm3']*.0027; material='Aluminium: assumed 2700 kg/m3'
                elif 'rubberball' in name: mass=b['volume_cm3']*.0011; material='Rubber: assumed 1100 kg/m3'
                elif 'leje' in name: mass=b['volume_cm3']*.00785; material='Bearing steel: assumed 7850 kg/m3'
                else: mass=b['volume_cm3']*.00124; material='PLA: assumed solid 1240 kg/m3 (including small brackets/spacers/horns)'
                com=tr(m,[v*.01 for v in b['com_native_cm']])
                ic=mm(mm(rot,body_inertia(b,mass)),transpose(rot))
                parts.append((mass,com,ic))
                report['body_assignments'].append({'link':link,'path':path,'body':bid,'mass_kg':mass,'assumption':material})
                vv,ff,lo,hi,n=cache[bid]; offset=len(verts)
                verts.extend(vsub(tr(m,v),origin) for v in vv)
                faces.extend([i+offset for i in f] for f in ff)
                # Simple collision boxes for major structure, measured native bounds.
                if ('rubberball' in name):
                    radius=(3*b['volume_cm3']*1e-6/(4*math.pi))**(1/3)
                    colliders.append(('sphere',vsub(com,origin),[0,0,0],[radius]))
                elif name in ('bug','servo_bone','servo_bone_1','overlaarv2','underlaar') or 'cls6336' in name or 'hylster' in name:
                    centre=[(lo[i]+hi[i])/2 for i in range(3)]
                    colliders.append(('box',vsub(tr(m,centre),origin),rpy(rot),[hi[i]-lo[i] for i in range(3)]))
        if link=='trunk':
            # Explicit missing electronics/battery placeholder, centred at CAD trunk frame.
            # Equivalent box dimensions are modeling choices, not measured battery size.
            mass=.30; dims=[.10,.06,.03]
            inertia=[[0.]*3 for _ in range(3)]
            for i in range(3): inertia[i][i]=mass*sum(dims[j]**2 for j in range(3) if i!=j)/12
            parts.append((mass,[0.,0.,0.],inertia))
        total=sum(m for m,c,i in parts)
        com=[sum(m*c[j] for m,c,i in parts)/total for j in range(3)]
        inertia=[[0.]*3 for _ in range(3)]
        for mass,c,ic in parts: inertia=add(inertia,add(ic,pat(mass,vsub(c,com))))
        assert positive(inertia)
        second=[[sum(inertia[k][k] for k in range(3))*.5*(i==j)-inertia[i][j] for j in range(3)] for i in range(3)]
        assert positive(second), ('Non-physical inertia triangle inequalities',link)
        filename='meshes/'+link+'.stl'; write_stl(OUT/filename,verts,faces)
        previews[link]={'vertices':verts,'faces':faces,'origin':origin}
        report['links'][link]={'mass_kg':total,'com_link_m':vsub(com,origin),'inertia_com_kg_m2':inertia,
                               'origin_root_m':origin,'visual_triangles':len(faces),'collision_shapes':len(colliders)}
        element=ET.SubElement(robot,'link',name=link)
        inertial=ET.SubElement(element,'inertial'); ET.SubElement(inertial,'origin',xyz=nums(vsub(com,origin)),rpy='0 0 0')
        ET.SubElement(inertial,'mass',value='%.12g'%total)
        ET.SubElement(inertial,'inertia',**{name:'%.12g'%inertia[i][j] for name,i,j in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]})
        visual=ET.SubElement(element,'visual'); geometry=ET.SubElement(visual,'geometry'); ET.SubElement(geometry,'mesh',filename=filename,scale='1 1 1')
        material=ET.SubElement(visual,'material',name=link+'_colour'); ET.SubElement(material,'color',rgba=colors['trunk' if link=='trunk' else 'FL_'+link.split('_')[1]])
        for n,(kind,c,angles,size) in enumerate(colliders):
            col=ET.SubElement(element,'collision',name=link+'_collision_'+str(n)); ET.SubElement(col,'origin',xyz=nums(c),rpy=nums(angles))
            geo=ET.SubElement(col,'geometry')
            ET.SubElement(geo,kind,**({'size':nums(size)} if kind=='box' else {'radius':nums(size)}))
    for a in axes:
        parent=GROUPS[a['parent_group']]; child=GROUPS[a['child_group']]
        joint=ET.SubElement(robot,'joint',name=a['name'],type='revolute')
        ET.SubElement(joint,'parent',link=parent); ET.SubElement(joint,'child',link=child)
        ET.SubElement(joint,'origin',xyz=nums(vsub(origins[child],origins[parent])),rpy='0 0 0')
        ET.SubElement(joint,'axis',xyz=nums(a['axis_root']))
        ET.SubElement(joint,'limit',lower='-0.174532925199',upper='0.174532925199',effort='1.0',velocity='0.5')
        ET.SubElement(joint,'dynamics',damping='0.05',friction='0')
    ET.indent(robot); ET.ElementTree(robot).write(OUT/'quadruped_full_test.urdf',encoding='utf-8',xml_declaration=True)
    report['estimated_total_mass_kg']=sum(r['mass_kg'] for r in report['links'].values())
    (OUT/'model_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    with open(OUT/'mass_assignments.csv','w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=['link','path','body','mass_kg','assumption']); writer.writeheader(); writer.writerows(report['body_assignments'])
    print(json.dumps(report['links'],indent=2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('source',type=pathlib.Path)
    main(parser.parse_args().source)
