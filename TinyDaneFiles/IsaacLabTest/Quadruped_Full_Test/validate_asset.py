"""Offline validation. Run with Python 3; does not require Isaac Sim."""
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

folder = Path(__file__).resolve().parent
robot = ET.parse(folder/'quadruped_full_test.urdf').getroot()
report = json.loads((folder/'model_report.json').read_text())
links = {x.attrib['name']:x for x in robot.findall('link')}
joints = {x.attrib['name']:x for x in robot.findall('joint')}
legs = ('FL','FR','RL','RR')
assert len(links)==13 and len(joints)==12
origins = {'trunk':[0.,0.,0.]}
for leg in legs:
    for name,parent,child,axis in [('hip','trunk',leg+'_hip',[1,0,0]),
                                  ('thigh',leg+'_hip',leg+'_thigh',[0,1,0]),
                                  ('knee',leg+'_thigh',leg+'_calf',[0,1,0])]:
        j = joints[leg+'_'+name+'_joint']
        assert j.attrib['type']=='revolute'
        assert j.find('parent').attrib['link']==parent
        assert j.find('child').attrib['link']==child
        actual = list(map(float,j.find('axis').attrib['xyz'].split()))
        assert math.dist(axis,actual)<1e-9
        shift = list(map(float,j.find('origin').attrib['xyz'].split()))
        origins[child] = [origins[parent][i]+shift[i] for i in range(3)]
        assert math.dist(origins[child],report['links'][child]['origin_root_m'])<1e-10
        limits = j.find('limit').attrib
        assert abs(float(limits['lower'])+math.radians(10))<1e-10
        assert abs(float(limits['upper'])-math.radians(10))<1e-10
    assert abs(math.dist(origins[leg+'_thigh'],origins[leg+'_calf'])-.079)<1e-8
    assert (origins[leg+'_thigh'][1]>0)==(leg[1]=='L')
for side in ('L','R'):
    assert origins['F'+side+'_thigh'][0]>origins['R'+side+'_thigh'][0]
    assert abs(origins['F'+side+'_thigh'][0]-origins['R'+side+'_thigh'][0]-.14965)<1e-8

triangles = 0
for name,link in links.items():
    assert float(link.find('inertial/mass').attrib['value'])>0
    a = {k:float(v) for k,v in link.find('inertial/inertia').attrib.items()}
    xx,yy,zz,xy,xz,yz = [a[k] for k in ('ixx','iyy','izz','ixy','ixz','iyz')]
    assert xx>0 and xx*yy-xy*xy>0
    assert xx*(yy*zz-yz*yz)-xy*(xy*zz-xz*yz)+xz*(xy*yz-xz*yy)>0
    for m in link.findall('visual/geometry/mesh'):
        path=folder/m.attrib['filename']
        with path.open('rb') as f:
            f.read(80); n=struct.unpack('<I',f.read(4))[0]
        assert path.stat().st_size==84+50*n and n>0
        triangles+=n
    for col in link.findall('collision'):
        shape=list(col.find('geometry'))[0]
        assert shape.tag in ('box','sphere')
        assert all(float(v)>0 for v in next(iter(shape.attrib.values())).split())

servo_rows=[r for r in report['body_assignments'] if r['assumption'].startswith('Servo:')]
assert len(servo_rows)==12 and len({r['path'] for r in servo_rows})==12
assert all(abs(r['mass_kg']-.063)<1e-12 for r in servo_rows)
assert len({(r['path'],r['body']) for r in report['body_assignments']})==len(report['body_assignments'])
assert abs(sum(r['mass_kg'] for r in report['body_assignments'])+.30-report['estimated_total_mass_kg'])<1e-10

# Regression against the previously tested first-leg asset when available.
old_folder=folder.parent/'Quadruped_FL_Test'
if old_folder.exists():
    old=ET.parse(old_folder/'quadruped_FL_test.urdf').getroot()
    for link in old.findall('link'):
        assert ET.tostring(link).strip()==ET.tostring(links[link.attrib['name']]).strip()
        mesh=link.find('visual/geometry/mesh').attrib['filename']
        assert (folder/mesh).read_bytes()==(old_folder/mesh).read_bytes()
    for joint in old.findall('joint'):
        assert ET.tostring(joint).strip()==ET.tostring(joints[joint.attrib['name']]).strip()
    print('PASS: trunk and all tested FL links, meshes and joints unchanged.')
print('PASS: 13 links, 12 connected joints, correct leg labels and 79-mm thighs.')
print('PASS: valid mesh files, collision sizes, positive masses and inertia tensors.')
print('PASS: 12 unique 63-g servos, no double-counted body assignments; payload added once.')
print('Estimated mass (kg):',report['estimated_total_mass_kg'])
print('Visual triangles:',triangles)
print('Full-robot Isaac Sim motion test remains to be performed.')
