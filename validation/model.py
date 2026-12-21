"""Verify expanded Xacro, inertia tensors, CAD scale, SDF conversion and track geometry."""
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import numpy as np

desc = Path('src/mct443s_description')
model = desc/'urdf/simulation.urdf.xacro'
report = dict(mass_kg=0., links={}, mesh_extents_m={}, worlds={})
with TemporaryDirectory() as work:
    for mode in ('false','true'):
        path = Path(work)/'model.urdf'
        subprocess.run(['xacro',model,'low_traction:='+mode,'-o',path],check=True)
        subprocess.run(['check_urdf',path],check=True,stdout=subprocess.DEVNULL)
        sdf = ET.fromstring(subprocess.check_output(['gz','sdf','-p',path]))
        wheels = sdf.findall(".//plugin[@name='gz::sim::systems::WheelSlip']/wheel")
        assert len(wheels) == (2 if mode=='true' else 0)
        assert sdf.findtext(".//plugin[@name='gz::sim::systems::JointStatePublisher']/update_rate")=='50'
        assert sdf.findtext(".//plugin[@name='gz::sim::systems::DiffDrive']/wheel_radius")=='0.034'
        assert sdf.findtext(".//plugin[@name='gz::sim::systems::DiffDrive']/wheel_separation")=='0.1885'
        urdf = ET.parse(path)
        for sensor in sdf.findall('.//sensor'):
            report[sensor.get('name')] = sensor.findtext('pose')
for link in urdf.findall('link'):
    name = link.get('name')
    inertial = link.find('inertial')
    if inertial is None:
        assert name in ('base_footprint','camera_optical_frame')
        continue
    m = float(inertial.find('mass').get('value'))
    inertia = inertial.find('inertia')
    mat = [[float(inertia.get('i'+''.join(sorted((i,j))))) for j in 'xyz'] for i in 'xyz']
    values = np.linalg.eigvalsh(mat)
    assert m>0 and values.min()>0 and values[2]<=values[0]+values[1]
    report['links'][name] = [m,values.tolist()]
    report['mass_kg'] += m
for mesh in urdf.findall('.//mesh'):
    path = desc/mesh.get('filename').removeprefix('package://mct443s_description/')
    facets = np.fromfile(path,dtype=[('normal','<3f'),('xyz','<9f'),('attr','<u2')],offset=84)
    extent = np.ptp(facets['xyz'].reshape(-1,3),axis=0)
    assert np.isfinite(extent).all() and extent.min()>0
    if 'Wheel' in path.name:
        assert np.allclose(extent[[0,2]], .068, atol=.001)
    report['mesh_extents_m'][path.name] = extent.tolist()
for side in ('Left','Right'):
    j = urdf.find(f"joint[@name='{side}_Wheel_Joint']")
    assert j.get('type')=='continuous' and j.find('axis').get('xyz')=='0 1 0'
assert urdf.find("joint[@name='Castor_Wheel_Joint']").get('type')=='fixed'
assert urdf.find(".//collision/geometry/sphere").get('radius')=='0.0045'
for name, color in [('body_blue','87D0FD'),('wheel_blue','2E3A9E')]:
    rgba = urdf.find(f"material[@name='{name}']/color").get('rgba').split()
    assert ''.join(f'{round(float(c)*255):02X}' for c in rgba[:3])==color
for name in ('task1','task2','empty'):
    path = Path('src/mct443s_simulation/worlds')/(name+'.sdf')
    subprocess.run(['gz','sdf','-k',path],check=True,stdout=subprocess.DEVNULL)
    tree = ET.parse(path)
    assert tree.findtext('.//max_step_size')=='0.001'
    assert '0.984313725 0.807843137 0.694117647 1' in [x.text for x in tree.findall('.//diffuse')]
    tape = tree.findall(f".//model[@name='{name}_tape']/link/visual")
    lines = sorted(float(v.findtext('pose','0 0').split()[1]) for v in tape)
    assert lines == {'empty':[],'task1':[-.2,.2],'task2':[-.4,0,.4]}[name]
    assert all(v.findtext('geometry/box/size').startswith('10 ') for v in tape)
    if name=='task2':
        for box, xy in [('right_obstacle_4m',[-1,-.2]),('left_obstacle_8m',[3,.2])]:
            assert list(map(float,tree.findtext(f".//model[@name='{box}']/pose").split()[:2]))==xy
    report['worlds'][name]=lines
print(json.dumps(report,indent=2))
