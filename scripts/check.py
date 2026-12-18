"""Offline checks for the classroom demo. No ROS processes are started."""
import ast
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parents[1]
for base in ('scripts', 'pick_place', 'src/braccio_description', 'src/braccio_gazebo', 'src/braccio_moveit_config'):
    for path in (root / base).rglob('*'):
        if path.suffix == '.py':
            compile(path.read_bytes(), str(path), 'exec')
        elif path.suffix in ('.xml', '.sdf', '.urdf', '.srdf', '.xacro'):
            ET.parse(path)
        elif path.suffix == '.sh':
            subprocess.run(['bash', '-n', str(path)], check=True)
tree = ast.parse((root/'pick_place/braccio_final_demo.py').read_text())
poses = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'POSES')
assert set(poses) == {'home', 'lift_A', 'approach_A', 'lift_B', 'approach_B'}
assert all(len(p) == 5 for p in poses.values())
arm = ET.parse(root/'src/braccio_gazebo/urdf/braccio_control_anchored.sdf')
assert arm.find(".//link[@name='link5']") is not None
assert arm.findtext('.//parameters') == '@CONTROLLERS@'
for uri in arm.iter('uri'):
    assert (root/'src'/uri.text.removeprefix('model://')).is_file(), uri.text
block = ET.parse(root/'pick_place/cuboid_A_dynamic.sdf')
assert block.find("model[@name='pickup_cuboid_A']/link[@name='cuboid_link']") is not None
assert tuple(map(float, block.findtext('.//collision/geometry/box/size').split())) == (.025,.025,.08)
for name in ['braccio.png', 'cycle.png']:
    assert (root/'docs'/name).is_file()
print('PASS | syntax, XML, five arm poses, meshes, block geometry and README images')
