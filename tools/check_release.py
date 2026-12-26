"""Read-only post-build check. No robot, cloud request or running ROS graph required."""
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from rm_mts_map.bundle import load_bundle
from rm_mts_map.metric import file_hash
from rm_visual_perception.factory_detector import FactoryDetector
import numpy as np

root=Path(__file__).resolve().parents[1]
base=root/'src/rm_bnrobot_nav/maps/map_fire'
bundle=base/'mts/bundle_factory_v3'
model,meta=load_bundle(bundle)
assert len(model.nodes)==505 and len(model.active_edges)==919
assert len(model.semantic['regions'])==18
for name in ('image','map_yaml','pcd','annotations'):
    path=root/meta['sources'][name]
    assert path.resolve().is_relative_to(root) and file_hash(path)==meta['sources'][name+'_sha256'],name
route=model.query(dict(operation='route',start=[-.8,-17.4],goal=[0.,1.]))
assert route['reachable'] and route['length_m']>0
assert model.query(dict(operation='validate_path',path=route['path']))['valid']
scene=base/'navigation_scene/navigation_lab_dynamic'
checks=json.loads((scene.parent/'source_checks.json').read_text())
for name,checksum in checks['sha256'].items():
    assert file_hash(scene/name)==checksum,name
for uri in ET.parse(scene/'navigation_classic.world').findall('.//uri'):
    src=uri.text or ''
    if src.startswith('model://navigation_lab_dynamic/'):
        assert (scene.parent/src.removeprefix('model://')).is_file(),src
weights=root/'src/rm_visual_perception/models/factory_six_class_v1.pt'
assert file_hash(weights)==json.loads(weights.with_suffix('.json').read_text())['model_sha256']
assert FactoryDetector().detect(np.zeros((128,128,3),dtype=np.uint8))==[]
for pkg,exe in [('fastlio2','lio_node'),('localizer','localizer_node'),('pgo','online_pgo_node'),
                ('rm_task_agent','factory_patrol_agent'),('rm_mts_map','mts_navigation_gateway'),
                ('rm_visual_perception','rgbd_observer'),('rm_bnrobot_function','nav_client_ui.py')]:
    folder=Path(get_package_prefix(pkg))
    assert folder.resolve().is_relative_to(root/'install'),folder
    binary=folder/'lib'/pkg/exe
    assert binary.is_file(),binary
    with binary.open('rb') as stream:
        elf=stream.read(4)==b'\x7fELF'
    if elf:
        deps=subprocess.check_output(['ldd',binary],text=True)
        assert 'not found' not in deps,deps
        if pkg=='pgo':
            assert str(root/'build/vendor/lib/libgtsam') in deps,deps
print('PASS: installed nodes, factory map, scene, model, 505 nodes / 919 edges, route length %.2f m'%route['length_m'])
