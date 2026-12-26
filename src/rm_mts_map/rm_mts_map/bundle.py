"""Portable, integrity-checked MTS artifacts; never overwrite an old build."""
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
import yaml

from .metric import MetricGrid, file_hash, load_map
from .model import MTSMap


def build(map_yaml, pcd, annotation_file, radius=.45, spacing=1.5):
    grid,sources=load_map(map_yaml)
    pcd=Path(pcd).resolve()
    if not pcd.is_file():raise ValueError('paired PCD file is required')
    pcd_hash=file_hash(pcd)
    sources.update(pcd=str(pcd),pcd_sha256=pcd_hash,
                   annotations=str(Path(annotation_file).resolve()),annotations_sha256=file_hash(annotation_file))
    semantic=yaml.safe_load(Path(annotation_file).read_text())
    return MTSMap(grid,semantic,pcd_hash,radius,spacing),sources


def write_bundle(model,sources,output):
    output=Path(output).resolve()
    if output.exists():raise ValueError('output already exists; preserve the old bundle and choose a new directory')
    output.parent.mkdir(parents=True,exist_ok=True)
    staging=Path(tempfile.mkdtemp(prefix='.mts-build-',dir=output.parent))
    try:
        np.savez_compressed(staging/'metric.npz',data=model.grid.data,
            resolution=np.array(model.grid.resolution),origin=np.array(model.grid.origin))
        for name,data in [('semantic.json',model.semantic),('graph.json',model.graph_snapshot())]:
            (staging/name).write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        manifest=dict(schema_version='1.0',map_id=model.map_id,map_version=model.version,
            closed_portals=sorted(model.closed),
            sources=sources,metric=model.grid.metadata(),robot_radius_m=model.radius,node_spacing_m=model.spacing,
            annotation_uncertainty_m=model.uncertainty,
            files={name:file_hash(staging/name) for name in ('metric.npz','semantic.json','graph.json')},
            limitations=['PCD hash binding identifies an authored pair; it is not an independent registration-accuracy measurement',
                         'Traversability is based on a 2D circular footprint and known-free cells',
                         'Topology supports annotated gates; automatic nodes do not prove a visual door classification'])
        (staging/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
        staging.rename(output)
    except Exception:
        shutil.rmtree(staging,ignore_errors=True)
        raise
    return manifest


def load_bundle(folder):
    folder=Path(folder)
    manifest=json.loads((folder/'manifest.json').read_text())
    if manifest.get('schema_version')!='1.0':raise ValueError('unsupported bundle schema')
    if set(manifest.get('files',{}))!={'metric.npz','semantic.json','graph.json'}:
        raise ValueError('incomplete bundle file manifest')
    for name,expected in manifest['files'].items():
        if file_hash(folder/name)!=expected:raise ValueError('bundle integrity error: '+name)
    with np.load(folder/'metric.npz',allow_pickle=False) as raw:
        grid=MetricGrid(raw['data'],float(raw['resolution']),raw['origin'].tolist())
    model=MTSMap(grid,json.loads((folder/'semantic.json').read_text()),
        manifest['sources']['pcd_sha256'],manifest['robot_radius_m'],manifest['node_spacing_m'])
    closed=manifest.get('closed_portals',[])
    if not isinstance(closed,list) or any(p not in model.closure_masks for p in closed):
        raise ValueError('invalid bundled portal state')
    if closed:
        model.closed=set(closed);model._update(rebuild=True)
    if model.version!=manifest['map_version'] or model.graph_snapshot()!=json.loads((folder/'graph.json').read_text()):
        raise ValueError('bundle graph/version does not reproduce from metric and semantic inputs')
    return model,manifest
