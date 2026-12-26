import argparse
import json
from pathlib import Path

from .bundle import build,load_bundle,write_bundle
from .metric import file_hash,load_map


def render(model,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D
    import numpy as np
    plt.rcParams['font.family']=['Noto Sans CJK JP','DejaVu Sans']
    figure,axis=plt.subplots(figsize=(13,11))
    grid=model.grid
    display=np.where(grid.data<0,.55,np.where(grid.data>0,0.,1.))
    transform=Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])+axis.transData
    axis.imshow(display,origin='lower',cmap='gray',vmin=0,vmax=1,
        extent=(0,grid.width*grid.resolution,0,grid.height*grid.resolution),transform=transform)
    for edge in model.graph['edges']:
        xy=np.array(edge['path']);axis.plot(xy[:,0],xy[:,1],color='steelblue',lw=.6,alpha=.5)
    for node in model.graph['nodes']:
        axis.plot(*node['position'],'.',color='navy',ms=2)
    for record in model.records.values():
        if 'polygon' not in record:
            axis.plot(*record['position'][:2],'ro',ms=4)
            continue
        polygon=np.array(record['polygon']+[record['polygon'][0]])
        axis.plot(polygon[:,0],polygon[:,1],lw=1.5)
        nid={**model.graph['region_nodes'],**model.graph['portal_nodes']}.get(record['id'])
        if nid:
            x,y=model.nodes[nid]['position']
            axis.text(x,y,record.get('label',record['id']),fontsize=7.5,
                ha='center',va='center',bbox=dict(facecolor='white',alpha=.8,edgecolor='none',pad=1.5))
    axis.set_aspect('equal');axis.autoscale_view();axis.set_xlabel('map x (m)');axis.set_ylabel('map y (m)')
    corners=[]
    for x,y in ((0,0),(grid.width*grid.resolution,0),(0,grid.height*grid.resolution),(grid.width*grid.resolution,grid.height*grid.resolution)):
        corners.append((grid.origin[0]+grid.c*x-grid.s*y,grid.origin[1]+grid.s*x+grid.c*y))
    axis.set_xlim(min(p[0] for p in corners)-.2,max(p[0] for p in corners)+.2)
    axis.set_ylim(min(p[1] for p in corners)-.2,max(p[1] for p in corners)+.2)
    axis.set_title(f'MTS {model.map_id}: {len(model.nodes)} nodes, {len(model.graph["edges"])} edges')
    if Path(path).exists():raise ValueError('render output exists')
    figure.savefig(path,bbox_inches='tight');plt.close(figure)


def main(args=None):
    parser=argparse.ArgumentParser(description='Build, inspect and query a metric-topological-semantic map')
    commands=parser.add_subparsers(dest='command',required=True)
    binding=commands.add_parser('binding',help='Print hashes required by map-native annotation binding')
    binding.add_argument('--map',required=True);binding.add_argument('--pcd',required=True)
    create=commands.add_parser('build')
    create.add_argument('--map',required=True);create.add_argument('--pcd',required=True)
    create.add_argument('--annotations',required=True);create.add_argument('--output',required=True)
    create.add_argument('--robot-radius',type=float,default=.45)
    create.add_argument('--node-spacing',type=float,default=1.5)
    query=commands.add_parser('query')
    query.add_argument('--bundle',required=True);query.add_argument('--request',required=True)
    plot=commands.add_parser('render')
    plot.add_argument('--bundle',required=True);plot.add_argument('--output',required=True)
    options=parser.parse_args(args)
    try:
        if options.command=='binding':
            grid,_=load_map(options.map)
            print(json.dumps(dict(method='map_native_annotations',metric_revision=grid.revision,
                pcd_sha256=file_hash(options.pcd),position_uncertainty_m=.05),indent=2))
        elif options.command=='build':
            model,sources=build(options.map,options.pcd,options.annotations,options.robot_radius,options.node_spacing)
            write_bundle(model,sources,options.output)
            print(json.dumps(dict(output=str(Path(options.output).resolve()),map_version=model.version,
                nodes=len(model.nodes),edges=len(model.graph['edges']),components=model.graph['components'],
                region_nodes=model.graph['region_nodes']),ensure_ascii=False,indent=2))
        elif options.command=='query':
            model,_=load_bundle(options.bundle)
            print(json.dumps(model.query(json.loads(options.request)),ensure_ascii=False,allow_nan=False,indent=2))
        else:
            model,_=load_bundle(options.bundle);render(model,options.output)
    except (ValueError,KeyError,OSError,TypeError) as exc:
        parser.exit(2,'MTS error: '+str(exc)+'\n')


if __name__=='__main__':main()
