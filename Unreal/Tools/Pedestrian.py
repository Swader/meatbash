"""Reduce a private Tripo scan for binding to the street skeleton.

Keep UV seam vertices split for tangents after simplifying the welded
surface. Treat fingers and the face as the most expensive areas to lose.
"""
import bpy
import sys
import numpy as np
from math import pi
from mathutils import Matrix
from pathlib import Path

root = Path(__file__).resolve().parents[1]
src = root / 'SourceArt'
stage = root / 'Saved' / 'Bake'
stage.mkdir(parents=True, exist_ok=True)
name = sys.argv[sys.argv.index('--')+1]
if not name.isalnum():
    raise ValueError('Expected a scan name')
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=str(src / (name+'.glb')))
body, = [o for o in bpy.context.scene.objects if o.type == 'MESH']
bpy.context.view_layer.objects.active = body
body.select_set(True)
bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
mesh = body.data
mesh.transform(Matrix.Rotation(pi/2,4,'Z'))
mesh.update()
def array(items,key,width,dtype=np.float32):
    data = np.empty((len(items),width),dtype)
    items.foreach_get(key,data.ravel())
    return data
p = array(mesh.vertices,'co',3)
lo,hi = p.min(axis=0),p.max(axis=0)
origin = (lo+hi)*.5
origin[2] = lo[2]
p = (p-origin)/(hi[2]-lo[2])
mesh.vertices.foreach_set('co',p.ravel())
mesh.update()
print('Source',len(mesh.vertices),len(mesh.polygons),lo,hi,flush=True)
weld=body.modifiers.new('Join atlas boundaries','WELD')
weld.merge_threshold=.000002
bpy.ops.object.modifier_apply(modifier=weld.name)
mesh = body.data
p=array(mesh.vertices,'co',3)
x,y,z=p.T
detail=body.vertex_groups.new(name='Reduction')
# The modifier exempts zero-weight vertices. Distribute more of
# the limited surface budget to the eyes and hands.
detail.add(list(range(len(p))),1.,'REPLACE')
fingers=(z>.32)&(z<.56)&(np.abs(y)>.195)
detail.add(np.flatnonzero((z>.841)|fingers).tolist(),.21,'REPLACE')
detail.add(np.flatnonzero((z<.09)|(z>.765)&(z<=.841)).tolist(),.64,'REPLACE')
mesh.calc_loop_triangles()
print('Welded',len(p),'triangles',len(mesh.loop_triangles),flush=True)
mod=body.modifiers.new('Street silhouette','DECIMATE')
mod.ratio=min(1.,42000/len(mesh.loop_triangles))
mod.vertex_group=detail.name
mod.vertex_group_factor=2.8
mod.use_collapse_triangulate=True
bpy.ops.object.modifier_apply(modifier=mod.name)
mesh=body.data
mesh.calc_loop_triangles()
ids=array(mesh.loops,'vertex_index',1,np.int32).ravel()
uv=array(mesh.uv_layers.active.data,'uv',2)
uv[:,1]=1.-uv[:,1]
tri=array(mesh.loop_triangles,'loops',3,np.int32)
p=array(mesh.vertices,'co',3)
n=array(mesh.vertices,'normal',3)
assert len(mesh.materials)==1 and 35000<=len(tri)<=42500, len(tri)
assert np.isfinite(uv).all() and np.isfinite(p).all()
np.savez(stage/(name+'.npz'),p=p,n=n,uv=uv,ids=ids,tri=tri)
print('Simplified',len(p),'triangles',len(tri),'maps',[(im.name,tuple(im.size)) for im in bpy.data.images],flush=True)

