"""Prepare Poly Haven scans for Unreal. Run with Blender in background mode."""
from pathlib import Path
import bpy
import shutil
from mathutils import Vector

project=Path(__file__).resolve().parents[1]
src=project/'SourceArt'/'Haven'
out=project/'Saved'/'Bake'/'Haven'
out.mkdir(parents=True,exist_ok=True)

def texture_set(source,name,rust=False):
    for channel,ending in [('diff',''),('nor_gl','_n'),('arm','_arm')]:
        prefix=source+('_rust' if rust else '')
        files=list((src/source/'textures').glob(f'{prefix}_{channel}_*.jpg'))
        if len(files)!=1: raise RuntimeError(f'Missing {source} {channel}')
        shutil.copyfile(files[0],out/f'ph_{name}{ending}.jpg')
    for mask in (src/source/'textures').glob('opacity.*'):
        shutil.copyfile(mask,out/f'ph_{name}_alpha{mask.suffix}')

def export(name,objects,limit=0):
    if not objects: raise RuntimeError(name)
    bpy.ops.object.select_all(action='DESELECT')
    for obj in objects: obj.select_set(True)
    bpy.context.view_layer.objects.active=objects[0]
    if len(objects)>1: bpy.ops.object.join()
    obj=objects[0]
    obj.parent=None
    obj.data.materials.clear()
    bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
    lo=Vector([min(v.co[j] for v in obj.data.vertices) for j in range(3)])
    hi=Vector([max(v.co[j] for v in obj.data.vertices) for j in range(3)])
    # Centre the pivot in the drawn bounds. Runtime placement uses the
    # actual imported height to set the base on the contact surface.
    mid=(hi+lo)*.5
    for v in obj.data.vertices: v.co-=mid
    if limit and len(obj.data.polygons)>limit:
        mod=obj.modifiers.new('ScreenBudget','DECIMATE')
        mod.ratio=limit/len(obj.data.polygons)
        bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.name=obj.data.name='MB_'+name
    print(name,len(obj.data.polygons),tuple(round(x,3) for x in obj.dimensions))
    bpy.ops.export_scene.fbx(filepath=str(out/f'MB_{name}.fbx'),use_selection=True,
        object_types={'MESH'},bake_anim=False,mesh_smooth_type='FACE',
        apply_unit_scale=True,axis_forward='-Y',axis_up='Z')

for source,key in [('coast_sand_03','shore'),('rubble','aggregate'),('brick_gravel','brickgrit'),
                   ('chipped_concrete','edge'),('cracked_concrete','slab'),('worn_asphalt','street')]:
    texture_set(source,key)
for source,key,limit in [
    ('boulder_01','Boulder',5110),
    ('coastal_cliff_02','Headland',52000),
    ('coast_rocks_03','Reef',47000),
    ('cement_bag','Sack',0),
    ('namaqualand_stones_01','Pebble',780),
    ('grass_medium_01','Beachgrass',0),
    ('grass_bermuda_01','Tuft',0),
    ('crystalline_iceplant','Iceplant',0),
    ('metal_trash_can','Bin',0)
]:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    texture_set(source,key.lower())
    bpy.ops.import_scene.gltf(filepath=str(src/source/f'{source}.gltf'))
    meshes=[o for o in bpy.context.scene.objects if o.type=='MESH']
    if key=='Bin':
        texture_set(source,'rustbin',True)
        clean=[o for o in meshes if '_rust' not in o.name]
        oxidized=[o for o in meshes if '_rust' in o.name]
        export('Bin',clean)
        export('Rustbin',oxidized)
    elif key in ('Pebble','Beachgrass','Tuft','Iceplant'):
        candidates=sorted(meshes,key=lambda obj:len(obj.data.polygons),reverse=True)
        for i in range(4):
            export(key+str(i),[candidates[i*len(candidates)//4]],limit)
    else:
        export(key,meshes,limit)
