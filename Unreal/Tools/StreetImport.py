"""Import and verify the street furniture and canopy meshes."""
from pathlib import Path
import os
import unreal as u

assets = u.EditorAssetLibrary
source = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_saved_dir())) / 'Bake' / 'StreetDetail'
root = '/Game/Street/'
items = []
names = [f'{prefix}{i}' for prefix in ('Paving','Kerb') for i in range(5)]
names+=['CatchBasin','TreeIron','Receipt','Grit']+[f'{prefix}{i}' for prefix in ('LeafSpray','LeafDrift') for i in range(3)]
names+=['ValveShell','ValveSteel','LampSocket','LampFoot','CellarHatch','ServiceLid','StormCover','EscapeLanding','EscapeLadder','SprayDrop','LampHead','StreetBlock']
target = os.environ.get('MEATBASH_STREET_ASSET')
if target:
    if target not in names:
        raise RuntimeError(f'Unknown street mesh {target}')
    names = [target]
new_foot = False
for name in names:
    if assets.does_asset_exist(root + name):
        continue
    if name == 'LampFoot':
        new_foot = True
        if not (source / 'LampFoot.fbx').is_file():
            raise FileNotFoundError(source / 'LampFoot.fbx')
    task = u.AssetImportTask()
    for key, value in dict(automated=True, filename=str(source / (name+'.fbx')),
                           destination_path=root, save=(name != 'LampFoot')).items():
        task.set_editor_property(key, value)
    items.append(task)
if items:
    u.AssetToolsHelpers.get_asset_tools().import_asset_tasks(items)
for name in names:
    obj = assets.load_asset(root + name)
    if not isinstance(obj, u.StaticMesh):
        raise RuntimeError(f"No static mesh imported for {name}")
    if name == 'EscapeLanding':
        collision = obj.get_editor_property('body_setup').get_editor_property('agg_geom')
        count = len(collision.get_editor_property('convex_elems'))
        if count != 16:
            raise RuntimeError(f'Expected the deck, five plates, five braces and five rails, got {count} convex hulls')
    if name == 'StreetBlock':
        collision = obj.get_editor_property('body_setup').get_editor_property('agg_geom')
        boxes = collision.get_editor_property('box_elems')
        if len(boxes)!=1 or len(collision.get_editor_property('convex_elems')):
            raise RuntimeError('Expected a single box for the closed building')
        size = obj.get_bounding_box().max - obj.get_bounding_box().min
        for axis in ('x','y','z'):
            if abs(boxes[0].get_editor_property(axis)-100.)>.05 or abs(getattr(size,axis)-100.)>.05:
                raise RuntimeError(f'Unexpected closed block dimensions {size} {boxes[0]}')
        u.log(f'Verified street block collision {boxes[0]}')
    if name == 'LampFoot':
        collision = obj.get_editor_property('body_setup').get_editor_property('agg_geom')
        count = len(collision.get_editor_property('convex_elems'))
        if count != 24 or any(collision.get_editor_property(k) for k in ('box_elems','sphere_elems','sphyl_elems')):
            raise RuntimeError(f'Expected 8 casting sections, 8 bolts and 8 ribs for LampFoot, got {count} convex hulls')
        bounds = obj.get_bounding_box()
        if max(abs(a-b) for a,b in zip((bounds.min.x,bounds.min.y,bounds.min.z,bounds.max.x,bounds.max.y,bounds.max.z),
                                       (-19.5,-19.5,0.,19.5,19.5,44.4))) > .1:
            raise RuntimeError(f'Unexpected LampFoot scale or pivot {bounds}')
        if not new_foot:
            u.log('LampFoot already exists. Verified geometry and left the asset unchanged.')
            continue
    if name == 'LampHead':
        collision = obj.get_editor_property('body_setup').get_editor_property('agg_geom')
        if len(collision.get_editor_property('convex_elems')) != 1:
            raise RuntimeError('Expected a single collision hull for the lamp and its lens')
        # Nanite can extend the culling bounds beyond the casting.
        # Measure the actual imported and rendered vertices instead.
        for lod in (u.GeometryScriptLODType.SOURCE_MODEL, u.GeometryScriptLODType.RENDER_DATA):
            mesh = u.DynamicMesh()
            u.GeometryScript_AssetUtils.copy_mesh_from_static_mesh(
                obj, mesh, u.GeometryScriptCopyMeshFromAssetOptions(),
                u.GeometryScriptMeshReadLOD(lod_type=lod, lod_index=0))
            bounds = u.GeometryScript_MeshQueries.get_mesh_bounding_box(mesh)
            span = bounds.max - bounds.min
            if abs(span.x - 39.) > .2 or abs(span.y - 70.) > .2:
                raise RuntimeError(f'Unexpected lamp head dimensions {lod} {span}')
            u.log(f'Verified lamp head {lod} {span}')
    if name == 'SprayDrop':
        # Translucent droplets use ordinary instancing.
        bounds = obj.get_bounding_box()
        extent = (bounds.max - bounds.min) * .5
        if min(extent.x, extent.y, extent.z) < 46 or max(extent.x, extent.y, extent.z) > 51:
            raise RuntimeError(f'Unexpected spray drop dimensions {extent}')
        u.log(f"Spray drop half extents {extent}")
        continue
    settings = obj.get_editor_property('nanite_settings')
    settings.set_editor_property('enabled', True)
    settings.set_editor_property('position_precision', 8)
    settings.set_editor_property('keep_percent_triangles', 1.)
    obj.set_editor_property('nanite_settings', settings)
    if not assets.save_loaded_asset(obj, False):
        raise RuntimeError(f"Unable to save {name}")
    if not obj.get_editor_property('nanite_settings').get_editor_property('enabled'):
        raise RuntimeError(f"No Nanite data requested for {name}")
    u.log(f"Nanite street {name} saved {obj.get_bounding_box()}")


