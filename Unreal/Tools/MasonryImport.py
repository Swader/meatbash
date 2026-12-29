"""Import and verify the opaque fracture meshes without touching the old street kit."""
from pathlib import Path
import unreal as u

assets = u.EditorAssetLibrary
source = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_saved_dir())) / 'Bake' / 'Masonry'
root = '/Game/Street/'
items = []
names = [f'Rubble{i}' for i in (0, 2, 3, 4, 5)]
for name in names:
    if assets.does_asset_exist(root + name):
        continue
    task = u.AssetImportTask()
    for key, value in dict(automated=True, filename=str(source / (name+'.fbx')),
                           destination_path=root, save=True).items():
        task.set_editor_property(key, value)
    items.append(task)
if items:
    u.AssetToolsHelpers.get_asset_tools().import_asset_tasks(items)
for name in names:
    obj = assets.load_asset(root + name)
    if not isinstance(obj, u.StaticMesh):
        raise RuntimeError(f"No static mesh imported for {name}")
    settings = obj.get_editor_property('nanite_settings')
    settings.set_editor_property('enabled', True)
    settings.set_editor_property('position_precision', 8)
    settings.set_editor_property('keep_percent_triangles', 1.)
    obj.set_editor_property('nanite_settings', settings)
    if not assets.save_loaded_asset(obj, False):
        raise RuntimeError(f"Unable to save {name}")
    if not obj.get_editor_property('nanite_settings').get_editor_property('enabled'):
        raise RuntimeError(f"No Nanite data requested for {name}")
    u.log(f"Nanite masonry {name} saved {obj.get_bounding_box()}")
