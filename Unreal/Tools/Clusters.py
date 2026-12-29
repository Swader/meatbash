"""Keep the original collision and UVs when moving city instances to Nanite."""
import unreal as u

assets = u.EditorAssetLibrary
def settings_for(mesh):
    return mesh.get_editor_property('nanite_settings')
for shape in ['Cube', 'Cylinder']:
    source = '/Engine/BasicShapes/' + shape
    dest = '/Game/Street/Street' + shape
    original = assets.load_asset(source)
    mesh = assets.load_asset(dest) if assets.does_asset_exist(dest) else assets.duplicate_asset(source, dest)
    if not mesh or mesh == original:
        raise RuntimeError(f'Could not create {dest}')
    settings = settings_for(mesh)
    u.log(f'{shape} source Nanite enabled {settings_for(original).get_editor_property("enabled")}')
    settings.set_editor_property('enabled', True)
    settings.set_editor_property('position_precision', 11)
    settings.set_editor_property('keep_percent_triangles', 1.)
    settings.set_editor_property('fallback_relative_error', 0.)
    settings.set_editor_property('fallback_percent_triangles', 1.)
    mesh.set_editor_property('nanite_settings', settings)
    if not settings_for(mesh).get_editor_property('enabled'):
        raise RuntimeError(f'Nanite unavailable for {dest}')
    u.log(f'{shape} geometry bounds {mesh.get_bounding_box()} source {original.get_bounding_box()}')
    if mesh.get_bounding_box() != original.get_bounding_box():
        raise RuntimeError(f'{shape} has changed dimensions')
    if not assets.save_loaded_asset(mesh, False):
        raise RuntimeError(f'Failed to save {dest}')

facade = assets.load_asset('/Game/Street/Facade')
u.MaterialEditingLibrary.set_material_usage(facade, u.MaterialUsage.MATUSAGE_NANITE)
u.MaterialEditingLibrary.recompile_material(facade)
if not assets.save_loaded_asset(facade, False):
    raise RuntimeError('Failed to save facade material')
u.log('Street clusters saved')
