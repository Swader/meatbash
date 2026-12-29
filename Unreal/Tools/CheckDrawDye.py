"""Read the saved Flesh graph in the editor without modifying it."""
import unreal as u

mat = u.EditorAssetLibrary.load_asset('/Game/Street/Flesh')
edit = u.MaterialEditingLibrary


def walk(root):
    stack, seen = [root], set()
    while stack:
        node = stack.pop()
        if node and node not in seen:
            seen.add(node)
            yield node
            stack.extend(edit.get_inputs_for_material_expression(mat, node))


def has(root, kind, name):
    return any(isinstance(expr, kind) and str(expr.get_editor_property('parameter_name')) == name
               for expr in walk(root))


normal = edit.get_material_property_input_node(mat, u.MaterialProperty.MP_NORMAL)
if not has(normal, u.MaterialExpressionScalarParameter, 'FoldGain'):
    raise RuntimeError('Folds do not affect the surface normal')
if not any(isinstance(expr, u.MaterialExpressionTextureCoordinate) and
           expr.get_editor_property('coordinate_index') == 3 for expr in walk(normal)):
    raise RuntimeError('The normal no longer receives the local skin area')
u.log('Loaded folds modulate the anatomical normal from UV3')

for output in ('BASE_COLOR', 'SUBSURFACE_COLOR'):
    source = edit.get_material_property_input_node(mat, getattr(u.MaterialProperty, 'MP_' + output))
    # Find the blend driven directly by local thickness loss, independent
    # of downstream cuts, bruising, water film and scattering.
    branches = []
    for node in walk(source):
        if isinstance(node, u.MaterialExpressionLinearInterpolate):
            a, b, weight = edit.get_inputs_for_material_expression(mat, node)
            if has(weight, u.MaterialExpressionScalarParameter, 'DrawTint'):
                branches.append((a, b))
    if len(branches) != 1:
        raise RuntimeError(f'{output} has {len(branches)} thickness blends')
    surface, fibres = branches[0]
    for layer in (surface, fibres):
        if not has(layer, u.MaterialExpressionVectorParameter, 'Tint'):
            raise RuntimeError(f'{output} loses creature pigment in the thickness blend')
    if not any(isinstance(e, u.MaterialExpressionTextureSample) and
               e.get_editor_property('texture') == u.EditorAssetLibrary.load_asset('/Game/Street/muscle')
               for e in walk(fibres)):
        raise RuntimeError(f'{output} lost the fine muscle layer')
    u.log(f'{output} keeps the creature pigment on the surface and underlying fibres')
