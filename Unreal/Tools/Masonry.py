"""Build reusable rough fracture surfaces at the scale of the street scans."""
from pathlib import Path
import random

import bmesh
import bpy
from mathutils import Vector, noise

out = Path(__file__).resolve().parents[1] / 'Saved' / 'Bake' / 'Masonry'
out.mkdir(exist_ok=True, parents=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
noise.seed_set(2026)


def cut(bm, anchor, normal):
    bmesh.ops.bisect_plane(
        bm, geom=list(bm.verts) + list(bm.edges) + list(bm.faces),
        plane_co=anchor, plane_no=Vector(normal).normalized(), clear_outer=True,
        dist=.00001)
    border = [e for e in bm.edges if e.is_boundary]
    if border:
        bmesh.ops.holes_fill(bm, edges=border)


for index in (0, 2, 3, 4, 5):
    rng = random.Random(391 + index)
    name = f'Rubble{index}'
    bm = bmesh.new()
    brick = index >= 4
    if brick:
        # A long fired surface ends on two intersecting shear planes.
        bmesh.ops.create_cube(bm, size=1.)
        if index == 4:
            cut(bm, (.17, 0, 0), (1., -.48, .27))
            cut(bm, (.28, 0, 0), (.91, .16, -.56))
            cut(bm, (-.44, .39, 0), (-.55, .81, .34))
        else:
            cut(bm, (-.13, 0, 0), (-.87, .31, -.72))
            cut(bm, (.36, 0, 0), (.89, -.78, .31))
            cut(bm, (0, -.26, 0), (.27, -.91, -.7))
    else:
        bmesh.ops.create_icosphere(bm, subdivisions=2, radius=.62)
        for v in bm.verts:
            v.co *= rng.uniform(.87, 1.12)
        # Distinguish the old casting skin from the crumbled underside.
        cut(bm, (0, 0, .22), (.37, rng.uniform(-.34, .34), 1.))
        cut(bm, (0, -.3, 0), (.31, -1., rng.uniform(0., .7)))
        cut(bm, (rng.uniform(.14, .49), 0, 0), (.81, rng.uniform(-1., 1.), -.53))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.normal_update()
    bmesh.ops.bevel(bm, geom=[e for e in bm.edges if e.calc_face_angle(0.) > .56],
                    offset=.035 if brick else .021, segments=2,
                    clamp_overlap=True, affect='EDGES')
    bmesh.ops.triangulate(bm, faces=list(bm.faces))
    bmesh.ops.subdivide_edges(bm, edges=list(bm.edges), cuts=7 if brick else 3,
                              use_grid_fill=True)
    bmesh.ops.triangulate(bm, faces=list(bm.faces))
    bm.normal_update()
    for v in bm.verts:
        p = v.co.copy()
        n = v.normal.copy()
        # Keep the weathered bed level. A broken end exposes deeper pockets.
        fired = brick and max(abs(p.y), abs(p.z)) > .487
        scale = .006 if fired else .046
        pocket = noise.noise(p * 7.7) + .43 * noise.noise(p * 23.4)
        v.co += n * (scale * pocket)
    # Author in metres. The runtime fits these bounds to the contact envelope.
    size = (.23, .1173, .0759) if brick else (.19, .1577, .1292)
    for axis, width in enumerate(size):
        lo = min(v.co[axis] for v in bm.verts)
        hi = max(v.co[axis] for v in bm.verts)
        for v in bm.verts:
            v.co[axis] = width * ((v.co[axis] - lo) / (hi - lo) - .5)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.normal_update()
    if any(not e.is_manifold for e in bm.edges) or bm.calc_volume() < .00004:
        raise RuntimeError(f'{name} has a missing face or collapsed hull')
    uv = bm.loops.layers.uv.new()
    phase = (rng.random(), rng.random())
    for face in bm.faces:
        axis = max(range(3), key=lambda k: abs(face.normal[k]))
        for loop in face.loops:
            pt = loop.vert.co
            loop[uv].uv = (phase[0] + pt[(axis+1) % 3], phase[1] + pt[(axis+2) % 3])
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    print(name, len(mesh.polygons), 'triangles')
    bpy.ops.export_scene.fbx(filepath=str(out / (name+'.fbx')), use_selection=True,
                             object_types={'MESH'}, bake_anim=False, mesh_smooth_type='FACE',
                             apply_unit_scale=True, axis_forward='-Y', axis_up='Z')
    obj.select_set(False)
