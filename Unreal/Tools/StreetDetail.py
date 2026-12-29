"""Centimetre-scale street wear, iron castings and foliage for the Nanite batches."""
from math import atan2, cos, sin, tau, pi
from pathlib import Path
import os
import random

import bmesh
import bpy
from mathutils import Vector, noise, Matrix

out = Path(__file__).resolve().parents[1] / 'Saved' / 'Bake' / 'StreetDetail'
out.mkdir(exist_ok=True, parents=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
noise.seed_set(701)
rng = random.Random(1902)
rand = rng.uniform


def export(name, bm, closed=True):
    # Keep UV seeds identical in full and single-asset exports.
    offset = rand(.1,.83), rand(.1,.83)
    target = os.environ.get('MEATBASH_STREET_ASSET')
    if target and name != target:
        bm.free()
        return
    bmesh.ops.triangulate(bm, faces=list(bm.faces))
    if closed:
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        if any(not e.is_manifold for e in bm.edges) or bm.calc_volume() < .000001:
            raise RuntimeError(f'Bad solid {name}')
    bm.normal_update()
    uv = bm.loops.layers.uv.new()
    # The second set on the breakable wall records gouges and mortar.
    # An intact wall carries no wear from its (unrelated) lightmap.
    wear = bm.loops.layers.uv.new('Damage') if name == 'StreetBlock' else None
    if wear is not None:
        uv = bm.loops.layers.uv[0]
    for f in bm.faces:
        axis = max(range(3), key=lambda k: abs(f.normal[k]))
        for loop in f.loops:
            p = loop.vert.co
            if wear is not None:
                # The standing envelope includes both 45 cm returns.
                # Project the same 1670 cm scan coordinate as WallMesh.
                # FBX changes handedness and flips V on import.
                tangent = Vector((0,0,1)).cross(f.normal) if axis != 2 else Vector((1,0,0))
                loop[uv].uv = (.5 + p.dot(tangent)*1760/1670, .5 + (p.z if axis != 2 else p.y))
                loop[wear].uv = (0.,1.)
            else:
                loop[uv].uv = (offset[0]+p[(axis+1)%3]*.49, offset[1]+p[(axis+2)%3]*.49)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    if mesh.validate(): raise RuntimeError(f'Invalid indices {name}')
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    print('Street mesh', name, len(mesh.polygons), 'triangles', tuple(obj.dimensions))
    bpy.ops.export_scene.fbx(filepath=str(out / (name+'.fbx')), use_selection=True,
                             object_types={'MESH'}, bake_anim=False, mesh_smooth_type='FACE',
                             apply_unit_scale=True, axis_forward='-Y', axis_up='Z')
    obj.select_set(False)


def box(bm, x, y, z, width, length, height):
    tr = Matrix.Translation(Vector((x,y,z))) @ Matrix.Diagonal(Vector((width,length,height,1.)))
    bmesh.ops.create_cube(bm, size=1, matrix=tr)


def bevel(bm, radius, steps):
    bmesh.ops.bevel(bm, geom=list(bm.edges), offset=radius, segments=steps,
                    profile=.51, affect='EDGES', clamp_overlap=True)


# Peel shallow pockets out of the exposed lip. Each profile is continuous
# through the top, bevel and vertical face. The long axis follows traffic.
for i in range(5):
    bm = bmesh.new()
    bands = []
    pockets = [(rand(-.76,.76), rand(.017,.114), rand(.009,.05)) for j in range(4+i*3)]
    for j in range(99):
        x = -.75 + 1.5*j/98
        bite = min(.063, sum(max(0.,1.-abs(x-mid)/r)*d for mid,r,d in pockets))
        bite *= rand(.63,1.22)
        section = [(-.117,-.061),(-.117,.05),(-.108,.06),(.075-bite,.061),
                   (.092-bite,.059-bite*.18),(.107-bite*.7,.053-bite*.34),
                   (.115-bite*.41,.039-bite*.53),(.117-bite*.18,.023-bite*.35),
                   (.117,-.061)]
        row=[]
        for k,(y,z) in enumerate(section):
            rough = .002 if k in (3,4,5,6,7) else .00065
            row.append(bm.verts.new((x,y+rand(-rough,rough),z+rand(-rough,rough))))
        if bands:
            for a in range(len(row)):
                bm.faces.new([bands[-1][a-1],bands[-1][a],row[a],row[a-1]])
        bands.append(row)
    for row in (bands[0],bands[-1]): bm.faces.new(row)
    export('Kerb'+str(i),bm)

# A cast slab retains the same top projection on both sides of a crack.
for i in range(5):
    bm = bmesh.new()
    if i<2:
        box(bm,0.,0.,0.,1.5,1.73,.124)
    else:
        fracture=[]
        shift = rand(-.36,.36)
        slope = rand(-.29,.29)
        for j in range(27):
            y=(j/26-.5)*1.73
            shift+=rand(-.047,.047)
            fracture.append((max(-.64,min(.64,shift+slope*y)),y))
        for s in (-1,1):
            ring = [(s*.75,-.865)]+[(x+s*rand(.002,.006),y) for x,y in fracture]+[(s*.75,.865)]
            a,b = [[bm.verts.new((x,y,z)) for x,y in ring] for z in (-.062,.062+rand(-.003,.003))]
            bm.faces.new(a);bm.faces.new(b)
            for k in range(len(ring)): bm.faces.new([a[k-1],a[k],b[k],b[k-1]])
    bevel(bm,.0065,2)
    for v in bm.verts:
        if v.co.z>.04: v.co.z+=.002*noise.noise(v.co*19)
    export('Paving'+str(i),bm)

# Open slots, two rows of stiffeners, a raised iron seat and two lifting eyes.
bm=bmesh.new()
for s in (-1,1):
    box(bm,0,s*.196,0,.812,.029,.045)
    box(bm,s*.392,0,0,.028,.36,.045)
    box(bm,0,s*.066,-.009,.751,.014,.026)
for j in range(16):
    x=-.3525+j*.047
    box(bm,x,0,-.002,.015,.36,.042)
bevel(bm,.0028,2)
export('CatchBasin',bm)

# Paired folded leaf blades grow along sprays at different depths.
# The opening between sprays transmits sky through the crown.
for variant in range(3):
    bm=bmesh.new()
    for i in range(49):
        a=tau*i*.381966
        z=rand(-.64,.94)
        axis=Vector((cos(a),sin(a),z)).normalized()
        anchor=axis*rand(.08,.75)
        side=Vector((-sin(a),cos(a),0))
        for j in range(4):
            shoot=(axis+side*rand(-.8,.8)+Vector((0,0,rand(-.5,.9)))).normalized()
            base=anchor+shoot*rand(.025,.19)
            for k in range(7):
                origin=base+shoot*(.045*k)
                d=(shoot*.63+side*((-1.)**k)+Vector((rand(-.4,.4),rand(-.4,.4),rand(-.63,.65)))).normalized()
                length=rand(.065,.15)
                dx=d*length
                dy=d.cross(Vector((.17,rand(-.8,.8),1.))).normalized()*length*rand(.19,.36)
                bend=dx.cross(dy).normalized()*rand(.004,.016)
                u,v,w,l,r,t=[bm.verts.new(p) for p in (origin,origin+dx*.5+bend,origin+dx-Vector((0,0,.013)),
                              origin+dx*.37+dy,origin+dx*.37-dy,origin+dx*.77+bend*.7)]
                for tri in [(u,l,v),(l,t,v),(l,w,t),(u,v,r),(r,v,t),(r,t,w)]:
                    bm.faces.new(tri)
    export('LeafSpray'+str(variant),bm,False)

# Road sweepings collect on the upstream lip. Separate meshes let one
# casting carry several colours of fallen foliage and paper.
for index in range(3):
    bm=bmesh.new()
    for i in range(7+5*index):
        angle=rand(0,tau)
        dx=Vector((cos(angle),sin(angle),0))
        dy=Vector((-sin(angle),cos(angle),0))
        length=rand(.063,.153)
        origin=Vector((rand(-.45,.45),rand(-.068,.068),rand(0,.006)))
        rows=[]
        for k,r in enumerate([.043,.193,.342,.26,.098,.027]):
            at=origin+dx*(length*(k/5-.47))+Vector((0,0,.002+.006*sin(k*.58)))
            raised=rand(.002,.013)
            row=[bm.verts.new(at+dy*(length*r*s)-Vector((0,0,raised*abs(s)))) for s in (-1,0,1)]
            if rows:
                for j in (0,1):
                    bm.faces.new([rows[j],row[j],row[j+1],rows[j+1]])
            rows=row
    export('LeafDrift'+str(index),bm,False)

bm=bmesh.new()
for i in range(34):
    p=Vector((rand(-.48,.48),rand(-.074,.074),rand(-.004,.003)))
    scale=rand(.0035,.021)
    rock=bmesh.ops.create_icosphere(bm,subdivisions=1,radius=scale)
    for v in rock['verts']:
        v.co.x*=rand(.72,1.96)
        v.co.y*=rand(.63,1.28)
        v.co.z*=.71
        v.co+=p
export('Grit',bm)

# A narrow till receipt with one curled end and a turned corner.
bm=bmesh.new()
grid=[]
for k in range(13):
    row=[]
    for j in range(5):
        h=.0013+.003*(1.+cos(k*1.35+j*.59))+max(0,k-8)**2*.0012+max(0,j-k-1)*.006
        row.append(bm.verts.new(((k-6)*.017,(j-2)*.018,h)))
    if grid:
        for i in range(4): bm.faces.new([grid[i],row[i],row[i+1],grid[i+1]])
    grid=row
export('Receipt',bm,False)

# Steel collar and radial slats around a tree well. The open centre
# clears the stem flare and exposes the compacted soil.
bm=bmesh.new()
for r in (.318,.478):
    for i in range(48):
        angle=i*tau/48
        pos=Vector((cos(angle)*r,sin(angle)*r,0))
        tr=Matrix.Translation(pos) @ Matrix.Rotation(angle,4,'Z') @ Matrix.Diagonal(Vector((.017,tau*r/48,.018,1)))
        bmesh.ops.create_cube(bm,size=1,matrix=tr)
for i in range(48):
    angle=i*tau/48
    pos=Vector((cos(angle)*.398,sin(angle)*.398,0))
    tr=Matrix.Translation(pos) @ Matrix.Rotation(angle,4,'Z') @ Matrix.Diagonal(Vector((.15,.019,.016,1)))
    bmesh.ops.create_cube(bm,size=1,matrix=tr)
bevel(bm,.0018,2)
export('TreeIron',bm)

# Sand-cast wet-barrel hydrant. Heights and radii are in centimetres
# relative to the centre of the physical barrel. The cap threads,
# chains and spindle are separate from the enamel for wear and rust.
def turning(bm, profile, segments=48, origin=(0,0,0), axis=(0,0,1), twist=0, smooth=True):
    rot=Vector((0,0,1)).rotation_difference(Vector(axis))
    rings=[]
    for z, radius in profile:
        ring=[]
        for i in range(segments):
            phi=tau*i/segments+twist
            point=Vector(origin)+rot @ Vector((radius*cos(phi),radius*sin(phi),z))
            ring.append(bm.verts.new(point*.01))
        if rings:
            prev=rings[-1]
            for i in range(segments):
                f=bm.faces.new((prev[i-1],prev[i],ring[i],ring[i-1]))
                f.smooth=smooth
        rings.append(ring)
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])


def chain_link(bm, at, direction, spin):
    rot=Vector((0,0,1)).rotation_difference(direction.normalized())
    rows=[]
    for j in range(18):
        t=tau*j/18
        plane=Vector((cos(spin),sin(spin),0))
        centre=plane*(1.04*cos(t))+Vector((0,0,2.1*sin(t)))
        out=(plane*(2.1*cos(t))+Vector((0,0,1.04*sin(t)))).normalized()
        side=Vector((-sin(spin),cos(spin),0))
        rows.append([bm.verts.new((at+rot @ (centre+.31*(out*cos(tau*i/7)+side*sin(tau*i/7))))*.01)
                     for i in range(7)])
    for j,row in enumerate(rows):
        for i in range(7):
            bm.faces.new((rows[j-1][i-1],row[i-1],row[i],rows[j-1][i])).smooth=True


red, iron = bmesh.new(), bmesh.new()
turning(red,[(-42,14),(-41,16.9),(-39,17.4),(-34,17.4),(-33,15.2),(-30,14.4),
             (-23,14.1),(-22,14.8),(-21,14.8),(-20,14.1),(8,14.1),(14,15.6),
             (23,15.9),(25,16.7),(27,19.1),(28,19.5),(30,19.5),(30.4,19)])
turning(red,[(31.1,19.2),(31.6,19.6),(33,19.6),(33.5,19),(34,16),(40,15),
             (43,13.4),(45,11.1),(46.5,7.8),(46.8,5.5)])
turning(iron,[(-46,19.2),(-45.4,20.8),(-42.4,20.8),(-42,20),(-41.8,17.)])
turning(iron,[(30,18.3),(30.5,19.3),(31.2,19.3)])
turning(iron,[(46.6,6.),(47.2,6.),(48,4.2),(49,4.2)])
turning(iron,[(48,3.8),(53,3.8),(53.6,3.1)],5,smooth=False)
for i in range(10):
    t=tau*(i+.5)/10
    for z,r in [(-42,18.6),(33.4,17.8)]:
        centre=(r*cos(t),r*sin(t),z)
        turning(iron,[(0,1.57),(.54,1.57),(.62,1.48)],14,centre)
        turning(iron,[(.57,1.42),(2.14,1.42),(2.31,1.27)],6,centre,twist=t,smooth=False)
    # Radial ribs rise from the skirt of the domed bonnet.
    tr=Matrix.Rotation(t,4,'Z') @ Matrix.Translation(Vector((.139,0,.387))) @ Matrix.Rotation(-.29,4,'Y')
    bmesh.ops.create_cube(red,size=1,matrix=tr @ Matrix.Diagonal(Vector((.033,.011,.102,1))))
for s in (-1,1):
    start=(0,0,6)
    axis=(0,s,0)
    turning(red,[(5,11.8),(14,11.6),(17,10.4),(22.5,10.4),(23,11.6),(24,11.6)],36,start,axis)
    turning(iron,[(23.9,10.9),(25.1,10.9),(25.4,12.1),(26,12.1),
                  (26.4,11.8),(30,11.1),(30.8,10),(31.8,7.1),(32.,3.2)],36,start,axis)
    turning(iron,[(31,4.6),(35.2,4.6),(35.8,3.8)],5,start,axis,smooth=False)
    for i in range(12):
        t=tau*i/12
        turning(iron,[(25.7,.76),(29.7,.84),(30.4,.51)],8,(11.3*cos(t),0,6+11.3*sin(t)),axis)
    # Equal arc lengths keep alternate links meshed through the sag.
    def catenary(t):
        return Vector((10.+6*sin(pi*t),s*(28.-22*t),2.-57.*t*(1.-t)-25.*t))
    path=[catenary(i/120.) for i in range(121)]
    length=[0.]
    for a,b in zip(path,path[1:]): length.append(length[-1]+(b-a).length)
    count=round(length[-1]/3.27)
    for i in range(count):
        d=(i+.5)*length[-1]/count
        j=next(j for j,v in enumerate(length) if v>=d)
        a,b=path[j-1],path[j]
        chain_link(iron,a.lerp(b,(d-length[j-1])/(length[j]-length[j-1])),b-a,(i%2)*pi/2+.24)
    turning(iron,[(10.,1.7),(14.5,1.7)],10,(0,6*s,-23),(1,0,0))
for i in range(12):
    t=tau*i/12
    centre=(14.*cos(t),14.*sin(t),0)
    turning(red,[(-38,1.),(-35,1.4),(-28,1.),(-26,.34)],10,centre)
def select_hull(asset, hulls, hull):
    name=f'UCX_{asset}_{len(hulls):02d}'
    mesh=bpy.data.meshes.new(name)
    hull.to_mesh(mesh)
    hull.free()
    obj=bpy.data.objects.new(name,mesh)
    bpy.context.collection.objects.link(obj)
    obj.select_set(True)
    hulls.append(obj)


# One pressure body with four separate simple convex contacts. The
# empty space under the outlets remains open for small rolling debris.
hulls=[]
for profile, origin, axis in [
    ([(-46.,20.5),(-41.,20.5),(-36.,16.),(-27.,14.)],(0,0,0),(0,0,1)),
    ([(-32.,14.6),(14.,15.6),(32.,19.),(41.,14.),(48.,6.),(53.,3.8)],(0,0,0),(0,0,1)),
    ([(10.,11.),(25.,12.),(31.,11.),(35.,4.)],(0,0,6),(0,1,0)),
    ([(10.,11.),(25.,12.),(31.,11.),(35.,4.)],(0,0,6),(0,-1,0))]:
    hull=bmesh.new()
    turning(hull,profile,14,origin,axis)
    select_hull('ValveShell',hulls,hull)
export('ValveShell',red)
for obj in hulls: obj.select_set(False)
export('ValveSteel',iron)
socket=bmesh.new()
socket_profile=[(0.,19.),(.66,19.5),(3.,19.5),(3.4,18.),(3.6,14.4),(5.,13.9),(7.,13.5),
                (9.,12.5),(11.,12.1),(29.,11.),(31.,10.4),(33.,9.1),(33.7,9.1),
                (34.,10.2),(36.5,10.2),(37.,9.6),(37.3,8.6),(44.,7.6),(44.4,7.)]
turning(socket,socket_profile)
# Keep the flange, taper and raised collar separate. Joining their outer
# radii would fill the recesses between the bolt heads and the shaft.
hulls=[]
for lo,hi in [(0,4),(4,5),(5,7),(7,8),(8,11),(11,12),(12,16),(16,18)]:
    hull=bmesh.new()
    turning(hull,socket_profile[lo:hi+1])
    hulls.append(hull)
for i in range(8):
    t=tau*i/8+pi/8
    centre=(16.6*cos(t),16.6*sin(t),0)
    turning(socket,[(3.,2.),(3.7,2.)],16,centre)
    turning(socket,[(3.7,1.68),(6.1,1.68),(6.4,1.43)],6,centre,twist=t,smooth=False)
    turning(socket,[(6.4,1.),(7.,1.),(7.23,.87)],12,centre)
    tr=Matrix.Rotation(t,4,'Z') @ Matrix.Translation(Vector((.113,0,.193))) @ Matrix.Rotation(-.071,4,'Y')
    rib=tr @ Matrix.Diagonal(Vector((.02,.015,.228,1)))
    bmesh.ops.create_cube(socket,size=1,matrix=rib)
    bolt=bmesh.new()
    turning(bolt,[(3.,2.),(3.7,2.),(6.1,1.68),(7.23,.87)],12,centre)
    fin=bmesh.new()
    bmesh.ops.create_cube(fin,size=1,matrix=rib)
    hulls.extend((bolt,fin))
# Reuse the socket UV draw for both meshes. Keep later street seeds stable.
socket_seed=rng.getstate()
export('LampSocket',socket.copy())
rng.setstate(socket_seed)
selected=[]
for hull in hulls:
    select_hull('LampFoot',selected,hull)
export('LampFoot',socket)
for obj in selected: obj.select_set(False)

# Basement access doors. Worn lozenges are raised metal so the long
# highlights break as the eye moves past, including in the street rain.
vault=bmesh.new()
box(vault,0,0,-.013,1.752,1.152,.026)
for side in (-1,1):
    box(vault,.43*side,0,.001,.849,1.118,.016)
    box(vault,.866*side,0,.005,.019,1.152,.018)
    box(vault,0,.565*side,.005,1.726,.022,.018)
    for y in (-.422,-.163,.163,.422):
        box(vault,.821*side,y,.01,.067,.058,.012)
    for y in (-.237,.237):
        box(vault,.075*side,y,.01,.067,.148,.012)
bevel(vault,.0031,2)
for side in (-1,1):
    for y in (-42.2,-16.3,16.3,42.2):
        turning(vault,[(-3.31,1.19),(-3.04,1.42),(3.04,1.42),(3.31,1.19)],14,(85.5*side,y,1.),(0,1,0))
        for d in (-1.68,1.68):
            turning(vault,[(1.5,.57),(1.77,.57),(1.86,.49)],8,(80.4*side,y+d,0.))
    for y in (-23.7,23.7):
        turning(vault,[(-5.32,.82),(5.32,.82)],10,(7.5*side,y,2.29),(0,1,0))
        for d in (-5.1,5.1):
            turning(vault,[(1.45,.82),(2.32,.82)],10,(7.5*side,y+d,0.))
    for j in range(25):
        for k in range(9):
            x=.056+k*.089+.041*(j%2)
            y=(j-12)*.0432
            if (x<.116 and .139<abs(y)<.336) or x>.786 or rng.random()<.023: continue
            t=(1 if j%2 else -1)*.551
            h=rand(.0104,.0126)
            a,b=rand(.023,.037),rand(.005,.007)
            rings=[]
            for z,scale in ((.008,1.),(h,.69)):
                ring=[vault.verts.new((side*(x+(u*cos(t)-v*sin(t))*scale),
                                       y+(u*sin(t)+v*cos(t))*scale,z))
                      for u,v in ((-a,0),(0,b),(a,0),(0,-b))]
                vault.faces.new(ring)
                if rings:
                    for m in range(4):
                        vault.faces.new((rings[-1][m-1],rings[-1][m],ring[m],ring[m-1]))
                rings.append(ring)
export('CellarHatch',vault)

# Cast water service cover, keeper bolts and raised tread.
lid=bmesh.new()
turning(lid,[(-1.6,17.4),(.19,17.4),(.46,17.),(.46,15.78),(.11,15.38),(.1,15.2)],48)
turning(lid,[(.06,14.92),(.42,14.59),(.52,14.26)],48)
turning(lid,[(.43,4.41),(.83,4.18),(.83,3.8),(.46,3.56)],36)
turning(lid,[(.46,2.),(.87,2.),(1.,1.76)],4,twist=pi*.25,smooth=False)
for i in range(16):
    t=i*tau/16
    for radius in (6.45,9.34,12.25):
        if i%4==0 and radius>9.: continue
        tr=Matrix.Rotation(t,4,'Z') @ Matrix.Translation(Vector((radius*.01,0,.0056)))
        bmesh.ops.create_cube(lid,size=1,matrix=tr @ Matrix.Diagonal(Vector((.021,.009,.005,1.))))
    if i%4==0:
        origin=(11.*cos(t),11.*sin(t),0.)
        turning(lid,[(.44,1.42),(.76,1.42)],12,origin)
        turning(lid,[(.76,1.),(1.13,1.),(1.24,.85)],6,origin,twist=t,smooth=False)
export('ServiceLid',lid)

# Load-bearing cast-iron street cover. The lugs and lifting sockets
# travel with the lid when the paving fails. Dimensions are centimetres.
sewer=bmesh.new()
turning(sewer,[(-4.4,34.4),(-4.1,35.6),(-1.06,35.6),(-.58,36.),
               (-.36,36.),(.08,35.55),(.08,33.36),(-.16,33.14),(-.16,32.45),
               (.17,32.1),(.17,30.23),(-.11,29.9)],96)
turning(sewer,[(-.16,12.),(.2,11.86),(.26,11.32),(.03,10.96)],64)
for row, count in enumerate([20,28,34,40]):
    for i in range(count):
        radius=14.32+4.41*row
        if row>1 and i%(count//2)==0: continue
        theta=tau*(i+(row%2)*.11)/count
        ax=Vector((cos(theta),sin(theta),0))
        ay=Vector((-sin(theta),cos(theta),0))
        rings=[]
        for z, k in [(-.19,1.),(.35,.91),(.5,.76)]:
            # Tapered tile lugs with the foundry draft left on the edges.
            ring=[sewer.verts.new((ax*(radius+k*u)+ay*(k*v)+Vector((0,0,z)))*.01)
                  for u,v in [(-1.74,-1.16),(-1.31,-1.61),(1.24,-1.61),(1.68,-1.19),
                              (1.68,1.19),(1.24,1.61),(-1.31,1.61),(-1.74,1.16)]]
            if rings:
                for j in range(len(ring)):
                    sewer.faces.new((rings[-1][j-1],rings[-1][j],ring[j],ring[j-1]))
            rings.append(ring)
        sewer.faces.new(list(reversed(rings[0])))
        sewer.faces.new(rings[-1])
for sign in (-1,1):
    for off in (-1,1):
        box(sewer,.253*sign,.016*off,.001,.079,.008,.006)
        box(sewer,.253*sign+.036*off,0,.001,.007,.026,.006)
# Three cast waves at the centre.
for y in (-4.2,0.,4.2):
    for i in range(14):
        a,b=i-7.,i-6.
        h=lambda x: y+1.32*sin(x*.53)
        v=Vector((b-a,h(b)-h(a),0.))
        matrix=Matrix.Translation(Vector(((a+b)*.005,(h(a)+h(b))*.005,.00255)))
        matrix = matrix @ Matrix.Rotation(atan2(v.y,v.x),4,'Z')
        bmesh.ops.create_cube(sewer,size=1,matrix=matrix @ Matrix.Diagonal(Vector((v.length*.01+.002,.011,.0046,1.))))
export('StormCover',sewer)


# Riveted walkways. Give Chaos a compound deck, rails, and open
# climbing lane rather than the bounding box of the whole assembly.
def export_iron(name, metal, volumes):
    hulls=[]
    for i, transform in enumerate(volumes):
        key=f'UCX_{name}_{i:02d}'
        hull=bmesh.new()
        bmesh.ops.create_cube(hull,size=1.,matrix=transform)
        mesh=bpy.data.meshes.new(key)
        hull.to_mesh(mesh)
        hull.free()
        body=bpy.data.objects.new(key,mesh)
        bpy.context.collection.objects.link(body)
        body.select_set(True)
        hulls.append(body)
    export(name,metal)
    for body in hulls: body.select_set(False)


def beam(a,b,width,depth):
    start,end=Vector(a),Vector(b)
    axis=end-start
    orientation=Vector((0,0,1)).rotation_difference(axis).to_matrix().to_4x4()
    return (Matrix.Translation((start+end)*.005) @ orientation @
            Matrix.Diagonal(Vector((width*.01,depth*.01,axis.length*.01,1.))))


def tube(mesh,a,b,radius,n=12):
    delta=Vector(b)-Vector(a)
    turning(mesh,[(0.,radius),(delta.length,radius)],n,a,delta.normalized())


iron=bmesh.new()
volumes=[beam((0,0,-31),(0,0,-23),126,472)]
for side in (-1,1):
    x=side*61.
    box(iron,x*.01,0,-.275,.035,4.72,.102)
    box(iron,x*.01,0,-.323,.061,4.72,.011)
    box(iron,0,side*2.345,-.272,1.26,.032,.091)
# Open steel grate on transverse bearers.
for k in range(-38,39):
    box(iron,0,k*.0608,-.25,1.20,.012,.044)
for k in range(-4,5):
    y=k*56.8
    box(iron,0,y*.01,-.295,1.21,.035,.057)
    if k%2: continue
    # Use one transform for the mounting plate and its convex. A
    # brace alone only touches its lower edge, leaving the middle open.
    plate=beam((-62.8,y,-82.),(-62.8,y,-23.8),2.1,10.9)
    bmesh.ops.create_cube(iron,size=1,matrix=plate)
    volumes.append(plate)
    brace=beam((-60,y,-77),(52,y,-32),4.4,4.1)
    bmesh.ops.create_cube(iron,size=1,matrix=brace)
    volumes.append(brace)
    for z in (-37,-73):
        turning(iron,[(0.,1.4),(1.2,1.35),(1.55,1.01)],6,(-62.,y,z),(1,0,0))
for z in (-15,27,78):
    tube(iron,(61,-234,z),(61,234,z),2.1 if z==78 else 1.18,16)
for k in range(-20,21):
    y=k*11.7
    if k%5==0:
        tube(iron,(61,y,-28),(61,y,78),1.98)
        turning(iron,[(-23,3.8),(-22,3.8),(-16,2.77),(-13,2.04)],12,(61,y,0))
        turning(iron,[(74,2.1),(75,3.6),(77,3.2),(80,2.43),(82,1.01)],12,(61,y,0))
    else:
        box(iron,.61,.01*y,.272,.017,.017,1.008)
    for z in (-29,-25):
        turning(iron,[(0.,.86),(.44,.9),(.9,.48)],8,(62.5,y,z),(1,0,0))
volumes.append(beam((61,0,-23),(61,0,80),4,472))
# Leave the centre of either end open for the side ladder.
for side in (-1,1):
    y=side*234
    for direction in (-1,1):
        for z in (27,78):
            tube(iron,(direction*34,y,z),(direction*61,y,z),1.91)
        for x in (34,48,61):
            tube(iron,(direction*x,y,-23),(direction*x,y,78),1.63)
        volumes.append(beam((direction*47,y,-23),(direction*47,y,80),30,4))
bevel(iron,.0016,2)
export_iron('EscapeLanding',iron,volumes)

ladder=bmesh.new()
volumes=[]
for x in (-30,30):
    tube(ladder,(x,0,-155.5),(x,0,155.5),2.31,16)
    volumes.append(beam((x,0,-155.5),(x,0,155.5),4.65,4.65))
    for z in (-149,149):
        box(ladder,x*.01,0,z*.01,.061,.084,.093)
        turning(ladder,[(0,1.4),(1.5,1.4)],6,(x,4.,z),(0,1,0))
for k in range(10):
    z=(k-4.5)*(940/30)
    tube(ladder,(-30,0,z),(30,0,z),1.63)
    for side in (-1,1):
        turning(ladder,[(0,2.),(.81,2.8),(2.65,2.39)],10,(side*26.7,0,z),(side,0,0))
    volumes.append(beam((0,0,z-1.6),(0,0,z+1.6),56,3.1))
export_iron('EscapeLadder',ladder,volumes)

# At street scale a spray bead projects to a few pixels. Preserve the
# 1 m source diameter and round normal field without a full sphere LOD.
bead = bmesh.new()
bmesh.ops.create_icosphere(bead, subdivisions=2, radius=.5)
for face in bead.faces:
    face.smooth = True
export('SprayDrop',bead)

# Cobra head casting with a folded rim. The separate glass switches off
# when the pole breaks. Include it in the same convex contact envelope.
housing=bmesh.new()
turning(housing,[(-28,44.5),(-25,47.5),(-22,49.5),(-17,49.5),(-16,47.8),
                 (-14,47.8),(-13,50.),(-8,50.),(5,49.),(17,47.),(24,44.),
                 (31,39.6),(40,31.5),(45,24.),(49,13.),(50,9.)])
contact=bmesh.new()
turning(contact,[(-81.25,1.3),(-78,16.5),(-67,31.2),(-48,39.),(-21,50.),
                 (5,50.),(24,45.),(40,32.),(45,24.),(49,13.),(50,9.)],20)
for shell in housing,contact:
    bmesh.ops.scale(shell,vec=(.39,.70,.16),verts=list(shell.verts))
for i in range(8):
    angle=tau*(i+.5)/8
    turning(housing,[(-5.1,.48),(-4.9,.63),(-4.46,.63)],6,
            (16*cos(angle),28.7*sin(angle),0),twist=angle,smooth=False)
key='UCX_LampHead_00'
mesh=bpy.data.meshes.new(key)
contact.to_mesh(mesh)
contact.free()
body=bpy.data.objects.new(key,mesh)
bpy.context.collection.objects.link(body)
body.select_set(True)
export('LampHead',housing)
body.select_set(False)

# Use the same one-metre instance and physical box as StreetCube.
block=bmesh.new()
bmesh.ops.create_cube(block,size=1.)
key='UBX_StreetBlock_00'
mesh=bpy.data.meshes.new(key)
block.to_mesh(mesh)
body=bpy.data.objects.new(key,mesh)
bpy.context.collection.objects.link(body)
body.select_set(True)
export('StreetBlock',block)
body.select_set(False)
