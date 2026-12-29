"""Sculpt the hanging Strider mantle, its six sockets and exposed ribs in Blender."""
from math import pi, cos, sin, sqrt
from random import Random
import bpy
import numpy as np
from mathutils import Vector
from mathutils.noise import noise

def sculpt(folder):
    rng = Random(3851)
    vertices, faces, coords = [], [], []

    def grain(point):
        return noise(point*5.2)*.028 + noise(point*13.7)*.011 + noise(point*47.2)*.003

    # Four UV islands. Endpoints share geometry across the texture seam.
    def patch(rows, sides, region, shape):
        start = len(vertices)
        def uv(x,y):
            return ((.012+.976*x+region%2)*.5, (.012+.976*y+region//2)*.5)
        for j in range(rows+1):
            t = j/rows
            for i in range(sides):
                vertices.append(shape(t,2*pi*i/sides))
                if j:
                    a = start+(j-1)*sides+i
                    b = start+(j-1)*sides+(i+1)%sides
                    faces.append((a,b,b+sides,a+sides))
                    coords.extend([uv(i/sides,(j-1)/rows),uv((i+1)/sides,(j-1)/rows),
                                   uv((i+1)/sides,t),uv(i/sides,t)])

    def cord(path,rad,region=1,rows=18,sides=10,aspect=1.):
        # Parallel transport prevents a tube twisting at the crown.
        axis = Vector((0,0,1))
        frames = []
        for j in range(rows+1):
            t = j/rows
            tangent = (path(t+.002)-path(t-.002)).normalized()
            if abs(axis.dot(tangent))>.97:
                axis = Vector((1,0,0))
            axis = (axis - tangent*axis.dot(tangent)).normalized()
            frames.append((path(t),axis,tangent.cross(axis)))
        def form(t,a):
            center,side,up = frames[round(t*rows)]
            size=rad(t)*(1+.058*sin(a*3+13*t)+.042*sin(7*a-19*t))
            return center + (side*cos(a)+up*(aspect*sin(a)))*size
        patch(rows,sides,region,form)

    def pearl(p,size,region):
        def form(t,a):
            f=(t-.5)*(pi-.004)
            v=Vector((cos(a)*cos(f),sin(a)*cos(f),sin(f)))
            return p+v*Vector(size)*(1.+grain(p+v*.13)*1.4)
        patch(7,11,region,form)

    def body(t,a):
        f=(t-.5)*(pi-.004)
        r=cos(f)*(.84+.15*sin(f+.64))
        line=.079*sin(7*a+.92*sin(3*f))+.026*cos(21*a-2.*f)
        v=Vector((r*cos(a)*1.07,r*sin(a)*.89,sin(f)*1.07))
        n=v.normalized()
        v+=n*(grain(v)+line*cos(f))
        v.x+=.115*sin(f*1.41)-.19*max(0.,cos(a))**22*cos(f)
        v.y+=.051*cos(f*3.1)
        return v
    patch(68,94,0,body)
    # Ridged shoulder girdle. The six lobes leave the same angles as
    # the runtime support joints, with a folded collar over each root.
    for i in range(6):
        a=pi/6+i*pi/3
        axis=Vector((cos(a),sin(a),0))
        side=Vector((-sin(a),cos(a),0))
        rise=rng.uniform(-.1,.08)
        def root(t):
            return axis*(.35+.63*t)+side*(.064*sin(4*t))+Vector((0,0,.39+rise-.59*t))
        cord(root,lambda t:.238*(.78+.22*sin(pi*t))*(1+.11*sin(23*t)),2,21,16)
        pearl(root(.93),(.18,.18,.19),1)
        for j in range(4):
            t=.59+j*.087
            def ring(u):
                return root(t)+side*(.195*cos(2*pi*u))+(axis+Vector((0,0,1)))*(.154*sin(2*pi*u))
            cord(ring,lambda u:.024+.007*sin(u*13+i),3 if j==1 else 1,21,7)
    for sign in (-1,1):
        for j,x0 in enumerate((-.79,-.56,-.44,-.16,.06,.37,.57)):
            x=x0+rng.uniform(-.041,.039)
            lean=rng.uniform(-.039,.094)
            sweep=rng.uniform(1.48,2.13) if j+sign!=2 else 1.17
            r=rng.uniform(.032,.077)
            skew=rng.uniform(-.066,.136)
            def rib(t):
                theta=t*sweep
                a=sqrt(1.-x*x*.84)
                p=Vector((x+skew*sin(2.4*theta)+.12*cos(theta),
                    sign*(.065+.88*a*sin(theta)),1.08*a*cos(theta)-.052*sin(3*theta)+lean))
                return p+p.normalized()*grain(p)*.65
            cord(rib,lambda t:(.023+r*max(0.,sin(pi*t))**.45)*(1+.12*cos(16*t+j)),
                 3 if (j+sign)%4<2 else 1,29,12,.71)
            cord(lambda t:rib(t)+Vector((.069,sign*.028,0)),lambda t:.017+.009*sin(25*t),1,22,7)
            # Torn perichondrium in the gaps. A few tendons loop over the rib.
            for k in range(2):
                start=rng.uniform(.04,.67)
                drift=rng.uniform(.084,.19)
                def cover(t):
                    p=rib(start+t*.23)
                    return p+Vector((drift*(t-.5),sign*.043*sin(pi*t),.067*sin(2.61*t)))
                cord(cover,lambda t:r*(.29+.17*sin(8*t+k)),0 if j%3 else 2,12,6)
            if j in (0,3,4):
                pearl(rib(1.),(.058,r,.082),2)
                for k in range(2):
                    curl=rng.uniform(.11,.29)
                    tip=rib(.92)
                    cord(lambda t:tip+Vector((.057*sin(10*t),sign*.039*sin(4*t),-curl*t)),
                         lambda t:.026*(1.-t*.79),1,12,6)
        # Exposed, vertically split feeding valve.
        for j in range(3):
            def lip(t):
                return Vector((.64+.39*sin(pi*t)+.064*j,
                    sign*(.038+(.08+.058*j)*sin(pi*t)),t*1.23-.68+.078*sin(t*7)))
            cord(lip,lambda t:.028+(.067-j*.014)*sin(t*pi),2 if j==1 else 1,21,12)
        for j in range(16):
            p=Vector((rng.uniform(.72,.93),sign*rng.uniform(.14,.43),rng.uniform(.27,.54)))
            d=rng.uniform(.027,.093)
            pearl(p,(d*.79,d,d*1.12),3 if j%5==1 else 2)
    # Crossed bundles above the dorsal seam, visible from the chase view.
    for j in range(16):
        a=pi+rng.uniform(-.82,.82)
        b=rng.uniform(.07,.42)
        def vessel(t):
            v=body(.187+t*.66,a+b*sin(t*5.4+j)+.046*sin(28*t+j))
            return v+v.normalized()*.016
        cord(vessel,lambda t:.012+.025*max(0.,sin(pi*t))**.54,1 if j%4 else 3,29,6)

    mesh=bpy.data.meshes.new("Strider tissues")
    mesh.from_pydata(vertices,[],faces)
    mesh.update()
    layer=mesh.uv_layers.new(name="Skin")
    for p in mesh.polygons: p.use_smooth=True
    for point,pair in zip(layer.data,coords): point.uv=pair
    body_object=bpy.data.objects.new("Strider",mesh)
    bpy.context.collection.objects.link(body_object)
    material=bpy.data.materials.new(name="Wet connective tissue")
    material.use_nodes=True
    mesh.materials.append(material)
    graph=material.node_tree
    bsdf=next(n for n in graph.nodes if n.type=='BSDF_PRINCIPLED')
    bsdf.inputs['Roughness'].default_value=.31
    for channel in ('','_n','_rm'):
        atlas=np.empty((2048,2048,4),dtype=np.float32)
        for k,key in enumerate(('muscle','cords','cut','muscle')):
            normal=channel=='_n'
            src=bpy.data.images.load(str(folder/(key+('_n' if normal else '')+'.png')))
            if normal: src.colorspace_settings.name='Non-Color'
            if tuple(src.size)!=(1024,1024): src.scale(1024,1024)
            buf=np.empty(1024*1024*4,dtype=np.float32)
            src.pixels.foreach_get(buf)
            pixels=buf.reshape((1024,1024,4))
            luma=pixels[:,:,0]*.37+pixels[:,:,1]*.45+pixels[:,:,2]*.18
            if channel=='_rm':
                pixels[:,:,0]=1.
                pixels[:,:,1]=(.22,.15,.25,.38)[k]+.29*luma
                pixels[:,:,2]=0.
            elif not normal:
                if k==3:
                    pixels[:,:,:3]=np.sqrt(luma[:,:,None])*[.91,.73,.47]
                else:
                    pixels[:,:,:3]*=((.68,.46,.59),(.43,.29,.45),(.95,.77,.71))[k]
            pixels[:,:,3]=1
            x,y=k%2*1024,k//2*1024
            atlas[y:y+1024,x:x+1024]=pixels
            bpy.data.images.remove(src)
        image=bpy.data.images.new('strider'+channel,2048,2048,alpha=False,float_buffer=True)
        if channel: image.colorspace_settings.name='Non-Color'
        image.pixels.foreach_set(atlas.ravel())
        image.file_format='PNG'
        image.save(filepath=str(folder/('strider'+channel+'.png')))
        image.filepath_raw=str(folder/('strider'+channel+'.png'))
        if channel=='_rm': continue
        tex=graph.nodes.new("ShaderNodeTexImage")
        tex.image=image
        if channel=='_n':
            norm=graph.nodes.new("ShaderNodeNormalMap")
            graph.links.new(tex.outputs['Color'],norm.inputs['Color'])
            graph.links.new(norm.outputs['Normal'],bsdf.inputs['Normal'])
        else:
            graph.links.new(tex.outputs['Color'],bsdf.inputs['Base Color'])
    return body_object
