"""Blood on the street as a projected liquid: pools, droplets and drag smears.

The decal colour of each component carries its state:
R seed, G dryness (0 fresh, 1 dried), B the kind index (0 pool,
1 droplet, 2 smear) plus .9 times the residue left by washing water.
Drawn in decal space, so the same pool wraps across asphalt, gutter and kerb without any geometry of its own.
"""
import unreal as u

assets = u.EditorAssetLibrary
edit = u.MaterialEditingLibrary
root = '/Game/Street/'
name = 'BloodPool'
mat = (assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
       u.AssetToolsHelpers.get_asset_tools().create_asset(name, root, u.Material, u.MaterialFactoryNew()))
edit.delete_all_material_expressions(mat)
# Each property change can compile. An opaque decal is invalid even briefly.
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('material_domain', u.MaterialDomain.MD_DEFERRED_DECAL)


def node(kind, x, y, **props):
    expr = edit.create_material_expression(mat, getattr(u, 'MaterialExpression'+kind), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def output(src, prop, pin=''):
    if not edit.connect_material_property(src, pin, getattr(u.MaterialProperty, 'MP_'+prop)):
        raise RuntimeError(f'Cannot set {prop}')


def shader(inputs, code, x, y, label, kind=u.CustomMaterialOutputType.CMOT_FLOAT4):
    pins = []
    for src, key in inputs:
        pin = u.CustomInput()
        pin.set_editor_property('input_name', key)
        pins.append(pin)
    result = node('Custom', x, y, inputs=pins, code=code, description=label, output_type=kind)
    for src, key in inputs:
        if not edit.connect_material_expressions(src, '', result, key):
            raise RuntimeError(key)
    return result


uv = node('TextureCoordinate', -1900, -200)
tag = node('DecalColor', -1900, 100)

# Height of the liquid in decal space and its slope. A pool is a
# noisy-edged lobe that spreads for its first seconds, a droplet a small
# round bead, a smear a streaked band pulled along local X.
shape = shader([(uv, 'UV'), (tag, 'Tag')], """
    float2 p=UV*2.-1.;
    float seed=frac(Tag.x)*61.7;
    float dry=saturate(Tag.y);
    float kind=floor(Tag.z+.001)*.5;
    float spread=lerp(.6,1.,smoothstep(0.,.08,dry));
    float3 T=0.;
    float hc=0.;
    for(int k=0;k<3;k++){
        float2 q=p+(k==1?float2(.01,0.):k==2?float2(0.,.01):float2(0.,0.));
        float n=0.,amp=.5;
        float2 z=q*(kind>.25&&kind<.75?1.6:2.1)+seed;
        for(int o=0;o<5;o++){
            float2 i=floor(z),f=frac(z),w=f*f*(3.-2.*f);
            float a=frac(sin(dot(i,float2(127.1,311.7)))*43758.5453);
            float b=frac(sin(dot(i+float2(1.,0.),float2(127.1,311.7)))*43758.5453);
            float c=frac(sin(dot(i+float2(0.,1.),float2(127.1,311.7)))*43758.5453);
            float d=frac(sin(dot(i+float2(1.,1.),float2(127.1,311.7)))*43758.5453);
            n+=amp*lerp(lerp(a,b,w.x),lerp(c,d,w.x),w.y);
            z=z*2.07+float2(17.3,9.1);
            amp*=.5;
        }
        n-=.47;
        float h;
        if(kind<.25){
            // Lobed pool. Low frequencies bend the outline, the higher
            // octaves break it into the ragged creep of liquid on asphalt.
            float r=length(q);
            float edge=.8*spread*(1.+.5*n);
            h=1.-r/max(edge,.05);
            // A few satellite beads thrown just past the rim.
            float2 s=q*5.3+seed;
            float2 cell=floor(s);
            float2 jit=frac(sin(float2(dot(cell,float2(12.9,78.2)),dot(cell,float2(39.3,11.1))))*43758.5);
            float bead=.17*jit.x-length(frac(s)-.25-.5*jit);
            if(jit.y>.62&&r>.8*spread&&r<.98) h=max(h,bead*6.);
        } else if(kind<.75){
            float r=length(q);
            h=1.-r/(.78*(1.+.28*n));
        } else {
            float width=.8*(1.+.45*n)*(1.-.35*abs(q.x));
            float band=1.-abs(q.y)/max(width,.05);
            float ends=1.-smoothstep(.45,1.,abs(q.x)+.3*n);
            float lines=frac(sin(floor(q.y*19.+seed)*91.7)*4375.85);
            h=min(band,ends)*lerp(.35,1.,lines)+.08*n;
        }
        float lift=saturate(h*9.);
        float rise=lift*lift*(3.-2.*lift);
        if(k==0) {T.x=rise;hc=h;}
        else if(k==1) T.y=rise;
        else T.z=rise;
    }
    float aa=max(fwidth(hc),.004);
    float cover=smoothstep(-aa,aa,hc);
    return float4(cover,T.x,(T.y-T.x)*100.,(T.z-T.x)*100.);
""", -1500, -100, 'Liquid height in decal space')

# Shrinkage cracks in the dried crust: a cell network in decal space with
# its own slope, so the crust catches light along the cracks.
crack = shader([(uv, 'UV'), (tag, 'Tag')], """
    float seed=frac(Tag.x)*37.3;
    float3 E=0.;
    for(int k=0;k<3;k++){
        float2 s=(UV+(k==1?float2(.002,0.):k==2?float2(0.,.002):float2(0.,0.)))*26.+seed;
        float2 c=floor(s),f=frac(s);
        float f1=8.,f2=8.;
        for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++){
            float2 g=float2(x,y);
            float2 o=frac(sin(float2(dot(c+g,float2(127.1,311.7)),dot(c+g,float2(269.5,183.3))))*43758.5453);
            float d=length(g+.15+.7*o-f);
            if(d<f1){f2=f1;f1=d;} else if(d<f2) f2=d;
        }
        // Thin, broken seams: only some cell walls open, and unevenly.
        float open=frac(sin(dot(c,float2(41.3,289.1)))*15731.7);
        float seam=(1.-smoothstep(0.,.035,f2-f1))*smoothstep(.35,.75,open);
        if(k==0) E.x=seam; else if(k==1) E.y=seam; else E.z=seam;
    }
    return float4(E.x,(E.y-E.x)*500.,(E.z-E.x)*500.,0.);
""", -1500, 400, 'Crust cracks')

color = shader([(shape, 'Shape'), (tag, 'Tag'), (crack, 'Crack')], """
    float dry=saturate(Tag.y);
    float thick=Shape.y;
    float edge=1.-thick;
    // Fresh blood is a deep saturated red, darkest in the meniscus at
    // the edge where the film curls down onto the ground.
    float3 fresh=float3(.0085,.00055,.00042)*lerp(1.,.5,edge);
    // Dried blood is near black where it was deep. Only the thin margin
    // keeps a rust colour, and the shrinkage cracks open onto it.
    float3 crust=lerp(float3(.0024,.0006,.00045),float3(.012,.0033,.0022),edge*edge*edge);
    crust=lerp(crust,float3(.0055,.0019,.0013),Crack.x*.45*thick);
    float cure=saturate(dry*1.6+edge*dry*1.4);
    return float4(lerp(fresh,crust,cure),cure);
""", -1000, -400, 'Fresh to dried blood')

finish = shader([(shape, 'Shape'), (tag, 'Tag'), (color, 'Cure'), (crack, 'Crack')], """
    float cure=Cure.w;
    float edge=1.-Shape.y;
    // A glassy fresh surface, a crust that turns matte and opens in cracks.
    float rough=lerp(.045+.04*edge,lerp(.62,.84,Crack.x),cure);
    // The meniscus when fresh, a slightly raised dried rim when cured.
    float2 g=Shape.zw*lerp(.02,.012,cure)-Crack.yz*.00025*cure*Shape.y;
    float3 n=normalize(float3(-g,1.));
    return float4(n,rough);
""", -1000, 200, 'Wet gloss, meniscus, crust')

opacity = shader([(shape, 'Shape'), (tag, 'Tag')], """
    // Nearly opaque liquid. Washing water thins it through the residue.
    return Shape.x*saturate(frac(Tag.z)/.9);
""", -1000, 600, 'Coverage', u.CustomMaterialOutputType.CMOT_FLOAT1)
rgb = node('ComponentMask', -600, -400, r=True, g=True, b=True, a=False)
edit.connect_material_expressions(color, '', rgb, '')
nrm = node('ComponentMask', -600, 200, r=True, g=True, b=True, a=False)
edit.connect_material_expressions(finish, '', nrm, '')
rough = node('ComponentMask', -600, 400, r=False, g=False, b=False, a=True)
edit.connect_material_expressions(finish, '', rough, '')
output(rgb, 'BASE_COLOR')
output(nrm, 'NORMAL')
output(rough, 'ROUGHNESS')
sheen = shader([(color, 'Cure')], """
    // A wet film reflects like water; a dry porous crust reflects far less.
    return lerp(.5,.16,Cure.w);
""", -1000, 520, 'Reflectance', u.CustomMaterialOutputType.CMOT_FLOAT1)
output(sheen, 'SPECULAR')
output(node('Constant', -600, 580, r=0.), 'METALLIC')
output(opacity, 'OPACITY')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat, False):
    raise RuntimeError('Blood pool material was not saved')
print('Saved blood pool decal')
