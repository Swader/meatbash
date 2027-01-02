"""Blood on the street as a projected liquid: pools, droplets and drag smears.

The decal colour of each component carries its state:
R seed, G dryness (0 fresh, 1 dried), B the kind index (0 pool,
1 droplet, 2 smear, 3 seep under a pool) plus .9 times the residue left by washing water.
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
        if(kind<.25||kind>1.25){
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
    return float4(hc,T.x,(T.y-T.x)*100.,(T.z-T.x)*100.);
""", -1500, -100, 'Liquid height in decal space')

# Shrinkage cracks and flakes in the dried crust: a cell network in decal
# space. Each flake tilts a little on its own, so the crust breaks up the
# light at close range; the seams between flakes open onto darker blood.
crack = shader([(uv, 'UV'), (tag, 'Tag')], """
    float seed=frac(Tag.x)*37.3;
    float2 s=UV*34.+seed;
    float2 c=floor(s),f=frac(s);
    float f1=8.,f2=8.;
    float2 near=0.;
    for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++){
        float2 g=float2(x,y);
        float2 o=frac(sin(float2(dot(c+g,float2(127.1,311.7)),dot(c+g,float2(269.5,183.3))))*43758.5453);
        float d=length(g+.15+.7*o-f);
        if(d<f1){f2=f1;f1=d;near=c+g;} else if(d<f2) f2=d;
    }
    float2 r=frac(sin(float2(dot(near,float2(41.3,289.1)),dot(near,float2(157.9,73.3))))*15731.7);
    float seam=1.-smoothstep(0.,.05,f2-f1);
    // Flakes lift at their edges as they curl.
    float curl=smoothstep(.02,.16,f2-f1);
    return float4(seam,(r-.5)*curl,r.x);
""", -1500, 400, 'Crust cracks and flakes')

body = shader([(shape, 'Shape'), (uv, 'UV'), (tag, 'Tag')], """
    float hc=Shape.x;
    float aa=max(fwidth(hc),.004);
    float cover=smoothstep(-aa,aa,hc);
    // Two slow noise fields: swells in the depth where the liquid settled
    // unevenly, and patches that stay tacky for the first minutes.
    float2 v=0.;
    for(int k=0;k<2;k++){
        float2 z=UV*(k==0?2.3:3.1)+frac(Tag.x)*(k==0?7.:13.);
        float2 i=floor(z),f=frac(z),w=f*f*(3.-2.*f);
        float a=frac(sin(dot(i,float2(127.1,311.7)))*43758.5453);
        float b=frac(sin(dot(i+float2(1.,0.),float2(127.1,311.7)))*43758.5453);
        float c=frac(sin(dot(i+float2(0.,1.),float2(127.1,311.7)))*43758.5453);
        float d=frac(sin(dot(i+float2(1.,1.),float2(127.1,311.7)))*43758.5453);
        float n=lerp(lerp(a,b,w.x),lerp(c,d,w.x),w.y);
        if(k==0) v.x=n; else v.y=n;
    }
    // Deep in the middle, thinning over the outer third.
    // Drops are small and deep all through.
    float kind=floor(Tag.z+.001)*.5;
    float depth=saturate(hc*(kind>.25&&kind<.75?6.:2.2))*(.7+.6*v.x);
    // A seep is blood that crept out under an existing pool. It joins it
    // without an edge of its own: deep throughout, fading softly, no tide.
    float seep=kind>1.25?1.:0.;
    depth=lerp(depth,saturate(.75+.25*hc*3.)*(.85+.3*v.x),seep);
    cover=lerp(cover,smoothstep(0.,.3,hc),seep);
    float tack=smoothstep(.55,.8,v.y);
    // A tide mark: the darker line a drying edge leaves on its boundary.
    float tide=exp(-hc*hc/.0012)*cover*(1.-seep);
    return float4(cover,depth,tack,tide);
""", -1500, 700, 'Cover, depth, tack, tide')

color = shader([(shape, 'Shape'), (tag, 'Tag'), (crack, 'Crack'), (body, 'Body')], """
    float dry=saturate(Tag.y);
    float depth=Body.y;
    float rim=1.-Shape.y;
    // Fresh blood is a deep saturated red, darkest in the meniscus at
    // the edge where the film curls down onto the ground.
    float3 fresh=float3(.0085,.00055,.00042)*lerp(1.,.5,rim);
    // Dried blood is near black where it was deep and a thin rust film
    // where it was shallow. The cracks open onto darker blood below.
    float3 crust=lerp(float3(.016,.0046,.003),float3(.0016,.00045,.00035),smoothstep(.05,.6,depth));
    crust*=lerp(1.,.45,Crack.x*smoothstep(.2,.6,depth));
    crust*=.93+.14*Crack.w;
    crust=lerp(crust,float3(.0035,.0011,.0008),Body.w*.8);
    // The thin edge dries first, the deep middle last.
    float cure=saturate(dry*1.5+(1.-depth)*dry*1.2);
    return float4(lerp(fresh,crust,cure),cure);
""", -1000, -400, 'Fresh to dried blood')

finish = shader([(shape, 'Shape'), (tag, 'Tag'), (color, 'Cure'), (crack, 'Crack'), (body, 'Body')], """
    float cure=Cure.w;
    float dry=saturate(Tag.y);
    float rim=1.-Shape.y;
    float depth=Body.y;
    // Glassy when fresh. The crust goes matte, except for tacky patches
    // in the deepest blood that keep a dull gloss until fully dry.
    float matte=lerp(.58,.82,Crack.x);
    float gloss=Body.z*smoothstep(.3,.7,depth)*(1.-smoothstep(.8,1.,dry));
    float rough=lerp(.05+.04*rim,lerp(matte,.38,gloss*.8),cure);
    // Rinsed stains lie under the same film of water as the road around
    // them; a matte crust there reads as a pale haze.
    rough=lerp(.1,rough,smoothstep(.35,.9,saturate(frac(Tag.z)/.9)));
    // The meniscus when fresh. Flake tilt caught the sky as coloured
    // cells, so the crust shows its cracks through colour and roughness.
    float2 g=Shape.zw*.02*(1.-cure);
    float3 n=normalize(float3(-g,1.));
    return float4(n,rough);
""", -1000, 200, 'Wet gloss, crust flakes')

sheen = shader([(color, 'Cure')], """
    // Blood reflects like water when wet and far less as a porous crust.
    return lerp(.3,.12,Cure.w);
""", -1000, 520, 'Reflectance', u.CustomMaterialOutputType.CMOT_FLOAT1)

opacity = shader([(body, 'Body'), (tag, 'Tag'), (color, 'Cure')], """
    // Nearly opaque liquid. Once dry, the thin outer film turns
    // translucent so the road shows through it; washing thins all of it.
    float film=lerp(1.,max(lerp(.45,1.,smoothstep(.04,.45,Body.y)),.9*Body.w),Cure.w);
    return Body.x*film*saturate(frac(Tag.z)/.9);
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
output(sheen, 'SPECULAR')
output(node('Constant', -600, 580, r=0.), 'METALLIC')
output(opacity, 'OPACITY')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat, False):
    raise RuntimeError('Blood pool material was not saved')
print('Saved blood pool decal')

# The rinsed stain: the same colour and coverage, nothing else. A decal that
# writes normal and roughness replaces the wet road's sheen, which showed as a
# pale haze over rinsed stains in the rain.
rinse_path = root + 'BloodRinse'
if assets.does_asset_exist(rinse_path):
    assets.delete_asset(rinse_path)
rinse = assets.duplicate_loaded_asset(mat, rinse_path)
if not rinse:
    raise RuntimeError('Cannot duplicate the blood pool decal')
for prop in ('NORMAL', 'ROUGHNESS', 'SPECULAR', 'METALLIC'):
    src = edit.get_material_property_input_node(rinse, getattr(u.MaterialProperty, 'MP_'+prop))
    if src:
        edit.delete_material_expression(rinse, src)
edit.recompile_material(rinse)
if not assets.save_loaded_asset(rinse, False):
    raise RuntimeError('Rinsed blood decal was not saved')
print('Saved rinsed blood decal')
