"""Residue the flesh leaves on what it touches: prints, smears, drips and stains.

Each tile of residue is a small CPU field uploaded as a texture:
R amount (thickness of the deposit), G moisture (1 fresh and liquid, 0 dry),
B stain soaked into the surface, A powder worked into the deposit.
The tile frame arrives as parameters, so the same field can be drawn as a
projected decal on opaque street surfaces and as a film on glass.
"""
import unreal as u

assets = u.EditorAssetLibrary
edit = u.MaterialEditingLibrary
root = '/Game/Street/'


def create(name):
    if assets.does_asset_exist(root+name):
        return assets.load_asset(root+name)
    return u.AssetToolsHelpers.get_asset_tools().create_asset(name, root, u.Material, u.MaterialFactoryNew())


# Shared evaluation of the field. Outputs: Col (linear base colour),
# Alpha (coverage), WN (world normal), Rough (roughness), Cov (residue only).
FIELD = """
    float3 U=AxisU.xyz, W=AxisV.xyz, N=Normal.xyz;
    float size=Origin.w;
    float res=max(AxisU.w,1.);
    float2 px=float2(dot(Rel,U),dot(Rel,W));
    float2 uv=px/size+.5;
    float inside=step(0.,uv.x)*step(uv.x,1.)*step(0.,uv.y)*step(uv.y,1.);
    uv=saturate(uv);
    float texel=1./res;
    float4 s=Texture2DSampleLevel(Field,FieldSampler,uv,0.);
    float aL=Texture2DSampleLevel(Field,FieldSampler,uv-float2(texel,0.),0.).r;
    float aR=Texture2DSampleLevel(Field,FieldSampler,uv+float2(texel,0.),0.).r;
    float aD=Texture2DSampleLevel(Field,FieldSampler,uv-float2(0.,texel),0.).r;
    float aU=Texture2DSampleLevel(Field,FieldSampler,uv+float2(0.,texel),0.).r;
    // Value noise in centimetres on the tile plane. Three scales break the
    // edge of the deposit into the creep of a liquid on a rough surface.
    float fine=0., coarse=0.;
    {
        float amp=.5; float2 z=px*.37+Origin.xy*.013;
        for(int o=0;o<3;o++){
            float2 i=floor(z),f=frac(z),w=f*f*(3.-2.*f);
            float a=frac(sin(dot(i,float2(127.1,311.7)))*43758.5453);
            float b=frac(sin(dot(i+float2(1.,0.),float2(127.1,311.7)))*43758.5453);
            float c=frac(sin(dot(i+float2(0.,1.),float2(127.1,311.7)))*43758.5453);
            float d=frac(sin(dot(i+float2(1.,1.),float2(127.1,311.7)))*43758.5453);
            fine+=amp*lerp(lerp(a,b,w.x),lerp(c,d,w.x),w.y);
            z=z*2.13+float2(7.1,3.3); amp*=.5;
        }
        float2 q=px*.061+Origin.yx*.007;
        float2 i=floor(q),f=frac(q),w=f*f*(3.-2.*f);
        float a=frac(sin(dot(i,float2(269.5,183.3)))*43758.5453);
        float b=frac(sin(dot(i+float2(1.,0.),float2(269.5,183.3)))*43758.5453);
        float c=frac(sin(dot(i+float2(0.,1.),float2(269.5,183.3)))*43758.5453);
        float d=frac(sin(dot(i+float2(1.,1.),float2(269.5,183.3)))*43758.5453);
        coarse=lerp(lerp(a,b,w.x),lerp(c,d,w.x),w.y);
    }
    fine/=.875;
    float h=s.r, m=s.g, stain=s.b, paste=s.a;
    float t=saturate((h-.08)/.62);
    float wetF=smoothstep(.12,.7,m);
    // Edge: a wet deposit has a smooth meniscus, a dry one a ragged rim.
    float edge=h+(fine-.5)*lerp(.16,.08,wetF)+(coarse-.5)*.06;
    float cov=smoothstep(.02,.17,edge);
    // Dry, thick residue splits into plates. Cell size grows with depth.
    float crack=0.;
    {
        float cell=1.1+2.6*t;
        float2 g=px/cell; float2 gi=floor(g), gf=frac(g);
        float d1=8., d2=8.;
        for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++){
            float2 o=float2(x,y);
            float2 r=frac(sin(float2(dot(gi+o,float2(127.1,311.7)),dot(gi+o,float2(269.5,183.3))))*43758.5453);
            float dd=length(o+r-gf);
            if(dd<d1){d2=d1;d1=dd;} else if(dd<d2) d2=dd;
        }
        crack=(1.-smoothstep(.02,.11,d2-d1))*smoothstep(.22,.55,t)*(1.-wetF)*(1.-wetF);
    }
    float age=saturate(Age/2.5);
    // Surface cavities the liquid finds: slab joints and crack bevels tilt
    // away from the tile plane; gaps sit a little below it. The street
    // drains toward the kerb along the same section as the asphalt.
    float3 gn=normalize(cross(ddx(Rel),ddy(Rel)));
    float level=abs(dot(gn,N));
    float sink=-dot(Rel,N);
    // Only near-level bevels count: a curved trunk or an offset plane is
    // not a cavity.
    float joint=(1.-smoothstep(.975,.997,level))*smoothstep(.9,.95,level)*(1.-smoothstep(1.5,4.,abs(sink)));
    float3 wp=Origin.xyz+Rel;
    float2 road=abs(wp.xy-round(wp.xy/5200.)*5200.);
    float across=min(road.x,road.y);
    float gutter=smoothstep(470.,560.,across)*(1.-smoothstep(592.,628.,across))*step(.6,abs(N.z));
    // Wet residue gathers in the joints before it dries.
    h=saturate(h*(1.+.7*joint*wetF));
    t=saturate((h-.08)/.62);
    // A thin film breaks into fibres that let the surface show through;
    // thick beads and pools close over it.
    cov*=lerp(smoothstep(.3,.62,fine*.8+coarse*.2+h),1.,smoothstep(.18,.45,h));
    // Fresh blood is dark and only moderately saturated; bright, saturated
    // red turns orange in the sun through the tone curve.
    float3 fresh=lerp(float3(.032,.0045,.0034),float3(.019,.0032,.0026),t);
    // Serum and fat at the very edge of a smear.
    fresh=lerp(float3(.03,.0065,.005),fresh,smoothstep(.03,.2,h));
    float3 dried=lerp(float3(.03,.009,.006),float3(.0085,.0029,.0021),t);
    float3 aged=lerp(float3(.02,.011,.008),float3(.0075,.0045,.0035),t);
    dried=lerp(dried,aged,age);
    float3 col=lerp(dried,fresh,wetF);
    // Rain dilutes a thin deposit into watery red, losing opacity first.
    float dil=(1.-smoothstep(.1,.45,h))*smoothstep(.55,.95,m)*Rain;
    col=lerp(col,float3(.05,.012,.009),dil*.6);
    // Dust soaks up the liquid into a dull grey-brown paste.
    col=lerp(col,float3(.05,.03,.022)*(1.-.35*age),paste*.25);
    col*=1.-.5*crack;
    col*=.88+.24*fine*(1.-wetF);
    // Prints read against pale paving and dark asphalt alike: the film is
    // mostly opaque where it lies, thin only in its broken fibres.
    float alphaR=cov*(.74+.24*smoothstep(.12,.6,h))*lerp(1.,.45,dil);
    // A greasy halo: serum and fat spread a few centimetres past the
    // blood, darkening the surface a little and making it shine.
    // Only ground texels the blood does not already cover pay for the taps.
    float halo=0., nearWet=0.;
    [branch] if(alphaR<.97&&abs(N.z)>.6&&cov<.99) {
        float4 fL=Texture2DSampleLevel(Field,FieldSampler,uv-float2(3.*texel,0.),0.);
        float4 fR=Texture2DSampleLevel(Field,FieldSampler,uv+float2(3.*texel,0.),0.);
        float4 fD=Texture2DSampleLevel(Field,FieldSampler,uv-float2(0.,3.*texel),0.);
        float4 fU=Texture2DSampleLevel(Field,FieldSampler,uv+float2(0.,3.*texel),0.);
        float near=.25*(fL.r+fR.r+fD.r+fU.r);
        nearWet=.25*(fL.g+fR.g+fD.g+fU.g);
        halo=smoothstep(.02,.2,near)*(1.-alphaR)*lerp(.35,1.,smoothstep(.1,.6,nearWet))*smoothstep(.6,.8,abs(N.z));
    }
    // The stain is the pigment that stayed in the pores after washing:
    // faint on open ground, strong in joints, cracks and the gutter.
    float stainA=smoothstep(.06,.7,stain)*lerp(.2,1.,Porosity)*.8*(.6+.8*coarse)*(.75+.5*fine);
    stainA=saturate(stainA*(.4+1.5*joint+.9*gutter));
    // A desaturated rust-brown darkening of the surface, never pink.
    float3 stainC=lerp(float3(.03,.015,.01),float3(.024,.015,.011),age);
    float haloA=halo*.1;
    float A=alphaR+stainA*(1.-alphaR);
    float3 C=(col*alphaR+stainC*stainA*(1.-alphaR))/max(A,1e-4);
    C=lerp(float3(.03,.02,.017),C,A/max(A+haloA*(1.-A),1e-4));
    A=A+haloA*(1.-A);
    // Only the surfaces facing the tile receive it. The depth of the
    // projection fades before the box ends.
    float facing=smoothstep(.22,.55,level);
    float depthMask=1.-smoothstep(.55*Depth,Depth,abs(dot(Rel,N)));
    A*=inside*facing*depthMask*(1.-Fade);
    // Only thick liquid stands proud; a film follows the surface. Keep
    // the meniscus low so a pool reads as liquid, not a hole.
    float lift=lerp(.015,.045,wetF)*smoothstep(.25,.75,h);
    float2 grad=float2(aR-aL,aU-aD)*(res/(2.*size))*lift*size*.55;
    // The decal normal replaces the surface grain it covers. A thin film
    // keeps a strong grain of its own so gravel and render still read
    // through it instead of a flat violet haze; pools stay smooth.
    float thinF=1.-smoothstep(.2,.6,h);
    float2 ripple=(float2(fine,coarse)-.5)*lerp(lerp(.25,.09,wetF),.4,thinF)*cov;
    float2 groove=(fine-.5)*crack*float2(.8,-.8);
    float3 WN=normalize(N-U*(grad.x+ripple.x+groove.x)-W*(grad.y+ripple.y+groove.y));
    // A thin film only darkens the surface; a mirror film would show the sky
    // as a pink or violet haze. Gloss belongs to beads and pools.
    float roughWet=lerp(.8,.16,smoothstep(.25,.65,h));
    float roughDry=lerp(.74,.4,t)+.18*crack;
    float rough=lerp(roughDry,roughWet,wetF);
    rough=lerp(rough,.82,paste*.7);
    float shine=lerp(.8,.62,smoothstep(.1,.6,nearWet));
    rough=lerp(lerp(.6,shine,halo),rough,alphaR/max(A,1e-4));
    // Channel views for tuning: meatbash.ResidueDebug.
    [branch] if(Debug>.5) {
        float box=inside*facing*depthMask;
        if(Debug<1.5) {C=float3(h,m,stain);A=box*step(.004,h+m+stain);}
        else if(Debug<2.5) {C=float3(paste,paste,paste);A=box*step(.004,h+paste);}
        else if(Debug<3.5) {WN=N;}
        else {C=float3(alphaR,stainA,haloA);A=box*step(.004,A);}
        rough=1.;
    }
"""


def build(name, decal):
    mat = create(name)
    edit.delete_all_material_expressions(mat)
    # Each property update can compile the material, including the first
    # switch from a newly created opaque surface to a deferred decal.
    mat.set_editor_property('blend_mode', u.BlendMode.BLEND_TRANSLUCENT)
    if decal:
        mat.set_editor_property('material_domain', u.MaterialDomain.MD_DEFERRED_DECAL)
    else:
        mat.set_editor_property('material_domain', u.MaterialDomain.MD_SURFACE)
        mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_DEFAULT_LIT)
        mat.set_editor_property('translucency_lighting_mode', u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
        mat.set_editor_property('two_sided', True)
    mat.set_editor_property('tangent_space_normal', False)

    def node(kind, x, y, **props):
        expr = edit.create_material_expression(mat, getattr(u, 'MaterialExpression'+kind), x, y)
        for k, v in props.items():
            expr.set_editor_property(k, v)
        return expr

    def vec(key, value, x, y):
        return node('VectorParameter', x, y, parameter_name=key, default_value=u.LinearColor(*value))

    def scalar(key, value, x, y):
        return node('ScalarParameter', x, y, parameter_name=key, default_value=value)

    origin = vec('Origin', (0, 0, 0, 200), -2400, -400)
    rgb = node('ComponentMask', -2150, -400, r=True, g=True, b=True, a=False)
    edit.connect_material_expressions(origin, '', rgb, '')
    world = node('WorldPosition', -2400, -600)
    rel = node('Subtract', -1900, -600)
    edit.connect_material_expressions(world, '', rel, 'A')
    edit.connect_material_expressions(rgb, '', rel, 'B')
    field = node('TextureObjectParameter', -2400, 0, parameter_name='Field',
                 texture=assets.load_asset('/Engine/EngineResources/Black'))
    inputs = [(rel, 'Rel'), (origin, 'Origin'),
              (vec('AxisU', (1, 0, 0, 128), -2400, 200), 'AxisU'),
              (vec('AxisV', (0, 1, 0, 0), -2400, 400), 'AxisV'),
              (vec('Normal', (0, 0, 1, 0), -2400, 600), 'Normal'),
              (field, 'Field'),
              (scalar('Age', 0., -2400, 800), 'Age'),
              (scalar('Fade', 0., -2400, 900), 'Fade'),
              (scalar('Rain', 0., -2400, 1000), 'Rain'),
              (scalar('Porosity', 1., -2400, 1100), 'Porosity'),
              (scalar('Depth', 30., -2400, 1200), 'Depth'),
              (scalar('Debug', 0., -2400, 1300), 'Debug')]

    def shader(code, y, label, kind=u.CustomMaterialOutputType.CMOT_FLOAT4):
        pins = []
        for src, key in inputs:
            pin = u.CustomInput()
            pin.set_editor_property('input_name', key)
            pins.append(pin)
        result = node('Custom', -1300, y, inputs=pins, code=code, description=label, output_type=kind)
        for src, key in inputs:
            # Vector parameters give float3 on their default pin; the
            # shader reads the fourth component, so use the RGBA pin.
            out = 'RGBA' if isinstance(src, u.MaterialExpressionVectorParameter) else ''
            if not edit.connect_material_expressions(src, out, result, key):
                raise RuntimeError(key)
        return result

    if decal:
        surface = shader(FIELD+'return float4(C,A);', -400, 'Residue colour and coverage')
        finish = shader(FIELD+'return float4(WN,rough);', 200, 'Residue normal and roughness')
    else:
        # On glass a touch leaves a greasy film even where no colour stays.
        surface = shader(FIELD+"""
            float grease=smoothstep(.004,.05,h+stain*.5)*inside*(1.-Fade)*.16*(.6+.8*fine);
            return float4(C,saturate(A*.9+grease));
        """, -400, 'Film colour and coverage')
        finish = shader(FIELD+"""
            float smear=lerp(.16,.42,fine)*(1.-wetF)+.05*wetF;
            return float4(WN,lerp(smear,rough,saturate(alphaR*1.4)));
        """, 200, 'Film normal and roughness')

    def mask(src, x, y, r, g, b, a):
        n = node('ComponentMask', x, y, r=r, g=g, b=b, a=a)
        edit.connect_material_expressions(src, '', n, '')
        return n

    def output(src, prop):
        if not edit.connect_material_property(src, '', getattr(u.MaterialProperty, 'MP_'+prop)):
            raise RuntimeError(f'Cannot set {prop} on {name}')

    output(mask(surface, -800, -400, True, True, True, False), 'BASE_COLOR')
    output(mask(surface, -800, -200, False, False, False, True), 'OPACITY')
    output(mask(finish, -800, 200, True, True, True, False), 'NORMAL')
    output(mask(finish, -800, 400, False, False, False, True), 'ROUGHNESS')
    # No specular in the debug views, so colours read as they are.
    debug = [src for src, key in inputs if key == 'Debug'][0]
    # The channel views showed the violet and grey hazes are sky reflected
    # off thin film: with no specular the same film reads as dark red over
    # the surface. Only thick liquid reflects like blood; a film barely does.
    keys = ['Rel', 'Origin', 'AxisU', 'AxisV', 'Field', 'Debug']
    pins = []
    for key in keys:
        pin = u.CustomInput()
        pin.set_editor_property('input_name', key)
        pins.append(pin)
    spec = node('Custom', -1000, 560, inputs=pins, description='Residue specular',
                output_type=u.CustomMaterialOutputType.CMOT_FLOAT1, code='''
        float2 px=float2(dot(Rel,AxisU.xyz),dot(Rel,AxisV.xyz));
        float2 uv=saturate(px/Origin.w+.5);
        float h=Texture2DSampleLevel(Field,FieldSampler,uv,0.).r;
        return Debug>.5?0.:lerp(.05,.36,smoothstep(.28,.65,h));''')
    for src, key in inputs:
        if key in keys:
            out = 'RGBA' if isinstance(src, u.MaterialExpressionVectorParameter) else ''
            if not edit.connect_material_expressions(src, out, spec, key):
                raise RuntimeError(key)
    output(spec, 'SPECULAR')
    output(node('Constant', -800, 640, r=0.), 'METALLIC')
    edit.recompile_material(mat)
    if not assets.save_loaded_asset(mat, False):
        raise RuntimeError(f'{name} was not saved')
    print(f'Saved {name}')


build('ResidueDecal', True)
build('ResidueFilm', False)
