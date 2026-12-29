"""Broken tide marks from two scales of aggregate and brick dust, projected on the gutter."""
import unreal as u

assets = u.EditorAssetLibrary
edit = u.MaterialEditingLibrary
root = '/Game/Street/'
name = 'Runoff'
mat = (assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
       u.AssetToolsHelpers.get_asset_tools().create_asset(name,root,u.Material,u.MaterialFactoryNew()))
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('material_domain', u.MaterialDomain.MD_DEFERRED_DECAL)


def node(kind, x, y, **props):
    expr = edit.create_material_expression(mat, getattr(u, 'MaterialExpression'+kind), x,y)
    for k,v in props.items():
        expr.set_editor_property(k,v)
    return expr


def op(kind, x, y, a, b=None):
    n = node(kind,x,y)
    for src, pin in [(a,'A'),(b,'B')]:
        if src is None:
            continue
        if isinstance(src,(int,float)):
            src = node('Constant',x-170,y+100,r=float(src))
        if not edit.connect_material_expressions(src,'',n,pin if b is not None else ''):
            raise RuntimeError(f'Cannot wire {kind} input {pin}')
    return n


def output(src, prop):
    if not edit.connect_material_property(src,'',getattr(u.MaterialProperty,'MP_'+prop)):
        raise RuntimeError(f'Cannot set {prop}')


def sample(src, uv, y):
    tex = node('TextureSample',-1720,y,texture=assets.load_asset(root+src))
    if not edit.connect_material_expressions(uv,'',tex,'UVs'):
        raise RuntimeError(src)
    return tex


uv = node('TextureCoordinate',-2340,-280)
pos = op('Subtract',-1720,-570,op('Multiply',-1980,-570,uv,2),1)
rim = op('OneMinus',-1240,-570,op('DotProduct',-1460,-570,pos,pos))
dust = sample('ph_brickgrit',uv,-210)
gravel = sample('ph_aggregate',op('Multiply',-1940,180,uv,2.77),180)
mask = node('Constant3Vector',-1720,540,constant=u.LinearColor(.68,.24,.08,1.))
streak = op('Multiply',-1200,-130,op('DotProduct',-1460,-140,dust,mask),3.7)
chips = op('Multiply',-1200,240,op('DotProduct',-1460,210,gravel,mask),1.18)
pores = op('Add',-941,110,streak,chips)
wash = op('Subtract',-724,-280,rim,pores)
soft = op('Saturate',-294,-280,op('Multiply',-508,-280,wash,3.8))
strength = node('ScalarParameter',-270,40,parameter_name='Density',default_value=.79)
output(op('Multiply',-70,-240,soft,strength),'OPACITY')
tint = node('VectorParameter',-456,315,parameter_name='Silt',default_value=u.LinearColor(.121,.15,.119,1))
output(op('Multiply',-128,300,dust,tint),'BASE_COLOR')
output(node('ScalarParameter',-70,615,parameter_name='Roughness',default_value=.45),'ROUGHNESS')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat,False):
    raise RuntimeError('Runoff material was not saved')
print('Saved street runoff')

# Glass is a separate, breakable section. The light framing, weather seals
# and route lettering keep their positions in the original fleet atlas.
name='VehicleGlass'
mat = (assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
       u.AssetToolsHelpers.get_asset_tools().create_asset(name,root,u.Material,u.MaterialFactoryNew()))
mat.set_editor_property('shading_model',u.MaterialShadingModel.MSM_DEFAULT_LIT)
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
mat.set_editor_property('screen_space_reflections',True)
mat.set_editor_property('two_sided',True)
base=node('TextureSampleParameter2D',-1720,-261,parameter_name='ColorMap',texture=assets.load_asset(root+'cab'))
luma=node('Constant3Vector',-1720,-568,constant=u.LinearColor(.32,.54,.14,1))
value=op('DotProduct',-1416,-520,base,luma)
trim=op('Saturate',-795,-570,op('Multiply',-978,-570,op('Subtract',-1208,-570,value,.071),6.2))
dark=node('Constant3Vector',-907,-37,constant=u.LinearColor(.014,.028,.034,1))
paint=op('Add',-657,-70,op('Multiply',-1168,-97,base,.31),dark)
color=op('LinearInterpolate',-379,-145,paint,base)
if not edit.connect_material_expressions(trim,'',color,'Alpha'):
    raise RuntimeError('Glass mask')
output(color,'BASE_COLOR')
# The glass transmits the cabin. The grille and painted trim in the
# same scan stay opaque. UE handles reflection at the actual view angle.
tint=node('Constant3Vector',-909,-833,constant=u.LinearColor(.624,.745,.724,1))
film=node('ThinTranslucentMaterialOutput',-148,-909)
if not edit.connect_material_expressions(tint,'',film,'TransmittanceColor'):
    raise RuntimeError('Windshield transmission')
# Absorption and glare rise at grazing angles. Keep the opaque seal
# and route lettering intact where the original atlas supplies them.
angle=node('Fresnel',-710,-1243,exponent=3.7,base_reflect_fraction=.045)
film_mask=op('Add',-424,-1072,op('Multiply',-509,-1273,angle,.51),.139)
output(op('Max',-201,-742,trim,film_mask),'OPACITY')
output(op('Add',-60,129,op('Multiply',-276,124,trim,.331),.115),'ROUGHNESS')
output(node('Constant',-62,327,r=.507),'SPECULAR')
mat.set_editor_property('shading_model',u.MaterialShadingModel.MSM_THIN_TRANSLUCENT)
pins=[]
for field in ('Panel','Clock','Wet','Rain'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',field)
    pins.append(pin)
# Local coordinates follow the bent sheet as the chassis turns. Give
# each rivulet a different speed and break up the track behind its bead.
code="""
    float2 q=Panel*float2(23.,12.);
    float footprint=max(length(ddx(q)),length(ddy(q)));
    float fade=saturate(1.0-footprint*1.6)*Wet;
    float strip=floor(q.x);
    float seed=frac(sin(strip*83.27)*2395.);
    q.y+=seed*71.+Clock*(.19+1.5*seed*seed)*Rain;
    float2 f=frac(q)-.5;
    float2 cell=floor(q);
    float3 h=frac(cell.xyx*float3(.0919,.11369,.13787));
    h+=dot(h,h.yzx+33.33);
    float2 jitter=frac((h.xx+h.yz)*h.zy);
    f-=(jitter-.5)*.49;
    f.x+=sin(Panel.y*91.+strip)*.056;
    float2 p=f*float2(1.,1.37);
    float drop=exp2(-102.*dot(p,p));
    float trail=exp2(-352.*f.x*f.x)*saturate(f.y*8.)*(1.-saturate(f.y*2.));
    float2 d=(p*drop*5.+float2(f.x*trail*1.6,0.))*fade;
    return normalize(float3(d,1.));
"""
beads=node('Custom',-482,801,inputs=pins,code=code,description='Beads on moving glass',
           output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
for src,key in [(node('TextureCoordinate',-850,607,coordinate_index=1),'Panel'),
                (node('Time',-850,780),'Clock'),
                (node('ScalarParameter',-850,952,parameter_name='Wet',default_value=.65),'Wet'),
                (node('ScalarParameter',-850,1124,parameter_name='RainRate',default_value=.9),'Rain')]:
    if not edit.connect_material_expressions(src,'',beads,key):
        raise RuntimeError(key)
output(beads,'NORMAL')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat,False):
    raise RuntimeError('Vehicle glass material was not saved')
print('Saved street glass')

# UV0 follows the cut of each strip. UV1 carries the free span and a
# phase fixed to this rib, so the two faces lift together in a gust.
name='StreetCanvas'
mat=(assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
     u.AssetToolsHelpers.get_asset_tools().create_asset(name,root,u.Material,u.MaterialFactoryNew()))
edit.delete_all_material_expressions(mat)
uv=node('TextureCoordinate',-2030,74)
dye=node('VertexColor',-1215,-334)
warp=op('Multiply',-1820,73,uv,1.41)
grime=sample('ph_aggregate',warp,150)
luma=node('Constant3Vector',-1332,46,constant=u.LinearColor(.28,.61,.11,1))
shade=op('Add',-843,61,op('Multiply',-1030,63,op('DotProduct',-1198,63,grime,luma),1.54),.557)
wet=node('ScalarParameter',-1144,374,parameter_name='Wet',default_value=.5)
dry=op('OneMinus',-743,349,op('Multiply',-921,347,wet,.32))
output(op('Multiply',-316,-62,op('Multiply',-578,-106,dye,shade),dry),'BASE_COLOR')
output(op('Subtract',-309,294,.865,op('Multiply',-547,311,wet,.243)),'ROUGHNESS')
output(node('Constant',-308,473,r=.31),'SPECULAR')
weave=node('TextureSample',-748,601,texture=assets.load_asset(root+'ph_slab_n'),
           sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
if not edit.connect_material_expressions(op('Multiply',-1019,665,uv,6.42),'',weave,'UVs'):
    raise RuntimeError('Awning weave coordinates')
output(weave,'NORMAL')
pins=[]
for field in ('Panel','Tie','Clock','Breeze'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',field)
    pins.append(pin)
motion=node('Custom',-457,1112,inputs=pins,code="""
    float2 w=Breeze.xy*.0039;
    float t=Clock*(2.9+length(w))+Tie.y;
    float phi=t-Panel.x*5.2+Panel.y*2.7;
    float pulse=sin(phi)+.36*sin(1.71*t+Panel.x*11.)+.19*sin(4.1*t-Panel.x*28.);
    return float3(w*(1.9+1.58*pulse),length(w)*(.55+1.21*pulse))*Tie.x;
""",description='Loose cloth between fixed ties',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
for src,key in [(uv,'Panel'),(node('TextureCoordinate',-1010,1043,coordinate_index=1),'Tie'),
                (node('Time',-1010,1231),'Clock'),
                (node('VectorParameter',-1010,1423,parameter_name='Wind',default_value=u.LinearColor(0,200,0,1)),'Breeze')]:
    if not edit.connect_material_expressions(src,'',motion,key):
        raise RuntimeError(key)
output(motion,'WORLD_POSITION_OFFSET')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat,False):
    raise RuntimeError('Street canvas was not saved')
print('Saved street canvas')

# The second set of coordinates travels with the fracture. It stores
# centimetres behind the facade and height in original brick courses.
# Sample the broken bed, the fired cores and the coarse concrete backing
# in one material section so a single fracture needs no extra draw call.
name='ClayCore'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else u.AssetToolsHelpers.get_asset_tools().create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
uv=node('TextureCoordinate',-2520,100)
profile=node('TextureCoordinate',-2520,328,coordinate_index=1)
clay=op('Multiply',-2270,440,uv,1.71)
stone=op('Multiply',-2270,970,uv,2.38)
def grain(name,coords,y):
    tex=node('TextureSample',-1710,y,texture=assets.load_asset(root+name+'_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    if not edit.connect_material_expressions(coords,'',tex,'UVs'):
        raise RuntimeError(name)
    return tex
def shader(inputs,code,y,label):
    pins=[]
    for src,key in inputs:
        pin=u.CustomInput()
        pin.set_editor_property('input_name',key)
        pins.append(pin)
    result=node('Custom',-968,y,inputs=pins,code=code,description=label,output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
    for src,key in inputs:
        if not edit.connect_material_expressions(src,'',result,key):
            raise RuntimeError(key)
    return result
broken=sample('ph_brickgrit',clay,6)
stonechips=sample('ph_aggregate',stone,354)
n1=grain('ph_brickgrit',clay,783)
n2=grain('ph_aggregate',stone,1132)
phase=shader([(profile,'Bed'),(uv,'FaceUV'),(n1,'Grit'),(n2,'Sand')],"""
    float scatter = .61*Grit.x + .39*Sand.y;
    float course = Bed.y + .076*scatter;
    float row = floor(course);
    // A cut parallel to the street has constant depth. Counting head
    // joints by depth there makes an entire course read as mortar.
    // Read the long face across the scan and the returns into the bed.
    float2 run = float2(FaceUV.x*128.,Bed.x);
    float2 slope = fwidth(run);
    // The projected area ratio cancels distance and foreshortening.
    // Rotating the debris must not change its joint pattern.
    float2 area = abs(ddx(run)*ddy(Bed.y)-ddy(run)*ddx(Bed.y));
    float front = 1.-smoothstep(.08,.75,area.y/max(.0000001,area.x));
    float stagger = frac(row*.5);
    float2 joints = run/float2(21.6,10.1)+float2(stagger,.38+.53*stagger)+.089*scatter;
    float a = abs(frac(course+.5)-.5);
    float2 b = abs(frac(joints+.5)-.5);
    float aa = min(.29,.48*fwidth(Bed.y));
    float bed = 1.-smoothstep(.023-aa,.078+aa,a);
    float2 soft = min(.24,.43*slope/float2(21.6,10.1));
    float2 ends = 1.-smoothstep(float2(.011,.022)-soft,float2(.042,.065)+soft,b);
    float head = lerp(ends.y,ends.x,front);
    float joint = lerp(joints.y,joints.x,front);
    float mortar = saturate(max(bed,head)*saturate(1.02+scatter*.57));
    float core = smoothstep(13.,20.,Bed.x+scatter*4.+1.2*sin(3.1*course));
    float kiln = frac(52.982*frac(dot(float2(floor(joint),row),float2(.06711,.005837))));
    return float3(mortar,core,kiln);
""",64,'Irregular joints at the original course height')
color=shader([(phase,'Mask'),(broken,'Ceramic'),(stonechips,'Rock')],"""
    float3 brick = (Ceramic*.73+.079)*lerp(float3(.61,.26,.159),float3(1.19,.47,.248),Mask.z);
    float3 lime = (Rock*.71+.064)*float3(.76,.678,.571);
    float3 aggregate=(Rock+.051)*float3(.536,.495,.443);
    return lerp(lerp(brick,lime,Mask.x),aggregate,Mask.y);
""",463,'Fired clay and the concrete behind it')
normal=shader([(phase,'Mask'),(n1,'Grit'),(n2,'Sand')],"""
    float2 grain=lerp(Grit.xy,Sand.xy,max(Mask.x,Mask.y));
    return normalize(float3(grain*1.38,.86));
""",916,'Crushed stone normal')
output(color,'BASE_COLOR')
output(normal,'NORMAL')
output(node('Constant',-180,535,r=.819),'ROUGHNESS')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat,False):
    raise RuntimeError('Fracture material was not saved')
print('Saved bonded clay and mortar')

