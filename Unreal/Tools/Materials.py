"""Build the street's shared surface graph and import private source media in the UE editor."""
import os
from pathlib import Path
import unreal as u

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
root = '/Game/Street/'
bake = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_saved_dir())) / 'Bake'
sounds = Path(os.environ['MEATBASH_ART']) / 'foley'
tasks = []
sources = [*bake.glob('*.png'), *sounds.glob('*.wav'), *bake.glob('Spall[0234567].fbx'), bake/'Embryo.fbx']
sources.append(bake/'Thunder.wav')
sources.extend(sorted((bake/'Haven').glob('*.*')))
for path in sources:
    if assets.does_asset_exist(root + path.stem):
        continue
    task = u.AssetImportTask()
    for name,value in dict(automated=True, filename=str(path), destination_path=root, save=True).items():
        task.set_editor_property(name, value)
    tasks.append(task)
if tasks:
    tools.import_asset_tasks(tasks)
for path in sources:
    if not assets.does_asset_exist(root + path.stem):
        raise RuntimeError(f'Import failed for {path.name}')
    if path.suffix in ('.png','.jpg'):
        texture = assets.load_asset(root + path.stem)
        normal = path.stem.endswith('_n')
        comp = u.TextureCompressionSettings.TC_NORMALMAP if normal else u.TextureCompressionSettings.TC_DEFAULT
        texture.set_editor_property('compression_settings', comp)
        texture.set_editor_property('srgb', not normal and not path.stem.endswith(('_rm','_arm','_alpha')))
        if normal:
            texture.set_editor_property('flip_green_channel', True)
        assets.save_loaded_asset(texture)

def node(kind, x, y, **props):
    expr = edit.create_material_expression(mat, getattr(u, 'MaterialExpression'+kind), x,y)
    for k,v in props.items():
        expr.set_editor_property(k,v)
    return expr

def link(a,b,pin='',out=''):
    if not edit.connect_material_expressions(a,out,b,pin):
        raise RuntimeError(f'Cannot connect {a}.{out} to {b}.{pin}')
    return b

def prop(expr,name,out=''):
    if not edit.connect_material_property(expr,out,getattr(u.MaterialProperty,'MP_'+name)):
        raise RuntimeError(f'Cannot set {name}')

def op(kind,a,b,x,y):
    n=node(kind,x,y)
    link(a,n,'A')
    link(b,n,'B')
    return n

def scalar(name,v,x,y):
    return node('ScalarParameter',x,y,parameter_name=name,default_value=v)

def vector(name,v,x,y):
    return node('VectorParameter',x,y,parameter_name=name,default_value=u.LinearColor(*v))

def ground_light():
    # Project the solid angle of the sole and belly onto the local road
    # hemisphere. Raised feet cast a wider, weaker penumbra. All points
    # are in centimetres, updated from the solved pose.
    keys=['Sole'+str(i) for i in range(14)]
    # Only the spare pairs of a four-footed creature can be occupied
    # by walkers. A zero axis leaves the creature projection unchanged.
    axes={i:'SoleAxis'+str(i) for i in (4,5,11,12)}
    fields=keys+list(axes.values())
    pins=[]
    for field in ['RoadPoint']+fields:
        pin=u.CustomInput()
        pin.set_editor_property('input_name',field)
        pins.append(pin)
    code='float visible = 1.0;\n'
    for i,key in enumerate(keys):
        strength='0.58' if i%7==6 else '0.91'
        code+='''{
            float3 offset = %s.xyz - RoadPoint;
            float radius = %s.w;
        '''%(key,key)
        if i in axes:
            # Project onto the pitched segment between the heel and toe.
            # W carries the inverse squared length, shared by every pixel.
            code+='''    float4 span = %s;
            offset += span.xyz*saturate(-dot(offset,span.xyz)*span.w);
        '''%axes[i]
        code+='''    float inv = rsqrt(max(dot(offset,offset),1.0));
            float fraction = saturate(radius*inv);
            float horizon = saturate((offset.z + radius*.15)*inv);
            visible *= 1.0 - %s*fraction*fraction*horizon;
        }
        '''%strength
    code+='return max(0.055,visible);'
    light=node('Custom',-1630,3270,inputs=pins,code=code,description='Planted foot visibility')
    link(node('WorldPosition',-2250,2820),light,'RoadPoint')
    for i,key in enumerate(fields):
        y=3100+i*214
        v=vector(key,(0,0,0,0),-2210,y)
        point=link(v,node('AppendVector',-1930,y),'A')
        link(v,point,'B','A')
        link(point,light,key)
    prop(op('Multiply',light,scalar('DrySpecular',.5,-1175,3161),-720,3365),'SPECULAR')
    return light

for name in ['Surface','StreetWalk','StreetMeal','StreetTimber','StreetWear','CoachPaint','Canopy','StreetLeaves','Flesh','Shopfront','Facade']:
    mat = assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property('two_sided',True)
    if name in ('Canopy','StreetLeaves'):
        mat.set_editor_property('blend_mode',u.BlendMode.BLEND_MASKED)
    if name == 'Shopfront':
        mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
        mat.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
        mat.set_editor_property('screen_space_reflections',True)
        mat.set_editor_property('two_sided',False)
    texcoord = node('TextureCoordinate',-1700,0)
    tile = vector('Tile',(1,1,0,0),-1700,200)
    offset = vector('Offset',(0,0,0,0),-1500,440)
    scale = link(tile,node('ComponentMask',-1480,220,r=True,g=True,b=False,a=False))
    shift = link(offset,node('ComponentMask',-1280,400,r=True,g=True,b=False,a=False))
    uv = op('Add',op('Multiply',texcoord,scale,-1270,0),shift,-1080,0)
    albedo = link(uv,node('TextureSampleParameter2D',-850,-300,parameter_name='ColorMap',texture=assets.load_asset(root+'brick')), 'UVs')
    tint = vector('Tint',(1,1,1,1),-840,-550)
    color = op('Multiply',albedo,tint,-530,-300)
    if name == 'StreetWear':
        # The second UV set follows the garment through both IK and ragdoll.
        # Distinguish the olive shell, blue down jacket and ivory shirt from
        # exposed skin, the belt and trouser fabric across the scans.
        dye=node('VectorParameter',-1180,-852,parameter_name='Dye',use_custom_primitive_data=True,primitive_data_index=0)
        rest=node('TextureCoordinate',-1190,-1084,coordinate_index=1)
        pins=[]
        for key in ['Cloth','Pigment','Pattern','RestUV','Opening']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        weave=node('Custom',-292,-531,inputs=pins,code="""
float y = dot(Cloth, float3(.213,.715,.072));
float3 hue = Cloth / max(.002,y);
float shell = smoothstep(.49,.82,hue.g/max(.001,hue.r)) * (1.-smoothstep(.76,1.08,hue.b));
float down = smoothstep(1.23,1.82,hue.b);
float shirt = smoothstep(.44,.67,hue.b) * (1.-smoothstep(1.2,1.5,hue.b)) * smoothstep(.009,.051,y);
float weight = Pattern < 1.5 ? shell : (Pattern < 2.5 ? down : shirt);
// The down jacket and its cap share the same blue fabric.
float top = abs(Pattern-2.) < .1 ? 1. : 1.-smoothstep(.826,.864,RestUV.y);
weight *= smoothstep(.436,.493,RestUV.y) * top;
// Protect the brightest highlights on forehead and fingers. Leave
// the eyes, shadowed cheeks and dark hair at their scanned values.
float face = smoothstep(.793,.847,RestUV.y);
float palm = smoothstep(.115,.148,abs(RestUV.x)) * (1.-smoothstep(.45,.502,RestUV.y));
float skin = max(face,palm) * smoothstep(1.3,1.9,Cloth.r/max(.001,Cloth.g));
float3 textile = lerp(Cloth,y*Pigment,weight * step(.5,Pattern));
textile *= 1.-.24*skin*smoothstep(.055,.269,y);
// A bite opening is fabric soaked through, not a patch of meat.
return lerp(textile,textile*float3(.2,.07,.06)+float3(.003,.0006,.0005),saturate(Opening*1.35));
""",description='Retain cloth folds and seams',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(color,weave,'Cloth')
        link(dye,weave,'Pigment')
        link(dye,weave,'Pattern','A')
        link(rest,weave,'RestUV')
        prior_xy=node('TextureCoordinate',-1550,-1810,coordinate_index=2)
        prior_z=node('TextureCoordinate',-1550,-1660,coordinate_index=3)
        opening=link(prior_z,node('ComponentMask',-807,-1220,r=False,g=True,b=False,a=False))
        link(opening,weave,'Opening')
        # Blood soaks into the cloth of a casualty. Vertex colour red
        # stores one minus the soak, so untouched garments stay white.
        # Custom data 4 carries how fresh that blood is (1 wet, 0 dried).
        pins=[]
        for key in ['Cloth','Stain','Fresh']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        soaked=node('Custom',-40,-700,inputs=pins,code="""
float soak=saturate(1.-Stain.r);
float wet=saturate(Fresh);
// Where the body has gone, skin the scan baked into the garment (a neck
// above the collar, a wrist in the cuff, chest in an open front) shows
// the dark lining instead. Boots and trousers are not skin-hued.
float luma=dot(Cloth,float3(.213,.715,.072));
float3 tone=Cloth/max(.002,luma);
float warm=tone.r/max(.001,tone.g);
float flesh=smoothstep(1.18,1.45,warm)*smoothstep(1.02,1.2,tone.g/max(.001,tone.b));
// The field jacket and walker scans wear a maroon undershirt. Laid flat
// and lit from above it read as raw meat, so it shows as lining too.
flesh=max(flesh,smoothstep(2.,3.,warm));
Cloth=lerp(Cloth,float3(.012,.011,.01)+.25*luma,flesh*saturate(1.-2.*Stain.g));
float3 blood=lerp(float3(.0045,.0018,.0013),float3(.0085,.0009,.0007),wet);
// Fibres take up the pigment: the garment keeps its own colour and weave,
// darkened and drawn towards maroon where it soaked. Only the heaviest
// patches go fully over to blood.
float3 stained=Cloth*lerp(float3(1.,1.,1.),float3(.34,.14,.12),smoothstep(0.,1.,soak));
return lerp(stained,blood,smoothstep(.7,1.,soak)*.5);
""",description='Blood soaked into cloth',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        wear_soak=node('VertexColor',-420,-820)
        wear_fresh=node('ScalarParameter',-420,-640,parameter_name='BloodFresh',default_value=1.,
            use_custom_primitive_data=True,primitive_data_index=4)
        link(weave,soaked,'Cloth')
        link(wear_soak,soaked,'Stain')
        link(wear_fresh,soaked,'Fresh')
        color=soaked
        # The previous position of a moving wrist is different from
        # the previous transform of the whole crowd member. Use the
        # same local motion that drove this frame's collision pose.
        args=[]
        for key in ['DeltaXY','DeltaZ']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            args.append(pin)
        velocity=node('Custom',-958,-1834,inputs=args,
            code='return TransformLocalVectorToPrevWorld(Parameters,float3(DeltaXY,DeltaZ.x));',
            description='Internal displacement since last pose',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(prior_xy,velocity,'DeltaXY')
        link(prior_z,velocity,'DeltaZ')
        switch=node('PreviousFrameSwitch',-416,-1661)
        link(node('Constant3Vector',-768,-1457,constant=u.LinearColor(0,0,0,0)),switch,'Current Frame')
        link(velocity,switch,'Previous Frame')
        prop(switch,'WORLD_POSITION_OFFSET')
    if name == 'Shopfront':
        # A continuous UV cut keeps the sign and skirting on each fractured pane.
        height=link(uv,node('ComponentMask',-800,1300,r=False,g=True,b=False,a=False))
        delta=link(op('Subtract',height,scalar('Center',.66,-825,1490),-600,1290),node('Abs',-415,1290))
        border=op('Subtract',delta,scalar('HalfHeight',.226,-435,1520),-215,1310)
        trim=link(op('Multiply',border,scalar('Edge',360,-200,1540),5,1280),node('Saturate',211,1280))
        # A pair of satin rules and a cut diamond in the original shop
        # coordinates. Each surviving panel retains its part of the mark.
        pin=u.CustomInput()
        pin.set_editor_property('input_name','FrontUV')
        from pathlib import Path
        satin=(Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())) / 'Tools' / 'ShopSatin.ush').read_text(encoding='utf-8')
        mark=node('Custom',-375,2190,inputs=[pin],description='Satin glass safety band',code=satin,
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT1)
        link(uv,mark,'FrontUV')
        frost=op('Multiply',mark,node('Constant',-144,2443,r=.71),64,2179)
        pane=op('Add',scalar('Opacity',.16,18,1760),node('Fresnel',25,1500),225,1510)
        prop(op('Max',trim,op('Max',pane,frost,419,1894),674,1350),'OPACITY')
        etched=op('LinearInterpolate',vector('Smoke',(.056,.085,.098,1),-105,1880),
            node('Constant3Vector',204,2358,constant=u.LinearColor(.68,.65,.56,1)),493,2074)
        link(frost,etched,'Alpha')
        image=op('LinearInterpolate',etched,color,724,1630)
        link(trim,image,'Alpha')
        color=image
    if name == 'Facade':
        # Mask each recess in the original facade coordinates. A cut keeps
        # its piece of a window and its roughness when the wall comes down.
        def xy(v,x,y):
            return link(v,node('ComponentMask',x,y,r=True,g=True,b=False,a=False))
        count=xy(vector('Bays',(6,3,0,0),-1750,1830),-1530,1810)
        repeat=op('Multiply',uv,count,-1290,1780)
        fraction=link(repeat,node('Frac',-1070,1780))
        centre=node('Constant2Vector',-1190,2010,r=.5,g=.5)
        half=xy(vector('Recess',(.16,.29,0,0),-1290,2250),-1090,2260)
        distance=link(op('Subtract',fraction,centre,-882,1780),node('Abs',-720,1780))
        signed=op('Subtract',half,distance,-503,1840)
        edge=op('Min',link(signed,node('ComponentMask',-300,1770,r=True,g=False,b=False,a=False)),link(signed,node('ComponentMask',-300,1990,r=False,g=True,b=False,a=False)),-95,1900)
        window=link(op('Multiply',edge,scalar('Bevel',68,-122,2230),125,1960),node('Saturate',294,1960))
        pane=op('Multiply',color,vector('PaneTint',(.69,.85,.96,1),127,2450),321,2300)
        color=op('LinearInterpolate',color,pane,560,2020)
        link(window,color,'Alpha')
        # Select a small subset of windows. Switch their lights off once
        # the supply is cut. Floor coordinates are shared across the bays.
        cell=link(repeat,node('Floor',-1070,2600))
        seed=op('DotProduct',cell,node('Constant2Vector',-1080,2810,r=1.742,g=4.816),-795,2640)
        # Adjacent towers share a material, but each lot has its own occupants.
        world=xy(node('WorldPosition',-1917,3356),-1685,3356)
        lot=link(op('Multiply',world,node('Constant2Vector',-1725,3649,r=1/2600,g=1/2600),-1432,3520),node('Floor',-1190,3461))
        block=op('DotProduct',lot,node('Constant2Vector',-1123,3712,r=.7859,g=.3584),-878,3448)
        phase=op('Add',op('Add',seed,block,-739,2686),scalar('LightPhase',0,-650,2890),-528,2640)
        shade=link(phase,node('Sine',-317,2640))
        lit=link(op('Multiply',op('Subtract',shade,scalar('Threshold',.84,-267,2860),-28,2660),scalar('Gain',8,62,2820),203,2690),node('Saturate',398,2700))
        glow=op('Multiply',op('Multiply',window,lit,641,2670),scalar('Occupancy',0,597,2960),824,2710)
        # Break up illuminated rectangles with half-drawn shades, mullions
        # and a warm to neutral range of lamps. Use the same UVs as the recess.
        vertical=link(fraction,node('ComponentMask',-897,4606,r=False,g=True,b=False,a=False))
        stripe=link(op('Multiply',vertical,scalar('Slats',27.,-701,4756),-660,4536),node('Sine',-435,4463))
        strip=op('Add',scalar('Sheer',.43,-264,4591),op('Multiply',stripe,scalar('Ripple',.24,-296,4690),-52,4612),116,4546)
        apartment=link(op('Multiply',phase,scalar('Mix',3.689,-811,4372),-549,4252),node('Frac',-314,4237))
        roll=op('Subtract',vertical,apartment,-95,3997)
        open_blind=link(op('Multiply',roll,scalar('Penumbra',18.,32,4113),181,4100),node('Saturate',373,4102))
        value=op('LinearInterpolate',strip,scalar('Bare',1.,327,4588),548,4402)
        link(open_blind,value,'Alpha')
        lamps=op('LinearInterpolate',vector('Practical',(.17,.067,.018,1),495,3150),vector('Arc',(.11,.141,.15,1),513,3318),712,3286)
        link(apartment,lamps,'Alpha')
        horizontal=link(distance,node('ComponentMask',-154,5130,r=True,g=False,b=False,a=False))
        mullion=link(op('Multiply',horizontal,scalar('Frame',50.,78,5264),233,5228),node('Saturate',416,5147))
        glow=op('Multiply',glow,op('Multiply',value,mullion,854,4038),991,3631)
        light=op('Multiply',op('Add',op('Multiply',color,scalar('Room',.34,406,3570),642,3676),lamps,891,3163),glow,1157,3000)
    map_uv=uv
    if name == 'Flesh':
        mat.set_editor_property('shading_model',u.MaterialShadingModel.MSM_SUBSURFACE)
        uv = node('TextureCoordinate',-1250,1320,coordinate_index=1)
        cut = link(uv,node('TextureSample',-1020,1200,texture=assets.load_asset(root+'cut')),'UVs')
        fibre = link(uv,node('TextureSample',-1020,1490,texture=assets.load_asset(root+'muscle')),'UVs')
        detail = link(fibre,node('ComponentMask',-770,1540,r=True,g=False,b=False,a=False))
        pigment = op('Multiply',color,op('Add',detail,scalar('Base',.36,-690,1560),-510,1530),-370,1360)
        wound = node('VertexColor',-790,1840)
        # The unbroken surface has a second fibre layer in anatomical coordinates.
        # Exposed tissue carries its own grain, scatter and wetness.
        intact = op('LinearInterpolate',pigment,fibre,-230,1600)
        link(scalar('Fibre',.24,-312,1920),intact,'Alpha')
        # Alpha is the fraction of mantle still covering an extruding
        # limb. The first ring carries the same UV, tangent, grain and
        # injury values as the wound edge. Tendon shows below this layer.
        exposed = op('Multiply',fibre,vector('TendonDye',(.53,.295,.285,1),-633,5650),-360,5620)
        # The same fine layer crosses the entire insertion. Let the
        # pale strands separate in thin, torn sheets between the main
        # longitudinal bundles. The low-frequency sheath follows the
        # moving skin coordinates, including when a wrist folds back.
        fibres_uv=op('Multiply',uv,node('Constant2Vector',-1742,6501,r=.57,g=.313),-1489,6302)
        strands=link(fibres_uv,node('TextureSample',-1273,6282,texture=assets.load_asset(root+'cords')),'UVs')
        band=link(strands,node('ComponentMask',-1048,6384,r=False,g=True,b=False,a=False))
        bands=op('Subtract',band,scalar('SheathCut',.182,-1180,6650),-917,6500)
        sheath=link(op('Multiply',bands,scalar('SheathGain',2.45,-960,6890),-706,6640),node('Saturate',-522,6553))
        mineral=op('Multiply',strands,vector('FasciaTint',(.52,.294,.206,1),-641,7001),-314,6551)
        exposed=op('LinearInterpolate',exposed,mineral,-176,6358)
        link(op('Multiply',sheath,scalar('Sheath',.46,-291,6888),-61,6801),exposed,'Alpha')
        intact = op('LinearInterpolate',exposed,intact,-94,5630)
        link(wound,intact,'Alpha','A')
        # Break up broad highlights with smaller strands on both sides
        # of the join, without painting over bruises or open cuts.
        fine_uv=op('Multiply',uv,node('Constant2Vector',-1772,7444,r=2.133,g=1.316),-1543,7255)
        fine=link(fine_uv,node('TextureSample',-1263,7391,texture=assets.load_asset(root+'muscle')),'UVs')
        coarse=link(fine,node('ComponentMask',-1075,7585,r=True,g=False,b=False,a=False))
        mottling=op('Add',scalar('Ground',.68,-972,7762),op('Multiply',coarse,scalar('Striae',.85,-876,7460),-682,7438),-507,7421)
        intact=op('Multiply',intact,mottling,124,6037)
        # UV3.x is the fractional thickness lost to local surface draw.
        # The second set of fine fibres comes through in taut patches.
        # Leave bruising, open wounds and the wet surface above this layer.
        draw_uv=node('TextureCoordinate',-1772,9613,coordinate_index=3)
        draw=link(draw_uv,node('ComponentMask',-1532,9613,r=True,g=False,b=False,a=False))
        draw=link(draw,node('Saturate',-1313,9613))
        taut=op('Multiply',draw,draw,-1132,9613)
        show=op('Multiply',taut,scalar('DrawTint',.49,-1132,9843),-895,9613)
        # The second layer shows through thinning skin. Its fibres
        # carry the creature's pigment, just like the surface above.
        undercoat=op('Multiply',fine,tint,-894,9360)
        drawn=op('LinearInterpolate',intact,undercoat,-632,9514)
        link(show,drawn,'Alpha')
        intact=drawn
        bruise = op('LinearInterpolate',op('Multiply',intact,vector('Contusion',(.46,.13,.24,1),-70,4230),135,4210),intact,370,4150)
        link(wound,bruise,'Alpha','B')
        membrane=link(uv,node('TextureSample',-425,4530,texture=assets.load_asset(root+'fascia')),'UVs')
        rim=op('LinearInterpolate',membrane,bruise,573,4410)
        link(wound,rim,'Alpha','G')
        color = op('LinearInterpolate',cut,rim,805,4120)
        link(wound,color,'Alpha','R')
        # UV2 follows the same vertex through immersion and drainage.
        # Its zero default keeps dry skin and detached cuts unchanged.
        film_uv=node('TextureCoordinate',-1050,8710,coordinate_index=2)
        film=link(film_uv,node('ComponentMask',-832,8700,r=True,g=False,b=False,a=False))
        film=link(film,node('Saturate',-638,8700))
        # The signed residue travels with the skin. Break up the edge
        # along its moving fibres and let the wound bed show through.
        pins=[]
        for key in ('Deposit','Muscle','StriaeMask','Fascia','Intact','HideUV'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        crust=node('Custom',492,8022,inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,
            description='Dried blood, street grime and mortar',code="""
            float grain=saturate(.38*Muscle+.86*StriaeMask+.48*Fascia);
            float broken=saturate(.22+1.23*grain);
            float amount=abs(Deposit.y);
            float coverage=smoothstep(.02,.31,amount*broken)*(.52+.47*Intact);
            // Anchor uneven patches in the same skin coordinates as the
            // muscle grain. Keep wet seams in the troughs of the fibres.
            float2 p=HideUV*float2(6.7,4.2)+float2(Fascia,StriaeMask)*.43;
            float2 f=frac(p);
            f=f*f*(3.-2.*f);
            float4 corners=dot(floor(p),float2(17.,113.))+float4(0.,17.,113.,130.);
            float4 cells=frac(sin(corners)*21341.7);
            float patchiness=lerp(lerp(cells.x,cells.y,f.x),lerp(cells.z,cells.w,f.x),f.y);
            float ridges=saturate(.89*grain+.72*patchiness-.24);
            float dust=smoothstep(.24,.57,amount+.36*(ridges-.5));
            // Powder catches on raised fibres first. Even a heavy coat
            // leaves the wet channels transmitting the underlying red.
            // Blood retains its own full coverage and drying curve.
            if(Deposit.y>0.) {
                float depositLoad=smoothstep(.025,.76,amount*broken);
                float peaks=smoothstep(.29,.91,ridges);
                float wet=saturate(Deposit.x);
                coverage=depositLoad*lerp(.065,.55,peaks)*(.38+.62*Intact)*(1.-.56*wet);
            }
            float3 powder=lerp(float3(.061,.039,.022),float3(.127,.094,.072)*(.63+.62*patchiness),dust);
            float3 clot=float3(.059,.004,.002)*(.35+grain);
            return float4(Deposit.y<0. ? clot : powder*(.58+.76*grain),coverage);
        """)
        link(film_uv,crust,'Deposit')
        link(uv,crust,'HideUV')
        link(detail,crust,'Muscle')
        link(coarse,crust,'StriaeMask')
        link(band,crust,'Fascia')
        link(wound,crust,'Intact','R')
        residue=link(crust,node('ComponentMask',792,7941,r=True,g=True,b=True,a=False))
        coverage=link(crust,node('ComponentMask',792,8195,r=False,g=False,b=False,a=True))
        color=op('LinearInterpolate',color,residue,1079,7861)
        link(coverage,color,'Alpha')
        # Separate the tissue's reflection from the light transmitted
        # through it. The thin film already narrows its own highlight.
        shine=scalar('SkinSpecular',.31,-540,8490)
        interface=op('LinearInterpolate',shine,op('Multiply',shine,scalar('FilmRatio',.82,-534,8290),-295,8340),-44,8545)
        link(film,interface,'Alpha')
        prop(interface,'SPECULAR')
        soaked=op('Multiply',color,scalar('FilmTransmission',.84,766,4646),990,4480)
        color=op('LinearInterpolate',color,soaked,1181,4240)
        link(film,color,'Alpha')
        # A mineral deposit sits above the tissue and blocks its red
        # transmission. A clean patch still uses the original scattering.
        uncoated=link(coverage,node('OneMinus',1459,8180))
        tissue=op('Multiply',color,vector('Scatter',(.78,.28,.18,1),-70,1670),170,1500)
        prop(op('Multiply',tissue,uncoated,441,1500),'SUBSURFACE_COLOR')
        prop(scalar('Density',.78,260,1750),'OPACITY')
        t = op('Multiply',node('Time',-900,2170),scalar('Beat',.86,-900,2340),-660,2100)
        phase = link(uv,node('ComponentMask',-700,2490,r=False,g=True,b=False,a=False))
        wave = link(op('Add',t,phase,-475,2210),node('Sine',-260,2230))
        ripple = op('Multiply',wave,scalar('Amplitude',.38,-190,2390),20,2210)
        prop(op('Multiply',node('VertexNormalWS',-65,2030),ripple,195,2110),'WORLD_POSITION_OFFSET')
    if name=='CoachPaint':
        # Reconstruct the heat front in rest coordinates of the original
        # bodywork. A moving or crushed car must carry the same burn scar.
        plane=node('TextureCoordinate',-2038,5480,coordinate_index=2)
        rest=node('TextureCoordinate',-2038,5801,coordinate_index=3)
        abrasion=link(rest,node('ComponentMask',-1518,6216,r=False,g=True,b=False,a=False))
        sockets=[]
        for key in ('Bay','Wear'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            sockets.append(pin)
        falloff=node('Custom',-1518,6003,inputs=sockets,code="""
            // Hot gases spread beneath the bonnet, vent at the seams
            // and leave a cooler lip below the radiator.
            float3 pos=float3(Bay,Wear.x);
            float lift=smoothstep(-14.,13.,pos.z);
            float3 hot=pos-float3(-6.,-16.*lift,12.);
            hot.y+=11.*sin(pos.x*.069)+8.*sin(pos.z*.11);
            float reach=length(hot/float3(52.+lift*24.,39.+lift*15.,42.));
            // Paint blisters faster along cracked and raised ridges.
            // A cold crescent survives at the front of the bonnet.
            float fold=cos(.105*pos.y+sin(.27*pos.x))*.46+
                       sin(.129*pos.x-.19*pos.y)*.33+sin(.41*pos.y+.09*pos.z)*.21;
            float seal=smoothstep(18.,51.,pos.x+.21*pos.y)*.44;
            float exhaust=length((pos-float3(-49.,-27.,28.))/float3(73.,29.,61.));
            reach=min(reach,.39+exhaust);
            float pigment=sin(dot(pos,float3(.14,.059,.16)))*
                           cos(dot(pos,float3(.06,.17,-.12)));
            float wash=.38*(1.-lift)+.14*sin(.17*pos.y+pos.z*.08);
            return max(.04,reach+wash+.29*pigment+.24*fold+seal-.22*Wear.y);
        """,output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,description='Spread from engine in body coordinates')
        link(plane,falloff,'Bay')
        link(rest,falloff,'Wear')
        char_uv=op('Multiply',uv,node('Constant',-2154,5660,r=9.7),-1810,5508)
        pattern=link(char_uv,node('TextureSample',-1525,5440,texture=assets.load_asset(root+'whitecaps')),'UVs')
        pores=link(pattern,node('ComponentMask',-1162,5535,r=True,g=False,b=False,a=False))
        boundary=op('Subtract',scalar('Scorch',0.,-1434,6387),falloff,-917,6237)
        grain=op('Multiply',pores,node('Constant',-928,5471,r=.442),-710,5560)
        ash=link(op('Multiply',op('Subtract',boundary,grain,-556,5998),node('Constant',-501,6160,r=2.95),-201,5979),node('Saturate',64,6005))
        scuff=link(op('Multiply',abrasion,pores,-584,6558),node('Saturate',-323,6558))
        bare=op('LinearInterpolate',color,vector('BareMetal',(.079,.069,.061,1),-441,6891),14,6640)
        link(scuff,bare,'Alpha')
        # The grille and seams remain legible under soot. High-frequency
        # freckles break the heat front into scorched and blistered paint.
        carbon=op('Multiply',bare,vector('Soot',(.072,.067,.058,1),-70,6970),253,6840)
        residue=op('Multiply',pores,vector('Char',(.026,.021,.017,1),11,7140),249,7165)
        # The lacquer yellows beside the charred area. Carry the
        # body-space boundary through every opaque panel.
        sear=link(op('Multiply',boundary,node('Constant',-280,6735,r=2.73),-115,6951),node('Saturate',148,6981))
        toasted=op('LinearInterpolate',bare,op('Multiply',bare,vector('Oxide',(.58,.32,.19,1),12,7503),266,7404),508,7452)
        link(sear,toasted,'Alpha')
        color=op('LinearInterpolate',toasted,op('Add',carbon,residue,473,7008),722,6895)
        link(ash,color,'Alpha')
    if name=='Facade':
        # The fracture mesh carries the local chip depth and the
        # crushed fraction of each brick in its second UV set.
        def wear_inputs(*keys):
            pins=[]
            for key in keys:
                pin=u.CustomInput()
                pin.set_editor_property('input_name',key)
                pins.append(pin)
            return pins
        # The scanned elevations contain a blue sky or a white skyline
        # inside each recess. Suppress those baked reflections in diffuse
        # light only. The room lights above still use the original scan.
        # The shade travels with the bay through cuts and loose motion.
        backing=node('Custom',-118,3913,inputs=wear_inputs('Photograph','BaySeed','RowV','Slats'),
            code="""
            float y=dot(Photograph,float3(.2126,.7152,.0722));
            float sky=saturate(4.*y+6.*(Photograph.b-Photograph.r));
            float3 room=lerp(Photograph,y.xxx,.82*sky)/(1.+8.*y*sky);
            float drop=frac(BaySeed*3.689+.217);
            float drawn=saturate((drop-RowV)*18.);
            float3 shade=float3(.052,.047,.039)*(.63+.65*Slats);
            return lerp(room,.28*room+shade,.68*drawn);
        """,description='Daylight behind the glass',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(color,backing,'Photograph')
        link(seed,backing,'BaySeed')
        link(vertical,backing,'RowV')
        link(strip,backing,'Slats')
        color=op('LinearInterpolate',color,backing,118,4020)
        link(window,color,'Alpha')
        scars=node('TextureCoordinate',-2110,4020,coordinate_index=1)
        sand_uv=op('Multiply',uv,node('Constant2Vector',-2090,4407,r=19.3,g=11.6),-1780,4327)
        sand=link(sand_uv,node('TextureSample',-1580,4300,texture=assets.load_asset(root+'ph_brickgrit')),'UVs')
        erosion=node('Custom',-945,4120,inputs=wear_inputs('Chip','Grain'),code="""
            float g=dot(Grain,float3(.46,.41,.13));
            float loss=saturate((.27+1.86*g)*Chip.x+.61*Chip.y);
            float powder=saturate(Chip.y*(.67+2.6*g));
            return float3(loss,powder,powder*.16+loss*.21);
        """,description='Loose dust along chipped clay',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(scars,erosion,'Chip')
        link(sand,erosion,'Grain')
        worn=node('Custom',-244,4300,inputs=wear_inputs('Scan','Grain','Wear'),code="""
            float3 bed=lerp(Scan*.46,(.101+Grain*.63)*float3(.987,.783,.611),Wear.y);
            return lerp(Scan,bed,Wear.x);
        """,description='Mortar residue and broken glaze',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(color,worn,'Scan')
        link(sand,worn,'Grain')
        color=link(erosion,worn,'Wear')
    if name=='StreetTimber':
        # The cut planes on the stock cylinder are at local Z = +/-50.
        # Taper the sheen down the barrel over one physical radius.
        pins=[]
        for key in ('At','Film','MinusGrain','PlusGrain','Slope','MinusWaterline','PlusWaterline'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        end_wet=node('Custom',-435,-1078,inputs=pins,code="""
            float endSide = step(0.,At.z);
            float film = lerp(Film.x,Film.y,endSide);
            float3 grain = lerp(MinusGrain,PlusGrain,endSide);
            float soaked = saturate(grain.x+dot(grain.yz,At.xy*.02));
            float rim = 1.-smoothstep(0.,max(.001,Film.z),1.-abs(At.z)*.02);
            float2 balance = lerp(Slope.xy,Slope.zw,endSide);
            float gloss = film+dot(balance,At.xy*.02);
            float4 boundary = lerp(MinusWaterline,PlusWaterline,endSide);
            float depthAtCut = dot(boundary.xy,At.xy*.02)+boundary.z;
            float edgeWidth = max(1.,.5*fwidth(depthAtCut));
            float a = boundary.w;
            if (rim >= 1. && a > 0. && a < 1.) {
                // Distribute the existing mean between the exposed segment
                // and the submerged segment. Retain the directional runoff,
                // removing its mean on each side of the waterline.
                float2 share = float2(1.-a,a);
                float2 layer = saturate(float2(film-a,film)/share);
                float invSlope = rsqrt(max(1.e-10,dot(boundary.xy,boundary.xy)));
                float offset = boundary.z*invSlope;
                float chord = sqrt(saturate(1.-offset*offset));
                float moment = (2./(3.*3.14159265))*chord*chord*chord*dot(balance,boundary.xy)*invSlope;
                float2 bias = float2(-moment,moment)/share;
                float2 scale = saturate(min(layer,1.-layer)/max(1.e-6,length(balance)+abs(bias)));
                float2 sheen = layer+scale*(dot(balance,At.xy*.02)-bias);
                float covered = smoothstep(-edgeWidth,edgeWidth,depthAtCut);
                film = lerp(layer.x,layer.y,covered);
                gloss = lerp(sheen.x,sheen.y,covered);
            }
            return saturate(float2(gloss,max(film,soaked))*rim);
        """,description='Free water and absorbed moisture on the two cuts',output_type=u.CustomMaterialOutputType.CMOT_FLOAT2)
        link(node('LocalPosition',-915,-1068),end_wet,'At')
        link(vector('CutFilm',(0.,0.,0.,0.),-915,-909),end_wet,'Film')
        slope=vector('CutSlope',(0.,0.,0.,0.),-1230,-716)
        both=link(slope,node('AppendVector',-900,-716),'A')
        link(slope,both,'B','A')
        link(both,end_wet,'Slope')
        for index,key in enumerate(('MinusGrain','PlusGrain')):
            link(vector(key,(0.,0.,0.,0.),-915,-1418+index*175),end_wet,key)
        for index,key in enumerate(('MinusWaterline','PlusWaterline')):
            level=vector(key,(0.,0.,0.,0.),-1230,-1760+index*175)
            plane=link(level,node('AppendVector',-915,-1760+index*175),'A')
            link(level,plane,'B','A')
            link(plane,end_wet,key)
        cut=link(end_wet,node('ComponentMask',-214,-1127,r=True,g=False,b=False,a=False))
        absorption=link(end_wet,node('ComponentMask',-214,-955,r=False,g=True,b=False,a=False))
        dark=op('Multiply',color,scalar('CutAbsorption',.55,-288,-806),-125,-700)
        color=op('LinearInterpolate',color,dark,82,-633)
        link(absorption,color,'Alpha')
    if name == 'StreetMeal':
        # The same moving skin carries the plucked and feathered atlases.
        # The bite starts at the loaded edge. Its release spring draws
        # the boundary across the cut in the original material frame.
        down=link(node('TextureCoordinate',-1430,1900,coordinate_index=2),
                  node('TextureSample',-1190,1900,texture=assets.load_asset(root+'bird')),'UVs')
        depth=node('TextureCoordinate',-1450,2180,coordinate_index=3)
        opening=link(depth,node('ComponentMask',-1250,2180,r=True,g=False,b=False,a=False))
        hold=link(depth,node('ComponentMask',-1250,2370,r=False,g=True,b=False,a=False))
        rim=op('Add',opening,hold,-975,2190)
        cover=node('SmoothStep',-750,2190)
        link(node('Constant',-975,2410,r=1.14),cover,'Min')
        link(node('Constant',-975,2530,r=1.32),cover,'Max')
        link(rim,cover,'Value')
        color=op('LinearInterpolate',color,down,-280,-300)
        link(cover,color,'Alpha')
    prop(color,'BASE_COLOR')
    if name!='Facade':
        glow=scalar('Glow',0,-470,-560)
        if name=='CoachPaint':
            pins=[]
            for key in ('AtlasUV','Finish','CabStop','CoachStop'):
                pin=u.CustomInput()
                pin.set_editor_property('input_name',key)
                pins.append(pin)
            # The red inserts occupy the rear photograph of each 1536 by
            # 1280 atlas. Preserve their ribs, weathering and deformation.
            stop=node('Custom',-35,-977,inputs=pins,code="""
                [branch] if (CabStop+CoachStop<=0.) return 0.;
                float2 px=AtlasUV*float2(1536.,1280.);
                // Two hot spots beneath each wide cab lens and two
                // circular sealed lamps on each side of the bus door.
                float crossLens=min(abs(abs(px.x-307.)-257.),abs(abs(px.x-315.)-189.));
                float2 cab=float2(crossLens,px.y-1007.)/float2(22.,45.);
                float2 bus=float2(abs(abs(px.x-315.)-219.5)-25.5,px.y-1026.)/float2(16.,21.);
                float red=saturate((Finish.r-max(Finish.g,Finish.b))*16.);
                return red*(CabStop*8.*(1.-smoothstep(.04,1.,dot(cab,cab)))+
                            CoachStop*13.*(1.-smoothstep(.28,1.,dot(bus,bus))));
            """,description='Rear stop lamps inside the scanned red glass',output_type=u.CustomMaterialOutputType.CMOT_FLOAT1)
            link(texcoord,stop,'AtlasUV')
            link(color,stop,'Finish')
            link(scalar('CabStop',0,-449,-1114),stop,'CabStop')
            link(scalar('CoachStop',0,-449,-1262),stop,'CoachStop')
            glow=op('Add',glow,stop,228,-675)
        light=op('Multiply',color,glow,-180,-470)
    prop(light,'EMISSIVE_COLOR')
    if name == 'Flesh':
        uv=map_uv
    normal = link(uv,node('TextureSampleParameter2D',-850,170,parameter_name='Grain',texture=assets.load_asset(root+'brick_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
    n = op('Multiply',normal,vector('Detail',(1,1,1,1),-840,450),-520,200)
    if name == 'Flesh':
        grain_uv=node('TextureCoordinate',-1320,5120,coordinate_index=1)
        relief=link(grain_uv,node('TextureSample',-860,3340,texture=assets.load_asset(root+'cut_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
        anatomy=link(grain_uv,node('TextureSample',-1020,5110,texture=assets.load_asset(root+'muscle_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
        # Wound R covers a cut, A covers the tendon. Only the intact
        # scan uses the tangent frame supplied by UV0.
        cover=link(wound,node('Multiply',-590,3170),'A','R')
        link(wound,cover,'B','A')
        scan_n=op('Multiply',n,cover,-336,3326)
        uncovered=link(wound,node('OneMinus',-1355,5550),'','A')
        n=op('Multiply',anatomy,uncovered,-1060,5870)
        fibres=op('Multiply',anatomy,vector('Folds',(.39,.39,0.,1),-967,5470),-775,5050)
        # UV3.y is the fraction of this patch's rest area taken up
        # by a fold. The slope steepens across the bunching fibres.
        # Leave the pore scale, cuts and the wet surface intact.
        gather=link(draw_uv,node('ComponentMask',-1532,10053,r=False,g=True,b=False,a=False))
        pleat=op('Multiply',gather,scalar('FoldGain',1.5,-1312,10214),-1100,10053)
        slope=op('Add',node('Constant',-913,10358,r=1.),pleat,-737,10053)
        n=op('Add',n,op('Multiply',fibres,slope,-622,5534),-578,5020)
        pores=link(fine_uv,node('TextureSample',-1111,8185,texture=assets.load_asset(root+'muscle_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
        n=op('Add',n,op('Multiply',pores,vector('TissueRelief',(.53,.53,0.,1),-1097,8500),-870,8025),-448,5132)
        # Tight cross-fibres keep a large flank from turning into one
        # broad highlight. Reuse the muscle normal in its own frame.
        micro_uv=op('Multiply',grain_uv,node('Constant2Vector',-1772,10700,r=8.7,g=5.1),-1543,10700)
        micro=link(micro_uv,node('TextureSample',-1273,10700,texture=assets.load_asset(root+'muscle_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
        scale_n=op('Multiply',micro,vector('MicroRelief',(.62,.62,0.,1.),-1290,11020),-990,10700)
        n=op('Add',n,scale_n,-660,10700)
        layer=op('LinearInterpolate',relief,n,-300,3240)
        link(wound,layer,'Alpha','R')
        # All muscle octaves and the cut use the same anatomical axes.
        # Recover dP/du at constant v, in the actual scan tangent plane.
        # Its sign and the handedness both survive a reversed screen axis.
        pins=[]
        for key in ('BundleUV','Ridge'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        aligned=node('Custom',-60,3260,inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            description='Anatomical normal in the scan tangent frame',code="""
            float3 p=GetTranslatedWorldPosition(Parameters);
            float2 x=mul(Parameters.TangentToWorld,ddx(p)).xy;
            float2 y=mul(Parameters.TangentToWorld,ddy(p)).xy;
            float2 a=ddx(BundleUV), b=ddy(BundleUV);
            float orientation=sign(a.x*b.y-a.y*b.x);
            float hand=orientation*sign(x.x*y.y-x.y*y.x);
            float2 axis=x*b.y-y*a.y;
            float square=dot(axis,axis);
            if (hand==0. || square<1.e-20) return Ridge;
            float2 u=axis*(orientation*rsqrt(max(square,1.e-20)));
            float2 v=hand*float2(-u.y,u.x);
            return float3(Ridge.x*u+Ridge.y*v,Ridge.z);
        """)
        link(grain_uv,aligned,'BundleUV')
        link(layer,aligned,'Ridge')
        n=op('Add',scan_n,aligned,176,3270)
    if name=='Facade':
        # Each light bows between its own seals. Differentiate a shallow
        # plate in the original bay coordinates so the highlights survive
        # cutting a wall. The two lights stop at the physical steel rail.
        rail=vector('RailPixels',(0,0,0,0),-1910,5610)
        lens=node('Custom',-1250,5600,inputs=wear_inputs('BayUV','BayCell','ExtentUV','RailY',
            'HalfRail','BaySeed','Deposit','BowCm'),code="""
            float floorId=fmod(max(0.,BayCell.y),3.);
            float rail=(floorId<.5?RailY.x:floorId<1.5?RailY.y:RailY.z)/256.;
            float lower=step(rail,BayUV.y);
            float top=lerp(.5-ExtentUV.y,rail+HalfRail/256.,lower);
            float bottom=lerp(rail-HalfRail/256.,.5+ExtentUV.y,lower);
            float2 span=max(float2(.01,.01),float2(ExtentUV.x,.5*(bottom-top)));
            float2 delta=BayUV-float2(.5,.5*(top+bottom));
            float2 q=clamp(delta/span,-1.,1.);
            // Peak displacement in cm, in a roughly 2.75 x 3.12 m bay.
            float bend=BowCm*(frac(BaySeed*7.721+lower*.547)-.5)*2.;
            float2 slope=2.*bend*q*(1.-q.yx*q.yx)/(float2(275.,312.)*span);
            float2 gap=(span-abs(delta))*float2(275.,312.);
            float edge=min(gap.x,gap.y);
            float grit=saturate(dot(Deposit,float3(.46,.41,.13))*4.);
            float smear=saturate(1.-edge/(3.+6.*grit))*(.04+.17*grit);
            float clear=saturate(edge*.65);
            // XY changes the reflected direction, Z adds seal grime or
            // the roughness of painted steel on the meeting rail itself.
            return float3(slope*clear,lerp(.41,smear,clear))*step(.01,HalfRail);
        """,description='Glazing between seals',output_type=u.CustomMaterialOutputType.CMOT_FLOAT3)
        link(fraction,lens,'BayUV')
        link(cell,lens,'BayCell')
        link(half,lens,'ExtentUV')
        link(rail,lens,'RailY')
        link(rail,lens,'HalfRail','A')
        link(seed,lens,'BaySeed')
        link(sand,lens,'Deposit')
        link(scalar('PaneBowCm',.22,-1870,5900),lens,'BowCm')
        face=op('AppendVector',xy(lens,-1110,6110),node('Constant',-1110,6260,r=1.),-873,6110)
        n=op('LinearInterpolate',n,face,-488,347)
        link(window,n,'Alpha')
    if name == 'StreetMeal':
        feather_normal=link(node('TextureCoordinate',-1190,2740,coordinate_index=2),
            node('TextureSample',-960,2740,texture=assets.load_asset(root+'grit_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
        quiet=op('Multiply',feather_normal,node('Constant3Vector',-850,3020,constant=u.LinearColor(.13,.13,1.,1.)),-520,2730)
        n=op('LinearInterpolate',n,quiet,-310,2680)
        link(cover,n,'Alpha')
    prop(link(n,node('Normalize',-320,200)),'NORMAL')
    metal=scalar('Metal',0,-260,-90)
    if name=='StreetWear':
        garment=link(uv,node('TextureSampleParameter2D',-1140,2140,parameter_name='SurfaceMap',
            texture=assets.load_asset(root+'fieldjacket_rm'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR),'UVs')
        response=scalar('MapWeight',0,-595,2490)
        trim=link(garment,node('ComponentMask',-826,2280,r=False,g=False,b=True,a=False))
        metal=op('LinearInterpolate',metal,trim,-347,2255)
        link(response,metal,'Alpha')
    prop(metal,'METALLIC')
    puddle = link(uv,node('TextureSample',-820,780,texture=assets.load_asset(root+'whitecaps')),'UVs')
    mask = link(puddle,node('ComponentMask',-540,780,r=False,g=True,b=False,a=False))
    if name in ('Surface','StreetWalk','StreetMeal','StreetTimber','StreetLeaves'):
        # Break up the repeated painted-road noise and soften dry transitions.
        drift=op('Multiply',uv,node('Constant2Vector',-1610,3460,r=.173,g=.281),-1390,3460)
        rain_mask=link(drift,node('TextureSample',-1070,3640,texture=assets.load_asset(root+'whitecaps')),'UVs')
        blue=link(rain_mask,node('ComponentMask',-866,3610,r=False,g=False,b=True,a=False))
        mask=op('Multiply',mask,op('Add',blue,scalar('DryFloor',.46,-717,3860),-468,3630),-250,3450)
    wet = op('Multiply',mask,scalar('Wet',0,-540,960),-350,800)
    rough = op('Subtract',scalar('Rough',0.55,-370,570),wet,-150,590)
    if name == 'Flesh':
        maps=link(map_uv,node('TextureSampleParameter2D',-875,2830,parameter_name='SurfaceMap',texture=assets.load_asset(root+'brute_rm'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR),'UVs')
        pore=link(maps,node('ComponentMask',-618,2830,r=False,g=True,b=False,a=False))
        rough=op('LinearInterpolate',rough,pore,-177,2800)
        link(scalar('MapWeight',0,-485,2980),rough,'Alpha')
        clear=op('LinearInterpolate',scalar('TendonRough',.172,-855,6100),scalar('SheathRough',.298,-818,6280),-501,6165)
        link(sheath,clear,'Alpha')
        rough=op('LinearInterpolate',clear,rough,-633,5970)
        link(wound,rough,'Alpha','A')
        skin=op('Add',rough,op('Multiply',detail,scalar('FibrousRoughness',.21,-790,3700),-500,3600),-200,3590)
        # Stretch smooths the exposed surface even in dry air.
        polish=op('Multiply',taut,scalar('DrawGloss',.32,-1112,10215),-894,10153)
        skin=op('Multiply',skin,link(polish,node('OneMinus',-678,10153)),-426,10153)
        rough=op('LinearInterpolate',scalar('FreshCut',.24,-230,3900),skin,0,3780)
        link(wound,rough,'Alpha','R')
        rough=op('LinearInterpolate',rough,scalar('CrustRoughness',.87,1172,8560),1440,8470)
        link(coverage,rough,'Alpha')
        # The water fills small pores. Preserve the underlying normals,
        # the grain in the highlight and already glossy fresh cuts.
        veil=op('Add',scalar('FilmRoughness',.128,-527,9000),
                op('Multiply',coarse,scalar('FilmPores',.096,-836,9257),-569,9217),-288,9045)
        glaze=op('Min',rough,veil,-45,9056)
        rough=op('LinearInterpolate',rough,glaze,180,8872)
        link(film,rough,'Alpha')
    if name=='Facade':
        lip=link(lens,node('ComponentMask',394,5830,r=False,g=False,b=True,a=False))
        sheet=op('Add',scalar('GlassRoughness',.108,721,3570),lip,806,5700)
        rough=op('LinearInterpolate',rough,sheet,996,3420)
        link(window,rough,'Alpha')
        dust=link(erosion,node('ComponentMask',624,3978,r=False,g=False,b=True,a=False))
        rough=link(op('Add',rough,dust,1173,3909),node('Saturate',1387,3909))
    if name=='StreetWear':
        # The snap fasteners, skin, hair and dry cloth share an atlas,
        # but their highlights have different sizes and intensities.
        weave_rough=link(garment,node('ComponentMask',-807,1970,r=False,g=True,b=False,a=False))
        fabric=op('Max',weave_rough,scalar('MinimumRoughness',.26,-612,1760),-437,1950)
        rough=op('LinearInterpolate',rough,fabric,-126,1730)
        link(response,rough,'Alpha')
        # Wet blood glazes the weave. It dries to a stiff matte crust.
        pins=[]
        for key in ['Base','Stain','Fresh']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        glaze=node('Custom',140,1730,inputs=pins,code="""
float soak=saturate(1.-Stain.r);
return lerp(Base,lerp(.74,.2,saturate(Fresh)),smoothstep(.1,.7,soak));
""",description='Wet or crusted blood on cloth',output_type=u.CustomMaterialOutputType.CMOT_FLOAT1)
        link(rough,glaze,'Base')
        link(wear_soak,glaze,'Stain')
        link(wear_fresh,glaze,'Fresh')
        rough=glaze
    if name=='CoachPaint':
        rough=op('LinearInterpolate',rough,scalar('AshRoughness',.88,464,7286),742,7391)
        link(ash,rough,'Alpha')
    if name=='StreetTimber':
        glazed=op('Min',rough,scalar('CutRoughness',.094,-239,707),44,700)
        rough=op('LinearInterpolate',rough,glazed,286,577)
        link(cut,rough,'Alpha')
    if name == 'StreetMeal':
        rough=op('LinearInterpolate',rough,node('Constant',-465,3180,r=.47),-219,3170)
        link(cover,rough,'Alpha')
    if name == 'Shopfront':
        rough=op('Max',rough,op('Multiply',frost,node('Constant',185,2590,r=.81),396,2427),723,2264)
    prop(rough,'ROUGHNESS')
    if name == 'Canopy':
        prop(albedo,'OPACITY_MASK','A')
    if name == 'StreetLeaves':
        # Thin only blades between the lens and either tracked body.
        # Overlapping cones share one stable world-space dither.
        pins=[]
        for key in ['At','Eye','Subject','Span','LockAt','LockSpan','LockWeight']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        clear=node('Custom',-74,4882,inputs=pins,code="""
struct LeafCone {
    float coverage(float3 p, float3 sight, float width) {
        if (width < 1.) return 0.;
        float t = dot(p,sight)/max(1.,dot(sight,sight));
        if (t <= 0. || t > 1.1) return 0.;
        float a = length(p-sight*t)/max(12.,t*width);
        float limit = 1.-smoothstep(.91,1.08,t);
        return (1.-smoothstep(.86,1.72,a))*limit;
    }
};
LeafCone cone;
float3 p = At - Eye;
float occlusion = cone.coverage(p,Subject-Eye,Span);
if (LockWeight > 0.) occlusion = max(occlusion,LockWeight*cone.coverage(p,LockAt-Eye,LockSpan));
if (occlusion <= 0.) return 1.;
float3 cell = frac(floor(At*.136)*float3(.1031,.1030,.0973));
cell+=dot(cell,cell.yxz+33.33);
float rim = frac((cell.x+cell.y)*cell.z);
return step(occlusion, rim);
        """,output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,description='Near foliage camera clearance')
        link(node('WorldPosition',-510,4690),clear,'At')
        link(node('CameraPositionWS',-510,4860),clear,'Eye')
        link(vector('Subject',(0,0,0,0),-510,5030),clear,'Subject')
        link(scalar('Span',0,-510,5210),clear,'Span')
        target=vector('LockBody',(0,0,0,0),-510,5380)
        link(target,clear,'LockAt')
        link(target,clear,'LockSpan','A')
        link(scalar('LockWeight',0,-510,5580),clear,'LockWeight')
        prop(clear,'OPACITY_MASK')
    edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    if name in ('Surface', 'StreetWalk', 'StreetTimber', 'Facade', 'StreetLeaves'): edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
    if name=='StreetWalk':
        prop(ground_light(),'AMBIENT_OCCLUSION')
    edit.recompile_material(mat)
    assets.save_loaded_asset(mat,False)
# Poly Haven scans retain albedo, normal, occlusion, roughness and metal.
# The built environment and translucent leaves have different shading models.
def rain_depth():
    # Keep depressions continuous across decks and paint. The green channel
    # stores band-limited height in sRGB. Decode it to approximate elevation
    # before combining the long drainage slope and smaller wheel ruts.
    world=link(node('WorldPosition',-3360,1490),node('ComponentMask',-3130,1490,r=True,g=True,b=False,a=False))
    def bed(x,y,at):
        coord=op('Multiply',world,node('Constant2Vector',-3070,at+216,r=x,g=y),-2810,at)
        tex=link(coord,node('TextureSample',-2550,at,texture=assets.load_asset(root+'whitecaps')),'UVs')
        green=link(tex,node('ComponentMask',-2320,at,r=False,g=True,b=False,a=False))
        return link(green,node('SquareRoot',-2120,at))
    basin=bed(.00056,.00042,1320)
    rut=bed(-.00231,.00089,1900)
    slope=op('LinearInterpolate',basin,rut,-1930,1570)
    link(scalar('Runoff',.24,-2080,1810),slope,'Alpha')
    # Small depressions interrupt the reflection at a different scale
    # from the long ruts. The same basin crosses paint and asphalt.
    pocket=bed(.01091,-.00712,2450)
    bed_height=op('LinearInterpolate',slope,pocket,-1740,1950)
    link(scalar('PocketDepth',.204,-1980,2290),bed_height,'Alpha')
    low=op('Subtract',bed_height,scalar('BasinLevel',.422,-1830,2590),-1520,2360)
    gain=op('Multiply',low,scalar('BankSlope',1.64,-1530,2750),-1260,2290)
    # Keep one road profile for both sides of a paint boundary. The
    # wheel paths fade through the junction and water builds at the kerb.
    if name in ('StreetAsphalt','RoadPaint'):
        pins=[]
        for key in ['RoadPoint','Crossfall','Ruts','ChannelDepth']:
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        code="""
            float2 d=abs(RoadPoint-round(RoadPoint/Crossfall.x)*Crossfall.x);
            float across=min(d.x,d.y);
            float along=max(d.x,d.y);
            float wheel=abs(abs(across-Crossfall.y)-Crossfall.z);
            float track=1.-smoothstep(8.,51.,wheel);
            float gutter=smoothstep(462.,595.,across);
            return smoothstep(528.,837.,along)*(Ruts*track+ChannelDepth*gutter);
        """
        profile=node('Custom',-1330,3010,inputs=pins,code=code,description='Pavement profile',
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT1)
        link(world,profile,'RoadPoint')
        link(vector('Crossfall',(5200.,351.,84.,0.),-1827,3150),profile,'Crossfall')
        link(scalar('Ruts',.23,-1530,3390),profile,'Ruts')
        link(scalar('ChannelDepth',.42,-1530,3530),profile,'ChannelDepth')
        gain=op('Add',gain,profile,-1065,2690)
    return link(op('Add',gain,scalar('WaterTable',.487,-1290,2470),-1030,2100),node('Saturate',-795,1960))

# The wet street and the engine integrate the same density. Rays
# reflected in the moving film need fewer samples than direct views.
# The flame, the heat haze and their reflection share the same centreline.
# Integrate the gas relaxation in DrawFires at its mean rise speed in cm/s.
plume_path = """
        float flight = max(0.,p.z/218.);
        float drift = flight-(1.-exp(-2.7*flight))/2.7;
        p.xy -= Draft.xy*saturate(drift);
"""
combustion = """
    struct FireField {
        float grain(float3 pt) {
            float3 cell = floor(pt);
            float3 f = frac(pt);
            f = f*f*(3.-2.*f);
            float n = dot(cell,float3(1.,57.,113.));
            // Hash eight corners as two groups of four.
            float4 a = n+float4(0.,1.,57.,58.);
            float4 b = frac(a*.1031);
            float4 c = frac((a+113.)*.1031);
            b *= b + 33.33;
            c *= c + 33.33;
            float4 h = lerp(frac(2.*b*b),frac(2.*c*c),f.z);
            float2 row = lerp(h.xz,h.yw,f.x);
            return lerp(row.x,row.y,f.y);
        }
    };
    FireField field;
    float3 radiance = 0.;
    float trans = 1.;
    float d = max(3.2,(startRay-endRay)/52.);
    // A small flame starts at the puncture. As the fuel spreads
    // across the grille, the buoyant column widens and rises.
    float spread = sqrt(saturate(Heat));
    float h = .07+.93*spread;
    float t = Age;
    [loop] for(float s=startRay-.48*d; s>endRay && trans>.024; s-=d) {
        float3 p = q + Back*s;
        float z = (p.z+8.)/(194.*h);
        if(z<0. || z>1.98) continue;
        """+plume_path+"""
        float3 edgeFade = saturate((float3(156.,156.,209.)-abs(p-float3(0.,0.,175.)))/24.);
        float fade = min(edgeFade.x,min(edgeFade.y,edgeFade.z));
        p.xy -= z*float2(13.*sin(t*5.7-z*5.),9.*cos(t*6.4-z*4.3));
        // Entrained gas broadens and slows as it rises out of the flame.
        p.xy *= float2(1./54.,1./61.)/((.22+.78*spread)*(1.+.62*smoothstep(.72,1.94,z)));
        float r2 = dot(p.xy,p.xy);
        if(r2>2.42) continue;
        float3 u = float3(p.xy*1.83, z*3.68-t*3.7);
        float big = field.grain(u+12.6);
        float mid = field.grain(u*2.23+float3(big,-big,t*1.2));
        float fine = field.grain(u*5.14+mid);
        float channel = big*.54+mid*.31+fine*.15;
        float w = .69-channel-.34*r2-.46*z+.09*z*mid;
        float shell = smoothstep(-.095,.19,w)*smoothstep(.0,.13,z)*(1.-smoothstep(.66,1.,z));
        float opacity = 1.-exp2(-fade*shell*Heat*d*.089);
        float hot = saturate(.14+w*2.81-.48*z+.28*(fine-.5));
        float3 heatColor = lerp(float3(.79,.014,.002),float3(4.5,.51,.014),hot);
        heatColor += hot*hot*hot*float3(2.79,2.63,.67);
        // Cooler gases roll back along the edges of the updraft.
        // Resolve the thin soot in the same integral as the flame.
        float churn=big*.63+mid*.26+fine*.11;
        // Hand the upper wake to the advected aerosol before the
        // analytic column reaches its limit and turns vertical again.
        float cap=smoothstep(.19,.62,z)*(1.-smoothstep(.76,1.55,z));
        float soot=churn-.23*r2+.053*sin(z*12.-t*6.+4.*mid);
        float smoke=cap*(.105*(1.-smoothstep(.0,.6,r2))+smoothstep(.37,.69,soot));
        float ash=1.-exp2(-d*.102*smoke*Heat*fade);
        float shade=saturate(.31+.48*z-.43*big);
        radiance += trans*ash*lerp(float3(.0012,.001,.001),float3(.015,.014,.013),shade);
        trans *= 1.-ash;
        radiance += trans*opacity*heatColor;
        trans *= 1.-opacity;
    }
    return float4(radiance/max(1.-trans,.002),1.-trans);
"""

def reflected_fire(film,roughness,water):
    pins=[]
    for key in ('At','Back','Normal','Wetness','Gloss','Base','Draft','Heat','Age'):
        pin=u.CustomInput()
        pin.set_editor_property('input_name',key)
        pins.append(pin)
    field="""
    if(Heat<.01 || Wetness<.01 || Gloss>.57) return float4(0.,0.,0.,0.);
    float3 q = At - Base;
    if(dot(q,q)>1440000.) return float4(0.,0.,0.,0.);
    float3 up = normalize(mul(Normal, Parameters.TangentToWorld));
    float3 ray = reflect(-Back,up);
    float3 inv = 1./(ray+.000001);
    float3 driftEnd = float3(Draft.xy,0.);
    float3 a = (float3(-156.,-156.,-34.)+min(driftEnd,0.)-q)*inv;
    float3 b = (float3(156.,156.,384.)+max(driftEnd,0.)-q)*inv;
    float3 nearBox = min(a,b), farBox = max(a,b);
    float startRay = max(0.,max(nearBox.x,max(nearBox.y,nearBox.z)));
    float endRay = min(farBox.x,min(farBox.y,farBox.z));
    if(startRay>=endRay) return float4(0.,0.,0.,0.);
    float weight=Wetness*(1.-smoothstep(.085,.49,Gloss))*(.046+.68*pow(1.-saturate(dot(up,Back)),5.));
    """
    field+=combustion.replace('max(3.2,(startRay-endRay)/52.)','max(7.,(endRay-startRay)/19.)').replace(
        's=startRay-.48*d; s>endRay','s=startRay+.48*d; s<endRay').replace('s-=d','s+=d').replace(
        'q + Back*s','q + ray*s').replace('radiance/max(1.-trans,.002)','radiance*weight')
    result=node('Custom',-375,8150,inputs=pins,code=field,output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,
        description='Fire reflected in the rain film')
    link(node('WorldPosition',-980,8440),result,'At')
    link(node('CameraVectorWS',-980,8132),result,'Back')
    link(film,result,'Normal')
    link(water,result,'Wetness')
    link(roughness,result,'Gloss')
    link(vector('FirePosition',(0.,0.,0.,0.),-786,8740),result,'Base')
    link(vector('FireWind',(0.,0.,0.,0.),-786,8950),result,'Draft')
    link(scalar('FireHeat',0.,-786,9148),result,'Heat')
    link(scalar('StreetTime',0.,-786,9280),result,'Age')
    prop(link(result,node('ComponentMask',156,8120,r=True,g=True,b=True,a=False)),'EMISSIVE_COLOR')

def rain_normal(base,water,roughness):
    # Short wave trains in the film. Two rotated cells with independent
    # onset times prevent a travelling texture or synchronous rain rings.
    # Fade the waves when they project below a pixel.
    pins=[]
    wakes=['Wake'+str(i) for i in range(8)]
    jets=['Jet'+str(i) for i in range(8)]
    skims=['Skim'+str(i) for i in range(4)]
    throws=['Throw'+str(i) for i in range(4)]
    for field in ['At','Clock','Intensity','Liquid','Substrate','StreetTime','WaterWindow','WaterSlope','GrainRough','WakeRough','FloodRough']+wakes+jets+skims+throws:
        pin=u.CustomInput()
        pin.set_editor_property('input_name',field)
        pins.append(pin)
    code="""
        float2 offset = 0.0;
        float2 pos = At.xy;
        float footprint = max(length(ddx(pos)),length(ddy(pos)));
        float strength = Intensity * Liquid * Liquid * saturate(1.0 - footprint / 3.8);
        [unroll] for (int j=0; j<2; ++j) {
            float2 q = j==0 ? pos / 53.0 : float2(.8*pos.x+.6*pos.y,-.6*pos.x+.8*pos.y) / 37.0;
            float2 id = floor(q);
            float3 h = frac(id.xyx * float3(.1031,.11369,.13787));
            h += dot(h,h.yzx + 33.33);
            float3 seed = frac((h.xxy + h.yxx)*h.zyx);
            float age = frac(Clock * (1.47 + seed.x * .82) + seed.y);
            float2 v = frac(q) - .5 - (seed.xz - .5)*.24;
            float radius = length(v);
            float front = radius - age*.365;
            float crest = sin(front*85.0)*exp2(-512.0*front*front);
            float peak = crest * saturate(age*7.0) * (1-age) * saturate(12.0*(.368-radius));
            float2 n = v*peak/max(.031,radius);
            offset += j==0 ? n : float2(.8*n.x-.6*n.y,.6*n.x+.8*n.y);
        }
        float2 nudge=offset*(.153*strength);
        float broken=0.;
        float4 contacts[8]={Wake0,Wake1,Wake2,Wake3,Wake4,Wake5,Wake6,Wake7};
        float4 jets[8]={Jet0,Jet1,Jet2,Jet3,Jet4,Jet5,Jet6,Jet7};
        // Small pools have depth variation across a single footprint.
        // Keep the low-frequency displaced water when the fine waves
        // are subpixel. Only dry aggregate absorbs the whole impulse.
        // The minute ripples on submerged aggregate wrinkle the falling
        // edge of a wave. Neighbouring road pixels see the same flow.
        float mask=smoothstep(.11,.69,Liquid)*saturate(1.-footprint/12.);
        float shallow=1.-Liquid;
        float2 relief=clamp(Substrate.xy*6.,-1.,1.);
        float2 ripple=sin(float2(dot(pos,float2(.096,.183)),dot(pos,float2(-.155,.044)))+
                          float2(3.1,-3.47)*StreetTime);
        float2 shift=(2.1+3.6*shallow)*ripple+2.6*relief;
        [unroll] for (int k=0;k<8;k++) {
            float4 touch=contacts[k];
            float seconds=StreetTime-touch.z;
            [branch] if (touch.w>0 && seconds>=0 && seconds<.98 && mask>.01) {
                float2 flow=jets[k].xy;
                float2 delta=pos-touch.xy-flow*(32.*seconds/(.24+seconds));
                float r2=dot(delta,delta);
                [branch] if (r2<19600.) {
                    float r=sqrt(max(r2,.01));
                    // The two toe jets leave divergent wakes. Shallow
                    // streaks between pools slow and break the front.
                    float2 ray=delta/r;
                    float moving=saturate(length(flow));
                    float bias=dot(flow,ray)/max(.01,moving);
                    float across=dot(float2(-flow.y,flow.x),ray);
                    float2 edge=jets[k].zw;
                    float a=dot(edge,ray);
                    float b=dot(float2(-edge.y,edge.x),ray);
                    float c2=2.*a*a-1.;
                    float s3=b*(1.+2.*c2);
                    float c5=(2.*c2-1.)*a*c2-2.*a*b*s3;
                    float shoal=1.-Liquid;
                    float bore=(12.+seconds*(107.-37.*seconds));
                    float speed=1.+.105*s3+.059*c5+.14*bias*moving-.23*shoal;
                    float d=r-bore*speed+dot(shift,ray);
                    float lobe=saturate(1.-abs(bias-.57)*2.1);
                    float spray=lerp(.46+.32*c2+.31*s3,1.5*lobe-.09,moving);
                    float arc=saturate(spray+.33*c5+.14*s3-.56*shoal);
                    // Slope of one spreading pulse, no periodic rings.
                    float z=d/(4.8+seconds*7.+3.7*Liquid);
                    float crest=1.69*z*exp2(-1.32*z*z);
                    float fade=saturate(1.-seconds/.98);
                    float enter=saturate(seconds*29.)*saturate(r/8.);
                    float2 tangent=float2(-ray.y,ray.x);
                    float2 ridge=(ray+tangent*(.28*across-.21*s3))*crest*arc;
                    // The sides of the footprint shed short trains of
                    // waves into the water behind the loaded toe. Carry
                    // their phase in centimetres of ground travel, so the
                    // reflected signs shear as the front crosses paint.
                    float2 track=pos-touch.xy;
                    float2 axis=flow/max(.01,moving);
                    float2 side=float2(-axis.y,axis.x);
                    float aft=-dot(track,axis);
                    float lateral=dot(track,side);
                    float sideSpeed=(69.+15.*a)*(1.-.44*shoal);
                    float spread=abs(lateral)-8.-sideSpeed*seconds+.39*aft+dot(shift,side)*1.47;
                    float rear=saturate((aft+8.)/19.)*saturate((13.+119.*seconds-aft)/21.);
                    float tail=spread/(5.+.079*abs(aft)+6.8*Liquid);
                    float trail=tail*exp2(-.94*tail*tail);
                    float2 slope=side*sign(lateral)-.39*axis;
                    float2 wake=slope*trail*rear*moving*(.82+.31*s3);
                    float load=mask*enter*touch.w;
                    // Vacuum behind the advancing rim exposes rough grain.
                    // It refills as water rolls back into the low spot.
                    float cavity=exp2(-.0014*dot(track,track))*saturate(1.-seconds*1.72);
                    float roll=exp2(-.0038*d*d)*(.26+.74*arc)*fade;
                    float2 surge=ray*exp2(-.0029*d*d)*(.25+.75*arc);
                    broken+=load*(1.9*cavity+1.18*roll+.48*length(wake));
                    nudge+=load*(.26*ridge+.37*wake+.146*surge)*fade;
                }
            }
        }
        // Toe-off pulls a tongue of water out of the footprint. Its two
        // margins shear the reflections as the detached spray falls.
        // No second radial impulse at the old footprint.
        float4 skims[4]={Skim0,Skim1,Skim2,Skim3};
        float4 jetsOut[4]={Throw0,Throw1,Throw2,Throw3};
        [unroll] for(int j=0;j<4;j++) {
            float4 at=skims[j];
            float t=StreetTime-at.z;
            [branch] if(at.w>0 && t>=0. && t<.84 && mask>.01) {
                float2 rel=pos-at.xy;
                [branch] if(dot(rel,rel)<28900.) {
                    float2 outflow=jetsOut[j].xy;
                    float2 transverse=float2(-outflow.y,outflow.x);
                    float u=dot(rel,outflow);
                    float v=dot(rel,transverse);
                    float head=jetsOut[j].z*t/(1.+1.47*t);
                    float extent=smoothstep(-8.,17.,u)*(1.-smoothstep(-8.,21.,u-head));
                    float width=jetsOut[j].w+(.21+.22*Liquid)*u+7.*t;
                    float phase=abs(v)-width+dot(shift,transverse)*1.53;
                    float q=phase/(6.+5.1*Liquid+.034*abs(u));
                    float crest=1.52*q*exp2(-1.24*q*q);
                    float shear=dot(ripple+relief,transverse)*exp2(-.002*v*v);
                    float2 bank=(sign(v)*transverse-.43*outflow)*crest;
                    float envelope=extent*saturate(t*26.)*(1.-t/.84);
                    float edgeFalloff=exp2(-.0029*phase*phase);
                    // The peeling sheet briefly tears the reflection into
                    // two highlights, then leaves a rough turbulent tail.
                    float2 roll=(sign(v)*transverse-.32*outflow)*edgeFalloff;
                    nudge+=mask*envelope*at.w*(.38*bank+.16*shear*outflow+.23*roll);
                    broken+=mask*envelope*at.w*(1.08*edgeFalloff+.42*abs(shear));
                }
            }
        }
        // The reflection pass sees the opaque street under the thin
        // flood sheet. Follow the same normals there, even across paint.
        float surfaceRough = lerp(GrainRough,max(GrainRough,WakeRough),saturate(broken));
        float3 surfaceNormal = normalize(Substrate + mul(Parameters.TangentToWorld,float3(nudge,0.0)));
        float2 delta = (pos-WaterWindow.xy)*WaterWindow.z;
        [branch] if(WaterWindow.z>0. && all(abs(delta)<.5)) {
            float4 sampleFlow=Texture2DSampleLevel(WaterSlope,WaterSlopeSampler,delta+.5,0);
            float2 slope=(sampleFlow.rg*255.-128.)*(.65/127.);
            float margin=1.-smoothstep(.415,.49,max(abs(delta.x),abs(delta.y)));
            float cover=margin*sampleFlow.a;
            // Once the aggregate is under water the reflection belongs
            // to the moving air-water interface. Retain the old grain
            // only in partially submerged pixels along the runout.
            float3 waterNormal = float3(slope,sqrt(saturate(1.-dot(slope,slope))));
            float3 localNormal = mul(Parameters.TangentToWorld,waterNormal);
            surfaceNormal=normalize(lerp(surfaceNormal,localNormal,cover));
            surfaceRough=lerp(surfaceRough,FloodRough,cover);
        }
        // World-space offsets must point the same way when the broken
        // crosswalk, double yellow and asphalt use different UV frames.
        return float4(surfaceNormal,surfaceRough);
    """
    rings=node('Custom',-126,6360,inputs=pins,code=code,description='Rain and foot displacement on shallow water',
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT4)
    link(node('WorldPosition',-810,6380),rings,'At')
    link(node('Time',-810,6580),rings,'Clock')
    link(scalar('RainRate',0,-810,6780),rings,'Intensity')
    link(water,rings,'Liquid')
    link(base,rings,'Substrate')
    link(scalar('StreetTime',0,-810,7010),rings,'StreetTime')
    link(vector('WaterWindow',(0,0,0,0),-1750,6350),rings,'WaterWindow')
    link(node('TextureObjectParameter',-1750,6610,parameter_name='WaterSlope',
        texture=assets.load_asset(root+'ph_shore_arm'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR),rings,'WaterSlope')
    for i,key in enumerate(wakes+jets+skims+throws):
        y=7250+i*214
        v=vector(key,(0,0,0,0),-1410,y)
        point=link(v,node('AppendVector',-1010,y),'A')
        link(v,point,'B','A')
        link(point,rings,key)
    link(roughness,rings,'GrainRough')
    link(scalar('WakeRoughness',.39,-1590,6820),rings,'WakeRough')
    link(scalar('FloodRoughness',.048,-1590,7020),rings,'FloodRough')
    prop(link(rings,node('ComponentMask',143,6270,r=False,g=False,b=False,a=True)),'ROUGHNESS')
    film=link(rings,node('ComponentMask',143,6060,r=True,g=True,b=True,a=False))
    reflected_fire(film,roughness,water)
    return film

for name in ['ScannedSurface','ScannedFoliage','StreetAsphalt','Footway']:
    mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
    edit.delete_all_material_expressions(mat)
    leaf=name=='ScannedFoliage'
    mat.set_editor_property('two_sided',True)
    base_uv=node('TextureCoordinate',-2100,0)
    uv=op('Multiply',base_uv,scalar('Repeat',1,-2130,260),-1860,0)
    if name=='Footway':
        # The kerb has no instance data. Its zero UV correction preserves
        # the authored lip. All three flagstone scans share a single cut.
        cut=node('PerInstanceCustomData3Vector',-3100,-530,data_index=0,const_default_value=u.LinearColor(0,0,0,0))
        width=link(cut,node('ComponentMask',-2870,-725,r=True,g=False,b=False,a=False))
        origin=link(cut,node('ComponentMask',-2650,-342,r=False,g=True,b=True,a=False))
        axis=op('AppendVector',width,node('Constant',-2870,-580,r=0.),-2640,-690)
        delta=op('Add',op('Multiply',uv,axis,-2370,-666),origin,-2090,-575)
        uv=op('Add',uv,link(delta,node('VertexInterpolator',-1840,-421)),-1640,-226)
    def sample(param,file,kind,y):
        tex=node('TextureSampleParameter2D',-1500,y,parameter_name=param,
            texture=assets.load_asset(root+'ph_'+file),sampler_type=getattr(u.MaterialSamplerType,'SAMPLERTYPE_'+kind))
        return link(uv,tex,'UVs')
    def part(value,channel,x,y):
        return link(value,node('ComponentMask',x,y,r=channel=='R',g=channel=='G',b=channel=='B',a=False))
    color=sample('Base','shore','COLOR',-680)
    grain=sample('Grain','shore_n','NORMAL',80)
    mask=sample('Response','shore_arm','LINEAR_COLOR',650)
    wet=scalar('Wet',0,-1160,1740)
    rough=part(mask,'G',-994,761)
    metal=part(mask,'B',-994,958)
    ambient=part(mask,'R',-994,628)
    prop(metal,'METALLIC')
    if name in ('StreetAsphalt','Footway'):
        ambient=op('Multiply',ambient,ground_light(),-310,654)
    prop(ambient,'AMBIENT_OCCLUSION')
    # Standing water covers grain in the troughs first. No exposed foam
    # or screen-space pattern in the street reflection.
    coverage=op('Add',rain_depth(),scalar('Film',.24,-1493,1770),-1194,1480)
    if name=='StreetAsphalt':
        coverage=link(coverage,node('Saturate',-982,1605))
    moisture=link(op('Multiply',wet,coverage,-759,1430),node('Saturate',-520,1340))
    shiny=op('LinearInterpolate',rough,scalar('Minimum',.095,-681,964),-190,804)
    # Resolve aggregate above the waterline. The pooled surface has its
    # own roughness and normal even when the rock below it is very rough.
    coat=moisture
    if name=='StreetAsphalt':
        coat=link(moisture,node('SmoothStep',-313,1160),'Value')
        link(scalar('FillStart',0.,-671,1180),coat,'Min')
        link(scalar('FillEnd',.878,-671,1290),coat,'Max')
    link(coat,shiny,'Alpha')
    if name!='StreetAsphalt':
        prop(shiny,'ROUGHNESS')
    shade=op('Multiply',color,vector('Tint',(1,1,1,1),-1270,-961),-994,-645)
    if not leaf:
        # Keep the worn aggregate at its own scale. Cracks and road patches
        # are a much wider signal with an independent texture transform.
        old_uv=op('Multiply',uv,node('Constant2Vector',-1930,-1610,r=.326,g=.372),-1630,-1610)
        patches=link(old_uv,node('TextureSample',-1290,-1660,texture=assets.load_asset(root+'asphalt')),'UVs')
        old=op('Multiply',shade,op('Add',patches,scalar('RoadFloor',.53,-936,-1420),-758,-1630),-502,-1430)
        repaired=op('LinearInterpolate',shade,old,-280,-1380)
        link(scalar('Repairs',0,-250,-1810),repaired,'Alpha')
        shade=repaired
    tint=op('Multiply',shade,vector('Damp',(.31,.344,.37,1),-702,-965),-478,-715)
    pigment=op('LinearInterpolate',shade,tint,-160,-593)
    absorption=moisture
    if name=='StreetAsphalt':
        # Asphalt darkens throughout the rain even where the aggregate
        # protrudes above the puddle. Keep a single continuous water line.
        absorption=op('LinearInterpolate',link(moisture,node('SquareRoot',-356,-399)),wet,-152,-407)
        link(scalar('Wicking',.34,-456,-345),absorption,'Alpha')
    link(absorption,pigment,'Alpha')
    prop(pigment,'BASE_COLOR')
    detail=op('LinearInterpolate',vector('DryNormal',(1.,1.,1.,1),-980,0),
        vector('FilmNormal',(.29,.29,1,1),-956,230),-579,81)
    link(coat,detail,'Alpha')
    base_normal=link(op('Multiply',grain,detail,-375,126),node('Normalize',-174,172))
    prop(rain_normal(base_normal,moisture,shiny) if name=='StreetAsphalt' else base_normal,'NORMAL')
    if leaf:
        mat.set_editor_property('blend_mode',u.BlendMode.BLEND_MASKED)
        mat.set_editor_property('shading_model',u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
        prop(sample('Veil','tuft_alpha','LINEAR_COLOR',1940),'OPACITY_MASK','R')
        prop(op('Multiply',pigment,vector('Transmission',(.69,.77,.46,1),-133,-1133),168,-878),'SUBSURFACE_COLOR')
        pos=node('WorldPosition',-1441,2450)
        across=op('DotProduct',pos,vector('Frequency',(.0019,.0038,.001,1),-1400,2670),-1023,2490)
        phase=op('Add',across,op('Multiply',node('Time',-1270,2910),scalar('Wind',.35,-1255,3080),-977,2880),-710,2700)
        wave=link(phase,node('Sine',-511,2660))
        prop(op('Multiply',wave,vector('Breeze',(.46,.29,0,1),-534,2840),-180,2680),'WORLD_POSITION_OFFSET')
    edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
    edit.recompile_material(mat)
    assets.save_loaded_asset(mat,False)
name='RoadPaint'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_MASKED)
surface=node('WorldPosition',-2144,0)
world=link(surface,node('ComponentMask',-1972,0,r=True,g=True,b=False,a=False))
course=op('Multiply',world,scalar('Scale',.00375,-2020,254),-1750,83)
stone=link(course,node('TextureSample',-1507,52,texture=assets.load_asset(root+'ph_street_arm'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR),'UVs')
grain=link(course,node('TextureSample',-1507,-269,texture=assets.load_asset(root+'ph_street_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
wear=op('Multiply',world,node('Constant2Vector',-2031,962,r=.0083,g=.0117),-1774,752)
noise=link(wear,node('TextureSample',-1518,755,texture=assets.load_asset(root+'whitecaps')),'UVs')
coarse=part(noise,'G',-1230,782)
thin=part(stone,'R',-1207,53)
uv=node('TextureCoordinate',-2031,1471)
ends=op('Subtract',uv,node('Constant2Vector',-2012,1692,r=.5,g=.5),-1727,1471)
distance=link(ends,node('Abs',-1486,1491))
outer=op('Max',part(distance,'R',-1244,1400),part(distance,'G',-1244,1618),-1057,1521)
edge=op('Subtract',outer,scalar('Border',.46,-1052,1851),-857,1550)
abrasion=op('Multiply',link(edge,node('Saturate',-633,1548)),scalar('Erosion',9,-689,1799),-421,1493)
film=op('Multiply',thin,op('Add',coarse,scalar('Worn',.40,-1263,1009),-953,776),-693,640)
prop(op('Subtract',film,abrasion,-210,904),'OPACITY_MASK')
prop(ground_light(),'AMBIENT_OCCLUSION')
rain=scalar('Wet',0,-1260,-1118)
base=op('Multiply',film,vector('Pigment',(.62,.605,.535,1),-835,-772),-591,-679)
prop(op('Multiply',base,op('Subtract',scalar('Dry',1,-906,-1234),op('Multiply',rain,scalar('Darkening',.45,-1219,-915),-907,-996),-617,-1189),-301,-826),'BASE_COLOR')
depth=op('Add',rain_depth(),scalar('Film',.33,-1234,1409),-1127,1667)
paint_water=op('Multiply',rain,link(depth,node('Saturate',-1038,1510)),-960,1421)
coat=link(paint_water,node('SmoothStep',-733,1244),'Value')
link(scalar('FillStart',0.,-1008,1750),coat,'Min')
link(scalar('FillEnd',.878,-1008,1820),coat,'Max')
response=op('LinearInterpolate',part(stone,'G',-1084,285),scalar('Pool',.081,-1042,482),-606,289)
link(coat,response,'Alpha')
slope=op('LinearInterpolate',vector('Grain',(.59,.59,1,1),-1179,-507),vector('Smooth',(.028,.028,1,1),-1194,-204),-920,-289)
link(coat,slope,'Alpha')
prop(rain_normal(link(op('Multiply',grain,slope,-671,-290),node('Normalize',-444,-300)),paint_water,response),'NORMAL')
edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
edit.recompile_material(mat)
assets.save_loaded_asset(mat,False)
# A volume material writes extinction into the lighting grid. The mesh
# supplies the 3D bounds only. No part of it is drawn as a surface.
name='StreetAerosol'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_ADDITIVE)
mat.set_editor_property('material_domain',u.MaterialDomain.MD_VOLUME)
pins=[]
for key in ('At','Hub','Flow','GrainMap','Airflow','CurrentArc','Dayward'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',key)
    pins.append(pin)
# Hub is the centre in centimetres and the inverse radius. Flow is
# extinction per metre, age in seconds, seed and vertical stretch.
volume=node('Custom',-326,22,inputs=pins,code="""
    float3 delta = (At-Hub.xyz) * Hub.w;
    float2 side=float2(-CurrentArc.y,CurrentArc.x);
    float3 q=float3(dot(CurrentArc.xy,delta.xy),dot(side,delta.xy)*CurrentArc.z,delta.z/Flow.w);
    float front=1.-CurrentArc.z;
    float rr = dot(q,q);
    if(rr >= 1.0) return float2(0.,1.);
    float t = Flow.y;
    float3 offset = Flow.z*float3(.561,.387,.117);
    // Rotate around a horizontal vortex ring. Its centre rises faster
    // than the outer air, which returns towards the ground.
    float ring = length(q.xy);
    float phi = 1.86*t + Flow.z;
    float2 roll = float2(ring-.52,q.z);
    float2 rotor = float2(dot(roll,float2(cos(phi),-sin(phi))),
                          dot(roll,float2(sin(phi),cos(phi))));
    float3 p = q + offset;
    p.xy += q.xy * (rotor.x-roll.x)*1.13;
    p.z += (rotor.y-roll.y)*.71 - t*.315;
    // Follow the descending nose and rising wake of the ground surge.
    // The local horizontal axis points along the actual air velocity.
    float turn=3.48*t+.51*sin(4.4*q.y+Flow.z);
    // Uneven ground jets roll up into separate lobes. Offset the
    // cores along the span so the entire leading edge does not rise
    // and fall at once. The seed follows each source, not the lens.
    float along=q.y/max(.31,CurrentArc.z);
    float head=sin(4.3*along+Flow.z+1.3*t);
    float bill=sin(8.7*along+.81*Flow.z-.74*t+head);
    float2 wave=float2(q.x+.08-.11*head,q.z-.18*bill);
    float2 vortex=float2(dot(wave,float2(cos(turn),sin(turn))),
                         dot(wave,float2(-sin(turn),cos(turn))));
    p.xz=lerp(p.xz,vortex+offset.xz,saturate(front*1.72));
    p.y+=q.y*(rcp(max(.3,CurrentArc.z))-1.);
    p.xy += q.zz*float2(.26,-.37);
    // Air rolls around the rising centre and returns down its sides.
    float2 radial = q.xy * q.z;
    p.xy += .58*radial;
    p.z += .51*dot(q.xy,q.xy);
    float a = Texture2DSampleLevel(GrainMap,GrainMapSampler,p.xz*.243+p.y*.126,1).g;
    float b = Texture2DSampleLevel(GrainMap,GrainMapSampler,p.zy*.341+p.x*.18,1).r;
    float3 cell = p*2.7;
    // Smooth noise through depth. Interpolate successive slices of
    // a three dimensional lattice displaced by the vortex.
    float3 id = floor(cell);
    float3 f = frac(cell);
    f = f*f*(3.-2.*f);
    float n = dot(id,float3(1.,57.,113.));
    float4 k = n + float4(0.,1.,57.,58.);
    float4 h = frac(sin(k)*43758.545);
    h = lerp(h,frac(sin(k+113.)*43758.545),f.z);
    float2 pair = lerp(h.xz,h.yw,f.x);
    float mass = lerp(pair.x,pair.y,f.y);
    float3 billow = q + .38*(float3(b,a,mass)-.46);
    float c = Texture2DSampleLevel(GrainMap,GrainMapSampler,p.yx*.426+billow.z*.29+t*.031,1).g;
    float2 finger=float2(.13*head+.072*bill,.14*bill-.08*head);
    billow.xz-=finger*saturate(front*1.83);
    float envelope = saturate(1.-dot(billow,billow));
    float foam = smoothstep(.29,.69,mass*.78+(a+b+c)*.0733);
    // The local vortices share turbulent air. In an overlap, entrained
    // clear air must displace all the suspended sources at this location.
    // Erode adjacent sources with a shared curl. A coherent layer of
    // clearer air can cut through an entire stack of overlapping jets.
    // Trace the incident light to the boundary of this ellipsoid.
    // Neighbouring vortices share the same world-space density field
    // so the sunward face stays bright while the lee falls into shade.
    float3 lightDir=float3(dot(CurrentArc.xy,Dayward.xy),
        dot(side,Dayward.xy)*CurrentArc.z,Dayward.z/Flow.w);
    float slope=length(lightDir);
    float facing=dot(q,lightDir)/max(.001,slope);
    float exitDist=(sqrt(max(0.,facing*facing+1.-rr))-facing)/max(.001,slope*Hub.w);
    float3 fogSamples=0.;
    [unroll] for(int stepIndex=0;stepIndex<3;stepIndex++) {
        float stepLength=stepIndex==0?0.:(stepIndex==1?.18:.61)*exitDist;
        // All jets share the same street air. Each shear moves air
        // perpendicular to its gradient. Compose them in sequence so
        // the curls turn without inflating the cloud at their centres.
        float3 field=(At-Airflow.xyz+Dayward*stepLength)*.0053;
        float phase=Airflow.w;
        field.z+=.41*sin(field.x*1.79+.61*phase+sin(field.y*1.37-.58*phase));
        field.y+=.36*cos(field.z*2.07+.77*phase+sin(field.x*1.91-.43*phase));
        field.x-=.33*sin(field.y*2.17-.84*phase+cos(field.z*1.63+.52*phase));
        field.z-=.16*cos(field.x*4.03-1.11*phase+sin(field.y*3.23+.72*phase));
        float structure=0.;
        [unroll] for(int oct=0;oct<2;++oct) {
            float3 lattice=floor(field);
            float3 d=frac(field);
            d=d*d*(3.-2.*d);
            float base=dot(lattice,float3(1.,57.,113.));
            float4 corner=base+float4(0.,1.,57.,58.);
            float4 h0=frac(sin(corner)*43758.545);
            float4 h1=frac(sin(corner+113.)*43758.545);
            float4 slab=lerp(h0,h1,d.z);
            float2 band=lerp(slab.xz,slab.yw,d.x);
            structure+=lerp(band.x,band.y,d.y)*(oct==0?.59:.41);
            // Rotate the fine lattice off all three street axes.
            float3 next=field-2.*dot(field,float3(2.,-3.,1.))*float3(2.,-3.,1.)/14.;
            field=next.yzx*2.63+float3(18.,-7.,32.);
        }
        fogSamples[stepIndex]=structure;
    }
    // Carry a finer overturning layer on exposed folds, sparing
    // the sunward samples which only integrate the broad shadow.
    float shear=saturate(front*2.15);
    float grain=Texture2DSampleLevel(GrainMap,GrainMapSampler,
        .72*vortex+along*float2(.37,-.31)+t*.047,1).r;
    float structure=fogSamples.x+.16*shear*((mass-.5)+.57*(grain-.5));
    float eddy=smoothstep(.448,.633,structure);
    float turbulent=smoothstep(32.,134.,rcp(Hub.w));
    float mixing=lerp(1.,.009+4.7*eddy*eddy,turbulent);
    // A pressure wave carries the heaviest powder in a curled lip
    // above the pavement. Cold air enters from underneath the roll.
    float lip=length(float2(q.x-.24+.14*(a-b),q.z+.13)-finger);
    float crest=1.-smoothstep(.09,.42,abs(lip-.36+.11*(mass-.5)));
    float lower=1.-smoothstep(.04,.62,q.z-.21*q.x);
    float frontWeight=saturate(front*2.15);
    // DepositAir has already budgeted the mass in this rolling arc.
    // Concentrate that powder in the narrow overturning lip. The
    // integrated extinction through the ellipsoid stays close to
    // the still cloud as the front spreads across the pavement.
    float fold=crest*crest;
    float baseRoll=lerp(.17,.07,turbulent);
    float rolling=mixing*(baseRoll+1.65*fold*fold+.25*lower)+.04*lower;
    mixing=lerp(mixing,rolling,frontWeight);
    float textureMass=lerp(.021+3.72*foam*foam,.24+2.62*foam*foam,frontWeight);
    float density=Flow.x*mixing*textureMass*envelope*(1.-smoothstep(.72,1.,rr));
    float2 optical=smoothstep(.436,.644,fogSamples.yz);
    float through=.065+dot(optical*optical,float2(1.09,.68));
    float depth=Flow.x*exitDist*.01*through;
    // The lee receives diffuse fill. Thin, sun-facing folds retain
    // direct light even in front of a dense ground-hugging column.
    float rim=saturate(.51+.49*facing+.34*(mass-.5));
    float lit=lerp(1.,.19+(.81+.23*rim)*exp(-depth*(1.-.55*shear*rim)),smoothstep(42.,148.,rcp(Hub.w)));
    return float2(density,lit);
    """,output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,description='Extinction and light reaching entrained air')
link(node('WorldPosition',-1358,-356),volume,'At')
for idx,key in enumerate(['Hub','Flow']):
    p=vector(key,(0,0,0,1),-1632,idx*303)
    full=link(p,node('AppendVector',-927,idx*303),'A')
    link(p,full,'B','A')
    link(full,volume,key)
drift=vector('Airflow',(0,0,0,0),-1573,1040)
airtime=link(drift,node('AppendVector',-995,1040),'A')
link(drift,airtime,'B','A')
link(airtime,volume,'Airflow')
link(vector('CurrentArc',(1,0,1,1),-1275,1320),volume,'CurrentArc')
link(node('TextureObject',-1353,740,texture=assets.load_asset(root+'whitecaps')),volume,'GrainMap')
link(vector('Dayward',(.2,-.55,.81,1),-1303,1662),volume,'Dayward')
extinction=part(volume,'R',-62,89)
prop(extinction,'SUBSURFACE_COLOR')
prop(op('Multiply',vector('Albedo',(.58,.50,.428,1),-269,-278),part(volume,'G',-71,-95),155,-277),'BASE_COLOR')
radiance=vector('Radiance',(0.,0.,0.,1),-757,1091)
bounce=op('Multiply',vector('ScatteredSun',(0.,0.,0.,1),-750,1350),part(volume,'G',-71,1050),105,1160)
prop(op('Multiply',op('Add',radiance,bounce,345,943),extinction,584,517),'EMISSIVE_COLOR')
edit.recompile_material(mat)
assets.save_loaded_asset(mat,False)
# Resolve flames at camera resolution. Fog voxels alone lose the detail
# of a hot tongue only a few centimetres wide. Integrate the box from
# front to back, terminating at opaque geometry, including the bonnet.
name='EngineFlame'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('shading_model',u.MaterialShadingModel.MSM_UNLIT)
mat.set_editor_property('two_sided',True)
mat.set_editor_property('disable_depth_test',True)
pins=[]
for key in ('At','Eye','Back','PixelZ','OpaqueZ','Side','Base','Draft','Heat','Age'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',key)
    pins.append(pin)
flames=node('Custom',-274,22,inputs=pins,code="""
    // Integrate once per pixel, on the back of the bounds. Locate the
    // entry plane along the reverse ray and clip to the visible segment.
    if(Side>0. || Heat<.01) return float4(0.,0.,0.,0.);
    float3 q = At - Base;
    float3 offset = float3(Draft.xy*.5,0.);
    float3 halfBox = float3(156.,156.,209.) + abs(offset);
    float3 edge = float3(0.,0.,175.) + offset + sign(Back)*halfBox;
    float3 span = (edge-q)/(Back+1.e-7);
    float along = min(span.x,min(span.y,span.z));
    float zScale = length(At - Eye)/max(1.,PixelZ);
    float endRay = max(0.,(PixelZ-OpaqueZ)*zScale);
    float startRay = min(along,PixelZ*zScale);
    if(startRay<=endRay) return float4(0.,0.,0.,0.);
    """+combustion,output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,description='Hot combustion gases')
for i,(kind,pin) in enumerate([('WorldPosition','At'),('CameraPositionWS','Eye'),('CameraVectorWS','Back'),('PixelDepth','PixelZ'),('SceneDepth','OpaqueZ'),('TwoSidedSign','Side')]):
    link(node(kind,-1132,i*172),flames,pin)
for i,key in enumerate(['Base','Draft']):
    link(vector(key,(0,0,0,1),-967,890+i*233),flames,key)
link(scalar('Heat',1.,-784,1419),flames,'Heat')
link(scalar('Age',0.,-784,1619),flames,'Age')
prop(link(flames,node('ComponentMask',45,-123,r=True,g=True,b=True,a=False)),'EMISSIVE_COLOR')
prop(link(flames,node('ComponentMask',65,328,r=False,g=False,b=False,a=True)),'OPACITY')
# Refract only rays crossing the rising air, above the damaged hood.
# The same opaque depth that clips the flame protects the foreground.
method=next(getattr(u.RefractionMode,k) for k in dir(u.RefractionMode) if k.replace('_','')=='RM2DOFFSET')
mat.set_editor_property('refraction_method',method)
warp=node('Custom',-232,2469,inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
    description='Convection over the engine',code="""
    if(Side>0. || Heat<.01) return float2(0.,0.);
    float3 q=At-Base;
    float3 offset=float3(Draft.xy*.5,0.);
    float3 edge=float3(0.,0.,175.)+offset+sign(Back)*(float3(156.,156.,209.)+abs(offset));
    float3 span=(edge-q)/(Back+1.e-7);
    float zScale=length(At-Eye)/max(1.,PixelZ);
    float stop=max(0.,(PixelZ-OpaqueZ)*zScale);
    float farT=min(span.x,min(span.y,span.z));
    if(farT<=stop) return float2(0.,0.);
    float2 shift=0.;
    float ds=(farT-stop)/8.;
    [unroll] for(int i=0;i<8;i++){
        float3 p=q+Back*(stop+ds*(i+.5));
        float z=saturate(p.z/304.);
        """+plume_path+"""
        float band=smoothstep(.08,.47,z)*(1.-smoothstep(.72,1.,z));
        float edgeFade=1.-smoothstep(25.,78.,length(p.xy));
        float3 f=p*.171-Age*float3(.74,1.82,21.);
        shift+=sin(f.yz+sin(f.zy+f.xx*.61))*band*edgeFade;
    }
    return clamp(shift*ds*Heat*.000052,-.0048,.0048);
    """)
for i,(kind,pin) in enumerate([('WorldPosition','At'),('CameraPositionWS','Eye'),('CameraVectorWS','Back'),('PixelDepth','PixelZ'),('SceneDepth','OpaqueZ'),('TwoSidedSign','Side')]):
    link(node(kind,-1132,2190+i*172),warp,pin)
for i,key in enumerate(['Base','Draft']):
    link(vector(key,(0,0,0,1),-967,3380+i*233),warp,key)
link(scalar('Heat',1.,-784,4029),warp,'Heat')
link(scalar('Age',0.,-784,4429),warp,'Age')
prop(warp,'REFRACTION')
edit.recompile_material(mat)
assets.save_loaded_asset(mat,False)
name='BloodFilm'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
mat.set_editor_property('two_sided',True)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
depth=node('VertexColor',-1270,53)
height=link(depth,node('ComponentMask',-1010,38,r=True,g=False,b=False,a=False))
film=op('LinearInterpolate',vector('Edge',(.21,.006,.003,1),-884,-363),vector('Thick',(.039,.0008,.0016,1),-828,-91),-508,-142)
link(height,film,'Alpha')
prop(film,'BASE_COLOR')
opacity=op('Add',scalar('Base',.12,-929,380),op('Multiply',height,scalar('Density',.84,-917,518),-638,352),-392,290)
# Current lifts the shallow margin before it erodes the pooled centre.
# Full residue leaves the original optical depth unchanged.
remaining=scalar('Residue',1.,-1363,940)
lost=link(remaining,node('OneMinus',-1123,931))
thickness=op('Subtract',height,lost,-730,946)
factor=op('Add',op('Multiply',thickness,scalar('EdgeFalloff',3.4,-986,1184),-399,1091),node('Constant',-379,1321,r=1.),-148,1091)
wet=op('Multiply',link(factor,node('Saturate',64,1091)),remaining,289,962)
prop(op('Multiply',wet,op('Add',opacity,node('Fresnel',-478,571),-166,368),501,478),'OPACITY')
prop(scalar('Rough',.136,-351,760),'ROUGHNESS')
prop(scalar('Specular',.48,-351,903),'SPECULAR')
edit.recompile_material(mat)
assets.save_loaded_asset(mat,False)
# A drop is almost clear along its centre. At grazing angles it
# picks up the sky, the shop lights and nearby opaque surfaces.
name='SprayBead'
mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
edit.delete_all_material_expressions(mat)
mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
glint=node('Fresnel',-860,-114,exponent=2.1,base_reflect_fraction=.05)
prop(vector('Water',(.13,.185,.217,1),-400,-496),'BASE_COLOR')
prop(op('Multiply',vector('Sky',(.23,.36,.52,1),-848,103),glint,-394,188),'EMISSIVE_COLOR')
prop(op('Add',glint,scalar('Coverage',.48,-821,370),-374,441),'OPACITY')
prop(scalar('Rough',.045,-446,620),'ROUGHNESS')
prop(scalar('Specular',.56,-446,781),'SPECULAR')
edit.set_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
edit.recompile_material(mat)
assets.save_loaded_asset(mat,False)

# A faint spray over the pool must leave the nearest reflected
# surface at the pool. Both materials use the same graph.
for name in ['SheetWater','SpraySheet']:
    mat=assets.load_asset(root+name) if assets.does_asset_exist(root+name) else tools.create_asset(name,root,u.Material,u.MaterialFactoryNew())
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property('two_sided',True)
    mat.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
    mat.set_editor_property('allow_front_layer_translucency',name=='SheetWater')
    flow=node('VertexColor',-1060,-90)
    uv=node('TextureCoordinate',-1620,585)
    # G/B store the current in centimetres per second. Advance two sets of
    # coordinates at that velocity and fade each out before resetting its phase.
    current=link(flow,node('ComponentMask',-2330,862,r=False,g=True,b=True,a=False))
    bias=node('Constant2Vector',-2300,1060,r=.502,g=.502)
    velocity=op('Multiply',op('Subtract',current,bias,-2070,990),
                scalar('CurrentScale',2*1000*.0026*.51,-1990,1170),-1774,1106)
    clock=op('Multiply',node('Time',-2702,442),scalar('Cycles',1/.51,-2702,626),-2432,513)
    half=node('Constant',-2040,284,r=.5)
    def phase(t,y):
        angle=op('Subtract',link(t,node('Frac',-2104,y)),half,-1850,y)
        shift=op('Multiply',velocity,angle,-1650,y)
        return angle,op('Subtract',uv,shift,-1390,y)
    elapsed,a=phase(clock,454)
    _,b=phase(op('Add',clock,half,-2320,155),136)
    weight=op('Multiply',link(elapsed,node('Abs',-1518,1400)),node('Constant',-1452,1670,r=2.),-1274,1483)
    def blend(first,second,x,y):
        result=op('LinearInterpolate',first,second,x,y)
        return link(weight,result,'Alpha')
    def wave(at,y):
        return link(at,node('TextureSample',-960,y,texture=assets.load_asset(root+'swell_n'),sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL),'UVs')
    waves=blend(wave(a,510),wave(b,976),-626,630)
    cross_uv=op('Multiply',uv,node('Constant2Vector',-1845,2445,r=2.21,g=-1.87),-1632,2224)
    cross_uv=link(cross_uv,node('Panner',-1453,2183,speed_x=.176,speed_y=-.21),'Coordinate')
    waves=op('Add',waves,op('Multiply',wave(cross_uv,2265),scalar('Capillary',.48,-944,2653),-697,2330),-517,960)
    # UV1.y is the decaying wave packet from an actual falling lip.
    # Preserve the mesh slope across its ridges. High-frequency normal
    # fluctuations otherwise break a reflected strip into unrelated glints.
    liquid=node('TextureCoordinate',-2037,-1491,coordinate_index=1)
    returning=part(liquid,'G',-1685,-1324)
    coherence=link(op('Multiply',returning,node('Constant',-1442,-1324,r=1.38),-1293,-1324),node('Saturate',-1123,-1324))
    surface=op('LinearInterpolate',vector('Waves',(.92,.92,1,1),-720,1035),vector('Returning',(.058,.058,1,1),-727,1237),-506,1128)
    link(coherence,surface,'Alpha')
    normal=op('Multiply',waves,surface,-448,630)
    prop(link(normal,node('Normalize',-225,662)),'NORMAL')
    # The refraction ray below uses n_air / n_water = .75019. Its normal
    # reflectance is .02037. UE maps dielectric Specular to F0 = .08*S.
    light=node('Fresnel',-710,-444,base_reflect_fraction=.02037)
    color=op('LinearInterpolate',vector('Absorption',(.017,.068,.071,1),-1090,-791),vector('Sky',(.23,.34,.41,1),-1090,-618),-470,-695)
    link(light,color,'Alpha')
    # UV2.x still measures the bubble layer. UV2.y carries signed wake
    # height in cm after the bow and returning tread interfere.
    lift=node('TextureCoordinate',735,2752,coordinate_index=2)
    if name=='SheetWater':
        # The returning wave reaches the breaking slope at k*h = .44.
        # Troughs see less sky. Keep this on the water side of the
        # interface, before the dye and foam cover it.
        height=part(lift,'G',-2480,-2140)
        head=op('Add',link(height,node('Abs',-2220,-1970)),
            node('Constant',-2220,-1790,r=.44/.153),-2030,-1940)
        relief=op('Divide',height,head,-1830,-2140)
        relief=op('Multiply',relief,link(light,node('OneMinus',-1660,-1940)),-1450,-2100)
        gain=op('Add',node('Constant',-1210,-2140,r=1.),
            op('Multiply',relief,half,-1210,-1960),-990,-2080)
        color=op('Multiply',color,gain,-665,-1760)
    # The sheet carries the local concentration. Droplets have zero in UV1.
    dye=link(liquid,node('ComponentMask',-1705,-1500,r=True,g=False,b=False,a=False))
    stained=op('LinearInterpolate',color,vector('Runoff',(.197,.006,.003,1),-1272,-1214),-239,-1008)
    link(dye,stained,'Alpha')
    foam=op('LinearInterpolate',stained,vector('Foam',(.56,.68,.71,1),-552,-321),-229,-400)
    def bubbles(at,y):
        sample=link(at,node('TextureSample',-1150,y,texture=assets.load_asset(root+'whitecaps')),'UVs')
        return part(sample,'R',-902,y)
    # The two flow phases transport a coarse envelope and separate, finer
    # bubble cells. Mirror the fine octave to avoid repeating parallel bands.
    if name=='SheetWater':
        # The local phases repeat after half a cycle. For the pool, sample
        # the coarse envelope at the advected label shared by both phases.
        # Keep the unrolled surface UVs on steep faces and the local cells
        # below. Rain, gutters, jets and the falling front have no history.
        travel=node('TextureCoordinate',-2600,1638,coordinate_index=3)
        label=op('Subtract',uv,travel,-2364,1524)
        carried=scalar('CarryFoam',0.,-2246,1752)
        # Compare the carried ink to the local surface, cancelling the
        # camera projection. 2 det(J) / ||J||² is 1 for a rotation or
        # uniform scale and goes to zero for a folded or pinched patch.
        # Let fresh bubbles replace the stretched sheet before it folds.
        film_inputs=[]
        for key in ('SurfaceUV','FilmUV'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            film_inputs.append(pin)
        renew=node('Custom',-1960,1770,description='Foam film retention under shear',
            inputs=film_inputs,output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,code="""
            float2 x=ddx(SurfaceUV),y=ddy(SurfaceUV);
            float2 a=ddx(FilmUV),b=ddy(FilmUV);
            float2 u=a*y.y-b*x.y,v=b*x.x-a*y.x;
            float square=dot(u,u)+dot(v,v);
            float roundness=2.*(u.x*v.y-u.y*v.x)/max(square,1.e-24);
            return smoothstep(.60,.88,roundness);
        """)
        link(uv,renew,'SurfaceUV')
        link(label,renew,'FilmUV')
        retention=op('Multiply',carried,renew,-1660,1680)
        trail=bubbles(label,1134)
        # Measure the two populations in the filter's linear space. This
        # is the mean red after sRGB decoding Whitecaps.py, before mips.
        red_mean=.4305381
        fine_ratio=.51/.69
        pool_mean=red_mean+(1.-red_mean)*fine_ratio*red_mean
        # Express density in the pool's existing Bubble units (Flood.cpp).
        pool_gain=1.13
        fine_share=node('Constant',-901,2217,r=fine_ratio)
        full=node('Constant',-694,2261,r=1.)
        density=node('Constant',-510,2261,r=1./(pool_mean*pool_gain))
    def foam_phase(at,y):
        mask=bubbles(at,y)
        if name=='SheetWater':
            # Blend bubble coverage. Blending UVs here would drag the
            # whole accumulated travel distance across one transition.
            mask=link(retention,op('LinearInterpolate',mask,trail,-750,y+72),'Alpha')
        scale=node('Constant2Vector',-1742,y+221,r=-3.68,g=3.12)
        cells=bubbles(op('Multiply',at,scale,-1422,y+201),y+232)
        ordinary=op('Add',op('Multiply',mask,node('Constant',-741,y,r=.69),-553,y),
            op('Multiply',cells,node('Constant',-741,y+213,r=.51),-553,y+213),-364,y+50)
        if name=='SheetWater':
            # Small bubbles occupy the remaining clear area. A carried
            # white patch stays full as the local flow phases crossfade.
            small=op('Multiply',cells,fine_share,-682,y+158)
            patch=link(small,op('LinearInterpolate',mask,full,-491,y+114),'Alpha')
            ink=op('Multiply',patch,density,-318,y+155)
            return link(carried,op('LinearInterpolate',ordinary,ink,-203,y+75),'Alpha')
        return ordinary
    lacing=blend(foam_phase(a,1393),foam_phase(b,1908),-123,1572)
    bubble=scalar('Bubble',1.64,-504,1820)
    crest=link(flow,node('Multiply',-271,1390),'A','R')
    bubbles_at_pixel=op('Multiply',lacing,bubble,-394,1570)
    link(bubbles_at_pixel,crest,'B')
    coverage=link(crest,node('Saturate',-18,1410))
    if name=='SheetWater':
        # The pool already supplies covered area. Move the bubbles
        # around that mean. Limit the brightest cell by the remaining
        # clear area, so a saturated return has no transparent holes.
        # Below pool_mean scale the filled area. Above it scale the gaps.
        area=part(flow,'R',-1278,2410)
        bare=link(area,node('OneMinus',-1090,2500))
        centre=node('Constant',-1120,2700,r=1./pool_gain)
        headroom=node('Constant',-1120,2840,r=pool_gain*pool_mean/(1.-pool_mean))
        contrast=op('Min',op('Multiply',area,bubble,-905,2360),
            op('Multiply',bare,headroom,-905,2500),-704,2430)
        grain=op('Subtract',lacing,centre,-706,2660)
        filled=op('Add',area,op('Multiply',contrast,grain,-501,2470),-281,2360)
        bounded=link(filled,node('Saturate',-89,2360))
        coverage=link(carried,op('LinearInterpolate',coverage,bounded,124,1592),'Alpha')
    link(coverage,foam,'Alpha')
    # Air in a ruptured pipe scatters ambient skylight. The transparent
    # gaps between the sheets convect at the local surface velocity.
    aeration=scalar('Atomised',0.,-840,2438)
    spray=op('Multiply',aeration,lacing,-379,2421)
    # Entrained foam scatters diffuse sky even on the lee side of a wave.
    # The falling spray has an independent forward-scattering contribution.
    sky_fraction=coverage
    if name=='SheetWater':
        # A lifted crest scatters light through the remaining clear
        # fraction. Leave the existing foam and its extinction alone.
        clear=op('Multiply',link(coverage,node('OneMinus',-1929,-2632)),
            link(dye,node('OneMinus',-1929,-2432)),-1710,-2533)
        exposed=op('Multiply',clear,link(relief,node('Saturate',-1452,-2670)),-1190,-2540)
        sky_fraction=op('Add',coverage,exposed,-948,-2545)
    airlight=op('Multiply',sky_fraction,vector('Skylight',(0.,0.,0.,1),-325,2890),97,2826)
    glints=op('Multiply',spray,vector('Scatter',(.325,.30,.286,1),-328,2674),55,2504)
    prop(op('Add',airlight,glints,244,2590),'EMISSIVE_COLOR')
    film_opacity=op('LinearInterpolate',scalar('Opacity',.52,-790,282),node('Constant',-790,380,r=1.),-607,350)
    link(light,film_opacity,'Alpha')
    fade=node('DepthFade',-241,176,fade_distance_default=6)
    if name=='SpraySheet':
        # The detached lip already carries extinction from its liquid path
        # in UV2. Only the residual mist needs the spray opacity.
        link(flow,fade,out='A')
    else:
        alpha=link(flow,node('Multiply',-647,128),'A','A')
        link(film_opacity,alpha,'B')
        link(alpha,fade)
    edge_depth=scalar('EdgeDepth',6.,-452,381)
    link(edge_depth,fade,'FadeDistance')
    holes=link(op('Multiply',op('Subtract',lacing,node('Constant',53,2761,r=.16),295,2744),node('Constant',231,3039,r=4.),630,2797),node('Saturate',894,2804))
    film=op('LinearInterpolate',node('Constant',613,2994,r=1.),holes,1028,3070)
    link(aeration,film,'Alpha')
    if name=='SpraySheet':
        # The detached lip is water between rafts of bubbles. Reserve
        # perforation for its mist. Empty UV2 leaves other spray untouched.
        inputs=[]
        for key in ('Limits','Bubbles','Edge','Holes'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            inputs.append(pin)
        lip=node('Custom',1328,3070,description='Detached liquid and mist',
            inputs=inputs,output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,code="""
            // The attached film stores height in x and zero in y.
            // Its thickness is already in the water extinction path.
            if (Limits.y <= 0.) return Holes;
            float liquid = lerp(Limits.x,Limits.y,saturate(Bubbles));
            float total = max(max(Edge,Limits.y),1.e-6);
            return saturate(Holes + (liquid - Holes*Limits.y)/total);
        """)
        link(lift,lip,'Limits')
        link(bubbles_at_pixel,lip,'Bubbles')
        link(flow,lip,'Edge','A')
        mist=op('Multiply',film,film_opacity,1048,2944)
        link(mist,lip,'Holes')
        film=lip
    # Transition from thin reflective film to turbid floodwater. Use the
    # optical path to the opaque object behind this pixel so a floating
    # timber breaks through the water while its submerged end disappears.
    pins=[]
    for key in ('Behind','FrontZ','Air','Spray','SurfaceAlpha','WetEdge','Stain','WaterColumn','LiftCm','ViewRay','BubbleExtinction','EdgeDepth'):
        pin=u.CustomInput()
        pin.set_editor_property('input_name',key)
        pins.append(pin)
    path=node('Custom',1475,2594,inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        description='Water extinction and entrained air',code="""
    float cm = clamp(Behind-FrontZ,0.,365.);
    float bulk = 1.-exp2(-cm*(.0098+.027*Stain+.011*Air));
    float foam = smoothstep(.08,.81,Air);
    float cover = saturate(WetEdge)*smoothstep(.0,4.1,cm);
    // The main sheet accounts for the submerged path once. At the
    // lip the view ray crosses a much thinner aerated layer. Clamp
    // this path at the next opaque hit, including the timber itself.
    // A leg or floating cut interrupts the path through the bubble
    // layer. Build up scattering over the same contact depth as the
    // surface film, with the original limit in deep whitewater.
    float scatter = min(.89,1.-exp2(-cm/max(.1,EdgeDepth)));
    float absorb = (bulk + (1.-bulk)*foam*scatter)*cover*WaterColumn;
    if(BubbleExtinction>0.) {
        float lip = min(cm,max(0.,LiftCm.x)/max(.29,abs(ViewRay.z)));
        float bubbles = 1.-exp2(-lip*BubbleExtinction*foam);
        absorb += (1.-absorb)*saturate(WetEdge)*bubbles;
    }
    return saturate(SurfaceAlpha + (1.-SurfaceAlpha)*absorb*(1.-saturate(Spray)));
    """)
    link(node('SceneDepth',816,2212),path,'Behind')
    link(node('PixelDepth',816,2382),path,'FrontZ')
    link(coverage,path,'Air')
    link(aeration,path,'Spray')
    link(fade,path,'SurfaceAlpha')
    link(edge_depth,path,'EdgeDepth')
    link(flow,path,'WetEdge','A')
    link(dye,path,'Stain')
    link(scalar('WaterColumn',1.,1060,2540),path,'WaterColumn')
    link(lift,path,'LiftCm')
    link(node('CameraVectorWS',1060,2892),path,'ViewRay')
    link(scalar('BubbleExtinction',0.,1060,3100),path,'BubbleExtinction')
    prop(op('Multiply',path,film,1730,2579),'OPACITY')
    if name=='SpraySheet':
        # The blend stage multiplies colour by the mean opacity. Restore
        # the part of the bubble light lost when clear water in the same
        # pixel has lower opacity. Mist contributes to both areas equally.
        pins=[]
        for key in ('Limits','Edge','Bubbles','Holes','WaterHue','Mixture'):
            pin=u.CustomInput()
            pin.set_editor_property('input_name',key)
            pins.append(pin)
        raft=node('Custom',1328,3740,description='Foam colour at mixed opacity',
            inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,code="""
            float missing = max(0., Limits.y-Limits.x)*(1.-saturate(Bubbles));
            float visible = Limits.y + max(0., Edge-Limits.y)*Holes - missing;
            return Mixture + (Mixture-WaterHue)*(missing/max(1.e-6,visible));
        """)
        link(lift,raft,'Limits')
        link(flow,raft,'Edge','A')
        link(bubbles_at_pixel,raft,'Bubbles')
        link(mist,raft,'Holes')
        link(stained,raft,'WaterHue')
        link(foam,raft,'Mixture')
        foam=raft
    prop(foam,'BASE_COLOR')
    filmRough=op('LinearInterpolate',scalar('Rough',.082,-447,2010),scalar('ReturningRough',.043,-457,1896),-264,1962)
    link(coherence,filmRough,'Alpha')
    roughness=op('LinearInterpolate',filmRough,scalar('Aerated',.39,-447,2236),-126,2097)
    prop(link(coverage,roughness,'Alpha'),'ROUGHNESS')
    prop(scalar('Specular',.25466,-180,472),'SPECULAR')
    # Refract the view of painted lines and wet reflections under a wave.
    # Use the live displaced mesh normal. Only the free surface supplies
    # a nonzero wave envelope in the second texture coordinate.
    mat.set_editor_property('refraction_method',method)
    pins=[]
    for key in ('Slope','Back','Motion','PixelZ','OpaqueZ'):
        pin=u.CustomInput()
        pin.set_editor_property('input_name',key)
        pins.append(pin)
    bend=node('Custom',-254,3311,inputs=pins,output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        description='Water surface refraction',code="""
    // Trace through the wave and the undisturbed film to the same
    // road plane. Only their difference should move a painted line.
    float3 eye = normalize(Back);
    float3 levelNormal = float3(0.,0.,1.);
    float3 n = normalize(Slope);
    float3 a = refract(-eye,levelNormal,.75019);
    float3 b = refract(-eye,n,.75019);
    float h = clamp((OpaqueZ-PixelZ)*eye.z,0.,72.);
    float3 delta = float3(b.xy/max(.22,-b.z)-a.xy/max(.22,-a.z),0.)*h;
    float3 right = normalize(float3(eye.y,-eye.x,.00001));
    float3 up = cross(right,eye);
    float2 plane = float2(dot(delta,right),dot(delta,up));
    // DistortionCommon applies field of view, aspect and a 0.00023
    // factor per buffer pixel. Convert the projected ray deviation
    // back to the material input units at this render resolution.
    float2 units = max(float2(.035,.035),ResolvedView.ViewSizeAndInvSize.xy*.00023);
    float2 uv = plane*(.5/max(24.,PixelZ));
    float active = smoothstep(.018,.58,Motion.y)*smoothstep(.0,.13,dot(n,eye));
    return clamp(uv,float2(-.011,-.014),float2(.011,.014))*active/units;
    """)
    link(link(node('VertexNormalWS',-1294,3261),node('VertexInterpolator',-920,3261)),bend,'Slope')
    link(node('CameraVectorWS',-938,3516),bend,'Back')
    link(liquid,bend,'Motion')
    link(node('PixelDepth',-1020,3665),bend,'PixelZ')
    link(node('SceneDepth',-1020,3804),bend,'OpaqueZ')
    prop(bend,'REFRACTION')
    edit.recompile_material(mat)
    assets.save_loaded_asset(mat,False)
print("Street materials saved")
