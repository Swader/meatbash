"""Build the breakable glazing independently of the shopfront atlas."""
from pathlib import Path
import unreal as u

satin=(Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir())) / 'Tools' / 'ShopSatin.ush').read_text(encoding='utf-8')

assets = u.EditorAssetLibrary
edit = u.MaterialEditingLibrary
root, name = '/Game/Street/', 'FracturedGlass'
glass = (assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
         u.AssetToolsHelpers.get_asset_tools().create_asset(name,root,u.Material,u.MaterialFactoryNew()))
# Rebuilding an existing graph recompiles it after each property edit.
# Enable thin transmission only once its required output exists.
glass.set_editor_property('shading_model',u.MaterialShadingModel.MSM_DEFAULT_LIT)
edit.delete_all_material_expressions(glass)
glass.set_editor_property('blend_mode',u.BlendMode.BLEND_TRANSLUCENT)
glass.set_editor_property('translucency_lighting_mode',u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
glass.set_editor_property('screen_space_reflections',True)
# Both faces and the bevels exist in the mesh. Keep one optical
# interface per ray and take the normal from the moving fragment.
glass.set_editor_property('two_sided',False)
glass.set_editor_property('output_translucent_velocity',True)
glass.set_editor_property('tangent_space_normal',True)

def expr(kind,x,y,**parameters):
    n=edit.create_material_expression(glass,getattr(u,'MaterialExpression'+kind),x,y)
    for k,v in parameters.items():
        n.set_editor_property(k,v)
    return n

def output(n,property_name):
    if not edit.connect_material_property(n,'',getattr(u.MaterialProperty,'MP_'+property_name)):
        raise RuntimeError(property_name)

def wire(start,end,pin):
    if not edit.connect_material_expressions(start,'',end,pin):
        raise RuntimeError(pin)

# Thin Translucent already handles the glass interfaces and the
# longer path through glass at grazing angles. Opacity is the film
# of dirt and chips on top. The rough lips override both parameters.
def color(label,y,value):
    return expr('VectorParameter',-600,y,parameter_name=label,default_value=u.LinearColor(*value,1.))

# On shop caps UV1 is position in the cap plane, UV2 the two
# distances to cuts through corner zero. UV3 packs that corner's
# barycentric weight and the negative width of the chipped band.
# Split sides share UV1. Their UV3 stores negative width and cut length.
inputs=[]
for key in ('CutXY','EndDistance','CutFan','FromTip','SheetNormal'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',key)
    inputs.append(pin)
fracture=expr('Custom',-985,-395,inputs=inputs,description='Coverage and slope of physical fracture in cm',
    output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,code="""
    // This triangle's only other cut is opposite corner zero.
    // Divide projected area by edge length to recover its altitude.
    float2 dx=ddx(CutXY),dy=ddy(CutXY);
    float2 across=ddx(CutFan.x)*dy-ddy(CutFan.x)*dx;
    float det=dx.x*dy.y-dx.y*dy.x;
    float h=abs(det)*rsqrt(max(1.e-16,dot(across,across)));
    float3 gap=float3(EndDistance,CutFan.x*h);
    float3 gx=float3(ddx(EndDistance),ddx(CutFan.x)*h);
    float3 gy=float3(ddy(EndDistance),ddy(CutFan.x)*h);
    float3 footprint=max(abs(gx)+abs(gy),.0001);
    // Integrate the band over one pixel. A missing band on a pane,
    // a lip or a grit mesh covers zero, even at grazing incidence.
    float w=max(0.,-CutFan.y);
    float3 outside=saturate(.5-gap/footprint);
    float3 amount=saturate((w-gap)/footprint+.5)-outside;
    // The cut rolls from the 45 degree split to the flat cap across
    // the existing chipped width. Its integrated fall is w/2 at most.
    // Average that linear slope over the part of the pixel on this cap.
    float3 mid=.5*(max(0.,gap-.5*footprint)+min(w,gap+.5*footprint));
    float3 roll=amount*saturate(1.-mid/max(w,.0001))/max(.5,1.-outside);
    // Invert the projected YZ basis. Gap grows into the pane and both
    // cap UV axes decrease along Y and Z, so its gradient in YZ gives
    // the outward slope in tangent space. The cap winding may flip.
    float2 g=float2(dot(roll,gx),dot(roll,gy));
    float2 slope=float2(g.x*dy.y-g.y*dx.y,g.y*dx.x-g.x*dy.x);
    slope*=sign(det)*rsqrt(max(1.e-16,max(det*det,dot(slope,slope))));
    // Microchips cluster along a crack and thin out toward intact glass.
    // The projected slope integrates the taper across a pixel. Vary only
    // scatter, so the two faces still meet at the measured bevel normal.
    // Use the same coordinates on both faces and across the fan seams.
    float2 cell=CutXY/3.;
    float2 knot=floor(cell);
    float4 seed=(knot.x+float4(0.,1.,0.,1.))*.1031+(knot.y+float4(0.,0.,1.,1.))*.11369;
    float4 grain=frac(seed);
    grain=frac((grain*grain)*(grain+19.19)*31.);
    float2 t=frac(cell);
    t=t*t*(3.-2.*t);
    float crush=lerp(lerp(grain.x,grain.y,t.x),lerp(grain.z,grain.w,t.x),t.y);
    // At distance use average scatter rather than flickering flecks.
    float span=max(dot(dx,dx),dot(dy,dy));
    crush=lerp(crush,.5,smoothstep(2.25,9.,span));
    // A surviving sample already belongs to this cap. Integrate the
    // crushed strip over its share of the pixel, as for the normal.
    // The full bevel scatters light, even where the slope runs out.
    // Extra crushed facets near the lip hide more of the view.
    float3 broken=amount/max(.5,1.-outside);
    float3 frost=lerp(broken,roll,.35)*(.55+.45*crush);
    float scatter=max(frost.x,max(frost.y,frost.z));
    // The impact powders a cluster of short branches across each
    // tip. FromTip is zero only at the two original cuts' intersection.
    // Its gradient measures the distance to the opposite edge. Limit
    // the crushed zone by the real thickness and length of this wedge.
    float2 edge=ddx(FromTip)*dy-ddy(FromTip)*dx;
    float altitude=abs(det)*rsqrt(max(1.e-16,dot(edge,edge)));
    // The projected YZ map is a line on a split. Use the cut length
    // for the tip gradient and the same grain as the adjoining lip.
    // Preserve the actual bisector normals across its thickness.
    if (CutFan.x < 0. && CutFan.y > 0.) {
        w=-CutFan.x;
        altitude=CutFan.y;
        scatter=.55+.45*crush;
        slope=0.;
    }
    float reach=min(.62*altitude,(10.+9.*crush)*w);
    float radius=FromTip*altitude;
    float blur=min(.28*altitude,.5*altitude*fwidth(FromTip));
    float inner=max(.01,.27*reach-blur);
    float powder=1.-smoothstep(inner,max(inner+.01,reach+blur),radius);
    // Keep unmarked caps and the open centre of every wedge clear,
    // including the zero-area limit at grazing incidence.
    powder*=1.-smoothstep(.39,.64,FromTip);
    scatter=max(scatter,powder*(.76+.24*crush)*saturate(1000.*w));
    float3 lip=normalize(float3(slope,1.));
    // Both shop caps keep the fitted pane's UV0 and tangent frame.
    // Replace its film with the bevel normal across the broken area.
    if (CutFan.y < 0.) {
        float3 sheet=normalize(SheetNormal*float3(.042,.042,1.));
        float removed=saturate(max(powder,max(broken.x,max(broken.y,broken.z))));
        lip=normalize(lerp(sheet,lip,removed));
    }
    return float4(scatter,lip);
""")
uv=[expr('TextureCoordinate',-1320,-750+i*175,coordinate_index=i) for i in range(4)]
for channel,key in enumerate(('CutXY','EndDistance','CutFan'),1):
    wire(uv[channel],fracture,key)
if not edit.connect_material_expressions(expr('VertexColor',-1320,-50),'A',fracture,'FromTip'):
    raise RuntimeError('No glass impact corner input')
film=expr('TextureSample',-1320,125,texture=assets.load_asset(root+'grit_n'),
          sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
wire(uv[0],film,'UVs')
wire(film,fracture,'SheetNormal')
coverage=expr('ComponentMask',-770,-395,r=True,g=False,b=False,a=False)
normal=expr('ComponentMask',-770,-215,r=False,g=True,b=True,a=True)
wire(fracture,coverage,'')

# Spall6/7 have flat, separate vertices at the ends of each prism.
# The sheet faces are perpendicular to local Z. Read this axis before
# the instance tumbles or its gauge is applied, then send one scalar.
pin=u.CustomInput()
pin.set_editor_property('input_name','SheetNormal')
side=expr('Custom',-1070,-1570,inputs=[pin],description='Cut sides of the glass prism',
          output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
          code='return 1.-step(.5,abs(SheetNormal.z));')
wire(expr('PreSkinnedNormal',-1330,-1570),side,'SheetNormal')
rim=expr('VertexInterpolator',-790,-1570)
wire(side,rim,'')
chip=expr('Multiply',-590,-1580)
wire(rim,chip,'A')
wire(expr('ScalarParameter',-850,-1730,parameter_name='Prism',default_value=0.),chip,'B')
cut=expr('Max',-350,-1530)
wire(coverage,cut,'A')
wire(chip,cut,'B')
wire(fracture,normal,'')
output(normal,'NORMAL')

# A released shop cap retains its UV0 and the negative width in UV3.y.
# The same sheet film lies under the cuts. Thin transmission already
# supplies the glass reflection, so do not bake another Fresnel into it.
pin=u.CustomInput()
pin.set_editor_property('input_name','FrontUV')
mark=expr('Custom',-1070,590,inputs=[pin],description='Satin glass safety band',code=satin,
          output_type=u.CustomMaterialOutputType.CMOT_FLOAT1)
wire(uv[0],mark,'FrontUV')
inputs=[]
for key in ('CutFan','MaskAmount','SheetFilm','SheetGrain','Haze','Grain'):
    pin=u.CustomInput()
    pin.set_editor_property('input_name',key)
    inputs.append(pin)
coat=expr('Custom',-770,600,inputs=inputs,description='Shop cap finish',
          output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,code="""
    // A fresh split retains its edge transmission and roughness.
    // Only the crushed share scatters. No shop dirt or safety mark.
    if (CutFan.x < 0. && CutFan.y > 0.) return float4(1.,0.,0.,Grain);
    if (CutFan.y >= 0.) return float4(0.,0.,Haze,Grain);
    float stamp=.71*MaskAmount;
    return float4(1.,stamp,max(SheetFilm,stamp),max(SheetGrain,.81*stamp));
""")
wire(uv[3],coat,'CutFan')
wire(mark,coat,'MaskAmount')
for i,(key,value) in enumerate((('SheetFilm',.16),('SheetGrain',.14),('Haze',.012),('Grain',.043))):
    wire(expr('ScalarParameter',-1080,755+149*i,parameter_name=key,default_value=value),coat,key)

def coat_channel(i):
    node=expr('ComponentMask',-560,604+i*125,r=i==0,g=i==1,b=i==2,a=i==3)
    wire(coat,node,'')
    return node

def band(plain,split,y,alpha=cut,x=-275):
    blend=expr('LinearInterpolate',x,y)
    wire(plain,blend,'A')
    wire(split,blend,'B')
    wire(alpha,blend,'Alpha')
    return blend

# A chip changes top-layer scatter and roughness. The surviving cap
# still transmits through the same ply. Thin Translucent applies the
# oblique path length, and splitGlass sets Through on the deep cut.
wire(band(color('Through',-900,(.98,.993,.988)),color('LipThrough',-1040,(.63,.78,.73)),-888,chip),
     expr('ThinTranslucentMaterialOutput',-50,-850),'TransmittanceColor')
face=band(color('Scatter',-490,(.055,.084,.093)),color('Smoke',-1250,(.056,.085,.098)),
          -1100,coat_channel(0),-420)
face=band(face,expr('Constant3Vector',-590,-1410,constant=u.LinearColor(.68,.65,.56,1.)),
          -1340,coat_channel(1),-212)
output(band(face,
            color('LipScatter',-320,(.68,.81,.795)),-425),'BASE_COLOR')
output(band(coat_channel(3),
            expr('Constant',-590,94,r=.27),-80),'ROUGHNESS')
output(expr('Constant',-275,104,r=.53),'SPECULAR')
output(band(coat_channel(2),
            expr('ScalarParameter',-590,411,parameter_name='LipHaze',default_value=.82),262),'OPACITY')
glass.set_editor_property('shading_model',u.MaterialShadingModel.MSM_THIN_TRANSLUCENT)
# The two grit meshes use the same thin glass in instanced batches.
edit.set_base_material_usage(glass,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
edit.recompile_material(glass)
if not assets.save_loaded_asset(glass,False):
    raise RuntimeError('FracturedGlass did not save')
u.log('Glazing graph saved with thin transmission and specular reflections')
