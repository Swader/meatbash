"""Glide membrane: a thin sheet of living skin stretched between the fingers.

The mesh (Membrane.cpp, FStreet::Drape) supplies
  UV0  rest coordinates in metres (x along the chord, y along the span),
       measured on the fully open sail so texel density never smears;
  UV1  x span reach 0..1 from the body, y rib position 0..1 from the
       leading edge;
  colour R thickness (1 on the leading edge and finger ridges, 0 in the
       middle of a panel), G bone or vein line, B occlusion (1 open, 0 tucked), A slack
       (0 taut, 1 gathered).
Shading is two-sided foliage: the sun passes through the thin panels as
red subsurface light, while veins, fibre bundles and the thick ridges
stay dark against it.
"""
import unreal as u

assets = u.EditorAssetLibrary
edit = u.MaterialEditingLibrary
root = '/Game/Street/'
name = 'Membrane'
mat = (assets.load_asset(root+name) if assets.does_asset_exist(root+name) else
       u.AssetToolsHelpers.get_asset_tools().create_asset(name, root, u.Material, u.MaterialFactoryNew()))
edit.delete_all_material_expressions(mat)
# Masked: the thinnest film dithers so the scene behind shows faintly.
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
mat.set_editor_property('opacity_mask_clip_value', .3333)
mat.set_editor_property('two_sided', True)
mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)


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


def scalar(label, v, x, y):
    return node('ScalarParameter', x, y, parameter_name=label, default_value=v)


def mask(src, x, y, **channels):
    m = node('ComponentMask', x, y, **channels)
    edit.connect_material_expressions(src, '', m, '')
    return m


rest = node('TextureCoordinate', -2200, -300)
wing = node('TextureCoordinate', -2200, -100, coordinate_index=1)
vertex = node('VertexColor', -2400, 100)
tag = node('AppendVector', -2200, 100)
edit.connect_material_expressions(vertex, '', tag, 'A')
edit.connect_material_expressions(vertex, 'A', tag, 'B')
time = node('Time', -2200, 300)
air = scalar('Airflow', 0., -2200, 420)
vein_scale = scalar('VeinScale', 1., -2200, 520)

# Shared pattern library. Custom nodes cannot declare functions, so the
# helpers live in a struct. Everything is evaluated in rest metres.
LIB = r"""
struct FWebSkin {
    float2 Hash(float2 p) {
        p = float2(dot(p,float2(127.1,311.7)), dot(p,float2(269.5,183.3)));
        return frac(sin(p)*43758.5453);
    }
    float Noise(float2 p) {
        float2 i = floor(p), f = frac(p);
        float2 w = f*f*(3.-2.*f);
        float a = Hash(i).x, b = Hash(i+float2(1,0)).x, c = Hash(i+float2(0,1)).x, d = Hash(i+float2(1,1)).x;
        return lerp(lerp(a,b,w.x), lerp(c,d,w.x), w.y);
    }
    // Distance to the nearest cell wall: a branching vessel network.
    float Walls(float2 p) {
        float2 i = floor(p), f = frac(p);
        float d1 = 8., d2 = 8.;
        [unroll] for (int y = -1; y <= 1; y++) [unroll] for (int x = -1; x <= 1; x++) {
            float2 g = float2(x,y);
            float2 r = g + .15 + .7*Hash(i+g) - f;
            float d = dot(r,r);
            if (d < d1) { d2 = d1; d1 = d; } else if (d < d2) { d2 = d; }
        }
        return sqrt(d2) - sqrt(d1);
    }
    // Vessels run from the body toward the free edge. Stretch the cells
    // along the span (y) so the network reads as radiating branches.
    float Vessels(float2 m, float scale) {
        // Trunk vessels run out along the span and fork as they go; side
        // branches join them. Long thin cells give the forking, a warped
        // ridge along the span gives the trunks.
        float2 warp = m + float2(.16*Noise(m*float2(1.7,2.3)) + .05*Noise(m*7.) + .015*Noise(m*23.), .04*Noise(m*5.+7.3));
        // A few wandering trunks, thicker near the body, thinning outward.
        float trunkPhase = warp.x*3.2*scale + 1.4*Noise(float2(warp.x*1.5, warp.y*.9));
        float trunk = 1. - abs(frac(trunkPhase) - .5)*2.;
        float wt = max(fwidth(trunkPhase)*2., .001);
        float trunkWidth = lerp(.075, .03, saturate(m.y*.9));
        float trunks = smoothstep(1. - trunkWidth - wt, 1. - .01, trunk) * smoothstep(.2, .6, Noise(warp*float2(1.3,2.5)+2.7));
        // Branches: cell walls of long, warped cells; only some walls carry
        // a vessel, so the network forks instead of tiling.
        float2 big = warp*float2(9.,3.2)*scale;
        float2 fine = warp*float2(30.,12.)*scale;
        float wBig = max(fwidth(big.x)+fwidth(big.y), .02);
        float wFine = max(fwidth(fine.x)+fwidth(fine.y), .02);
        float branch = (1. - smoothstep(.0, .035 + .8*wBig, Walls(big))) * smoothstep(.35, .8, Noise(warp*float2(5.,2.)));
        float cap = (1. - smoothstep(.0, .025 + .8*wFine, Walls(fine))) * (1. - smoothstep(.12, .45, wFine)) * Noise(warp*13.);
        return saturate(trunks + .75*branch + .3*cap);
    }
    // Collagen bundles follow the span; they fade before they alias.
    float Fibres(float2 m) {
        float phase = m.x*210. + 6.*Noise(m*float2(14.,3.));
        float w = fwidth(phase);
        float f = .5 + .5*sin(phase);
        return lerp(f, .5, saturate(w*.35));
    }
    // Muscle bundles radiate from the body toward the free edge, coarse
    // enough to read from the gameplay camera.
    float Bundles(float2 m) {
        float phase = m.x*26. + 2.2*Noise(m*float2(2.,.8)) + .6*Noise(m*float2(9.,3.));
        float w = fwidth(phase);
        float f = .5 + .5*sin(phase);
        f = pow(f, 1.6);
        return lerp(f, .45, saturate(w*.5));
    }
    // Skin relief in millimetres.
    float Relief(float2 m, float2 wing, float4 tag, float scale) {
        float thick = tag.x, slack = tag.w;
        // Tension creases fan out where the sheet is sewn to the body and
        // the finger ridges. They run along the pull, across the chord.
        float anchor = saturate(1. - wing.x*5.) + .45*tag.y;
        float crease = sin(m.x*55. + 3.*Noise(m*float2(4.,14.))) * Noise(m*float2(9.,2.));
        float ripple = sin(m.x*21. + m.y*6. + 3.*Noise(m*4.));
        float h = .7*Vessels(m, scale)*(1. - .6*thick)
                + .08*Fibres(m)
                + (.35 + .5*thick)*Bundles(m)
                + .3*anchor*crease*(1. - .5*slack)
                + 1.4*slack*ripple
                + .3*Noise(m*45.) + .15*Noise(m*120.);
        return h;
    }
};
FWebSkin S;
"""

colour = shader([(rest, 'M'), (wing, 'W'), (tag, 'T'), (vein_scale, 'Scale')], LIB + r"""
float thick = saturate(T.x), bone = saturate(T.y), tuck = saturate(T.z), slack = saturate(T.w); float wet = .6;
float vessel = S.Vessels(M, Scale);
float blot = S.Noise(M*11.)*.6 + S.Noise(M*37.)*.4;
// A pale, slightly bluish-pink film between the fingers; the ridges are
// dark, dense red muscle; vessels read as purple-red threads.
float3 film = lerp(float3(.17,.026,.026), float3(.24,.04,.036), blot);
// Thin stretched patches go paler and slightly violet, like a bat wing.
film = lerp(film, float3(.26,.045,.07), .3*S.Noise(M*float2(3.,5.)+4.1));
// The attachment and the leading edge are the body's own raw muscle.
float3 muscle = lerp(float3(.20,.025,.022), float3(.29,.04,.032), blot);
float3 c = lerp(film, muscle, smoothstep(.1,.75,thick));
// Fibre direction: bundles striate the flesh, strongest where it is thick.
float bundle = S.Bundles(M);
c *= lerp(1., lerp(.62, 1.08, bundle), .45 + .5*thick);
c = lerp(c, float3(.12,.015,.04), vessel*(1. - .6*thick)*.85);
// Struts and the leading edge are dense, dark ridges.
c = lerp(c, float3(.11,.016,.014), bone*.7);
// Tucked against the body and the struts: cavity occlusion.
c *= lerp(.32, 1., tuck);
// A gathered fold is thicker and darker.
c *= 1. - .25*slack;
// The wet film darkens the albedo slightly.
c *= 1. - .18*wet;
return float4(c, vessel);
""", -1500, -400, 'Membrane colour')

transmit = shader([(rest, 'M'), (tag, 'T'), (colour, 'C'), (vein_scale, 'Scale')], LIB + r"""
float thick = saturate(T.x), bone = saturate(T.y), slack = saturate(T.w);
float vessel = C.w;
// Light through the thin panel is a saturated blood red, warmer where
// the sheet is stretched thinnest. Vessels, ridges and gathered folds
// block it, so the network shows as dark lines against the sun.
float thin = pow(saturate(1. - thick), 1.6) * (1. - .55*slack);
float3 glow = lerp(float3(.70,.045,.03), float3(1.,.17,.09), thin*thin);
float block = saturate(.92*vessel + .9*bone);
float fibre = lerp(.8, 1., S.Fibres(M)) * lerp(.7, 1.05, S.Bundles(M));
float mottle = lerp(.7, 1.1, S.Noise(M*float2(4.,7.)+1.3));
return float4(glow*thin*(1. - block)*fibre*mottle*1.2, 0.);
""", -1500, 0, 'Membrane transmission', u.CustomMaterialOutputType.CMOT_FLOAT3)

finish = shader([(rest, 'M'), (wing, 'W'), (tag, 'T'), (vein_scale, 'Scale')], LIB + r"""
// Derivative of the relief over the rest coordinates. UV0 x follows the
// tangent, so this is a tangent-space normal.
float e = .0015;
float h0 = S.Relief(M, W, T, Scale);
float hx = S.Relief(M + float2(e,0), W, T, Scale);
float hy = S.Relief(M + float2(0,e), W, T, Scale);
float k = .0011/e;
float3 n = normalize(float3(-(hx-h0)*k, -(hy-h0)*k, 1.));
float thick = saturate(T.x), wet = .6, slack = saturate(T.w);
// Wet living tissue: a tight highlight on the film, a little broader on
// the ridges and in the gathered folds.
float rough = lerp(.46, .6, thick*.6 + slack*.4) - .06*wet;
// Wet patches hold a tight gloss; the rest is satin tissue, not plastic.
// Moist, not plastic: small wet patches only.
rough = lerp(rough, .3, smoothstep(.62, .85, S.Noise(M*6.+3.1)));
rough += .06*S.Noise(M*23.) - .03;
return float4(n, saturate(rough));
""", -1500, 400, 'Membrane relief')

flutter = shader([(rest, 'M'), (wing, 'W'), (tag, 'T'), (time, 'Time'), (air, 'Air')], r"""
// Airflow travels aft across the free panels. The ridges and the seam
// against the body do not move. Centimetres along the vertex normal.
float edge = smoothstep(.25, 1., W.x) * (1. - saturate(T.x)) * (1. - .7*saturate(T.w));
float wave = sin(Time*31. - M.x*11. + M.y*3.) + .45*sin(Time*47. - M.x*23. - M.y*5.);
return wave*edge*Air*.55;
""", -1500, 800, 'Membrane flutter', u.CustomMaterialOutputType.CMOT_FLOAT1)

rgb = mask(colour, -900, -400, r=True, g=True, b=True, a=False)
nrm = mask(finish, -900, 400, r=True, g=True, b=True, a=False)
rough = mask(finish, -900, 520, r=False, g=False, b=False, a=True)
normal_ws = node('VertexNormalWS', -1200, 900)
offset = node('Multiply', -900, 820)
edit.connect_material_expressions(flutter, '', offset, 'A')
edit.connect_material_expressions(normal_ws, '', offset, 'B')

output(rgb, 'BASE_COLOR')
output(nrm, 'NORMAL')
output(rough, 'ROUGHNESS')
output(node('Constant', -900, 620, r=.35), 'SPECULAR')
# Thin film: opacity falls to about 0.55 where the sheet is thinnest and
# unfolded; dense flesh, struts and gathered folds stay solid.
film_alpha = shader([(tag, 'T')], r'''
float thin = pow(saturate(1. - T.x*1.6), 1.5) * (1. - saturate(T.w)*1.5);
float alpha = 1. - .45*saturate(thin);
// Interleaved gradient noise, rotated each frame so TSR resolves the
// dither into a faint see-through film. Clip value is 1/3.
float2 px = Parameters.SvPosition.xy + float(View.StateFrameIndexMod8)*float2(32.665, 11.815);
float n = frac(52.9829189*frac(dot(px, float2(.06711056, .00583715))));
return alpha + n - .5;
''', -1500, 1100, 'Membrane film opacity', u.CustomMaterialOutputType.CMOT_FLOAT1)
output(film_alpha, 'OPACITY_MASK')
output(node('Constant', -900, 680, r=0.), 'METALLIC')
output(transmit, 'SUBSURFACE_COLOR')
output(offset, 'WORLD_POSITION_OFFSET')
edit.recompile_material(mat)
if not assets.save_loaded_asset(mat, False):
    raise RuntimeError('Membrane material was not saved')
print('Saved glide membrane material')
