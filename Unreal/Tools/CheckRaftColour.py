"""Check the SpraySheet colour against separate clear and aerated areas. No editor required."""
from itertools import product
from pathlib import Path

source = Path(__file__).with_name('Materials.py').read_text(encoding='utf-8-sig')
sheet = source.split("for name in ['SheetWater','SpraySheet']:", 1)[1]
graph = ''.join(sheet.split())
for wire in (
    "mist=op('Multiply',film,film_opacity,1048,2944)",
    "link(mist,lip,'Holes')", "link(mist,raft,'Holes')",
    "link(coverage,foam,'Alpha')", "link(stained,raft,'WaterHue')",
    "link(foam,raft,'Mixture')", "foam=raftprop(foam,'BASE_COLOR')",
    "prop(op('Multiply',path,film,1730,2579),'OPACITY')",
    "if(Limits.y<=0.)returnHoles;",
    "floatliquid=lerp(Limits.x,Limits.y,saturate(Bubbles));",
    "floattotal=max(max(Edge,Limits.y),1.e-6);",
    "returnsaturate(Holes+(liquid-Holes*Limits.y)/total);",
):
    assert wire in graph, wire
for node in ('raft', 'lip'):
    for wire in ("link(lift,{},'Limits')", "link(flow,{},'Edge','A')", "link(bubbles_at_pixel,{},'Bubbles')"):
        assert wire.format(node) in graph

# Match the scalar form of the authored RGB calculation channel by channel.
shader = graph.split("description='Foamcolouratmixedopacity'", 1)[1].split('code="""', 1)[1].split('"""', 1)[0]
assert shader == ('floatmissing=max(0.,Limits.y-Limits.x)*(1.-saturate(Bubbles));'
                  'floatvisible=Limits.y+max(0.,Edge-Limits.y)*Holes-missing;'
                  'returnMixture+(Mixture-WaterHue)*(missing/max(1.e-6,visible));')

def sat(x):
    return min(1., max(0., x))

# Empty, mist only, contact height, clear, opaque, thin and thick liquid,
# plus vertex alpha rounded below the high endpoint and a mist surplus.
columns = [(0,0,0), (0,0,.45), (8,0,.65), (.31,.31,.31), (1,1,1),
           (0,1,1), (.028,.454,.463), (.096,.705,.724), (.45,1,1),
           (.05,.71,.707), (.02,.61,1)]
count = changed = 0
for (lo,hi,edge), holes, depth, air, bubbles, (water,foam) in product(
        columns, (0.,.32,1.), (0.,.4,1.), (0.,.39,1.),
        (0.,.125,.58381,1.,1.23), ((.012,.62),(.106,.76),(.84,.24))):
    m = sat(bubbles)
    share = sat(air*bubbles)
    mix = water + (foam-water)*share
    missing = max(0., hi-lo)*(1.-m)
    visible = hi + max(0., edge-hi)*holes - missing
    colour = mix + (mix-water)*(missing/max(1.e-6, visible))
    total = max(edge,hi,1.e-6)
    film = holes if hi<=0 else sat(holes+(lo+(hi-lo)*m-holes*hi)/total)
    alpha = depth*edge*film
    if hi <= 0:
        assert colour == mix and abs(alpha-depth*edge*holes) < 1.e-12
    else:
        # Composite each subarea independently before averaging. A fully
        # occupied patch can still have partially aerated water within it.
        fog = max(edge-hi,0.)*holes
        wet = m*hi + (1.-m)*lo
        scale = depth*edge/total
        light = fog*mix + (wet-share*hi)*water + share*hi*foam
        assert abs(alpha-scale*(wet+fog)) < 1.e-12
        assert abs(alpha*colour-scale*light) < 1.e-12
        changed += abs(alpha*(colour-mix)) > 1.e-6
    assert min(water,foam)-1.e-12 <= colour <= max(water,foam)+1.e-12
    count += 1
assert changed > 0
print(f'{count} colour and opacity controls passed, {changed} mixed cases corrected')
