"""Print original wrap labels for the products stocked on Bell Street."""
from pathlib import Path
from random import Random
from PIL import Image, ImageDraw, ImageFont

out = Path(__file__).resolve().parents[1] / 'Saved' / 'Bake'
out.mkdir(parents=True, exist_ok=True)
page = Image.new("RGB", (2048, 2048))
products = [
    ('BELL', 'Whole tomatoes', '9c2414 f2dcac 452f21'),
    ('LARK', 'Lemon tonic', 'e2ae42 293c4a f6edc2'),
    ('HARBOR', 'Smoked fish', '154559 e5dcc5 b3321e'),
    ('ORCHARD', 'Pressed apples', '486133 e6d9bb cc5321'),
    ('ROOK', 'Coffee', '412826 f6d892 c27b39'),
    ('FIELD', 'Brown rice', 'e8d4a9 604c32 607049'),
    ('ONE', 'Spring water', '275777 e8ece6 8abdc0'),
    ('WEST', 'Cranberry', '642034 fce2c4 bd7d55'),
    ('TIDE', 'Seltzer', '75a8aa 143144 e5ddca'),
    ('UNION', 'Black beans', '2b3538 e4cf9f 994d30'),
    ('ELM', 'Rolled oats', 'ab712d fbeccb 4e3620'),
    ('DOCK', 'Ginger beer', '436855 f3d899 212a26'),
    ('PARK', 'Tomato soup', 'b93720 f7e1b5 3c4932'),
    ('GRIST', 'Fine flour', 'e3dac6 384666 a03a25'),
    ('ASH', 'Roasted barley', '292823 d5ae79 7a463a'),
    ('CITRUS', 'Blood orange', 'd26023 f8e1ae 586025'),
]
font_dir = Path('C:/Windows/Fonts')
for tile in range(64):
    rng = Random(1976+tile)
    # Five dry goods, five preserved foods and six bottled drinks.
    index = (4,5,10,13,14,0,2,9,12,3,1,6,7,8,11,15)[tile%16]
    name, title, inks = products[index]
    base, ink, accent = ['#'+v for v in inks.split()]
    paper = Image.new('RGB',(256,256),base)
    d = ImageDraw.Draw(paper)
    def line(label, y, size, face, color):
        font = ImageFont.truetype(str(font_dir/(face+'.ttf')),size)
        d.text((128,y),label,font=font,anchor='mm',fill=color)
    mode = tile//16
    if mode == 0:
        d.ellipse((41,44,215,217),fill=accent,outline=ink,width=4)
        d.ellipse((50,53,206,208),fill=base,outline=ink,width=1)
    if mode == 1:
        for i in range(-2,3):
            y=184+7*i
            d.polygon([(0,y),(256,y-64),(256,y-61),(0,y+3)],fill=accent)
    if mode == 2:
        for i in range(20,239,8):
            d.line((i,20,i,236),fill=accent,width=2)
        d.rectangle((19,43,237,211),fill=base,outline=ink,width=3)
    if mode == 3:
        d.polygon([(128,18),(228,128),(128,238),(28,128)],fill=accent)
        d.polygon([(128,37),(218,128),(128,219),(38,128)],fill=base)
    for y in [12,235]:
        d.rectangle((0,y,255,y+8),fill=accent)
        d.line((0,y+4,255,y+4),width=2,fill=ink)
    d.rectangle((29,86,227,153),fill=base)
    if mode == 1:
        d.rectangle((45,150,211,172),fill=base)
    line(name,119,min(55,228//len(name)),['georgiab','arialbi','impact','arialbd'][mode],ink)
    line(title.upper(),163,13,'arialbd',ink)
    line('BELL ST.',69,14,'consolab',ink)
    line('NET WT   12 OZ',218,11,'consolab',ink)
    # Fine print and machine bars wrap round to the back of a bottle.
    for y in range(46,189,4):
        d.line((18,y,18+rng.randrange(9,24),y),fill=ink,width=2)
    d.rectangle((213,158,242,219),fill='#e8dfd1')
    for x in range(216,241,3):
        d.line((x,161,x,216),fill='#302f27',width=rng.randrange(1,3))
    # Leave an unprinted cap patch along the trim.
    d.rectangle((6,6,24,17),fill='#b4aea0' if tile%3 else accent)
    page.paste(paper,((tile%8)*256,(tile//8)*256))
page.save(out / 'Grocery.png')
print('Printed 64 grocery labels.')

