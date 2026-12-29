"""Run with uv run --with numpy --with Pillow python Tools/Wakes.py 112.

Measure lossless footfall frames. Compare the road below the player to a
control region on the same road. Keep the two reruns' background variation
visible so an unrelated camera turn cannot pass for a stronger wake.
"""
from pathlib import Path
import re
import sys
import numpy as np
from PIL import Image

root = Path(__file__).resolve().parents[1]
run = root / 'Evidence' / ('Windows'+sys.argv[1])
frames = root / 'Builds' / ('Continuity'+sys.argv[1]) / 'Windows/Meatbash/Saved/Sidewalk'

def route(folder):
    log = (folder/'PackageSidewalk.log').read_text(encoding='utf-8', errors='replace')
    steps = re.findall(r'Sidewalk route [456]\.\d+ at [^\n\r]+', log)
    arm = re.findall(r'Lens motion (?:1[5-9]\d) time [^\n\r]+', log)
    if len(steps)<8 or len(arm)<40:
        raise ValueError('Missing position or camera data')
    return steps[:10], arm

a,b = route(run),route(run/'NoWake')
if a!=b:
    raise ValueError('Different camera or motion. Cannot attribute pixel differences to a wake.')
if (run/'NoWake/WakeOff.txt').read_text().strip()!='WakeStrength = 0':
    raise ValueError('Missing control setting')

def pixels(folder, i):
    with Image.open(folder/f'{i:04d}.png') as im:
        if im.size!=(1440,810):
            raise ValueError('Expected the 1440 x 810 capture')
        return np.asarray(im.convert('RGB'),dtype=np.int16)

def measure(frame):
    delta=np.abs(pixels(run/'Wakes',frame)-pixels(frames,frame)).max(axis=2)
    foot=delta[516:772,490:950]
    left=delta[516:772,25:485]
    return np.array([foot.mean(),left.mean(),(foot>=20).sum(),(left>=20).sum()])

readings=np.array([measure(i) for i in range(100,151)])
print('Absolute change at feet / left control. Pixel counts above 19 levels, 460 x 256 regions')
for start in (100,110,120,130,140):
    mean=readings[start-100:start-90].mean(axis=0)
    print(f'{(start-1)/24:4.2f}s', *np.round(mean,2))
print('All 51 frames',*np.round(readings.mean(axis=0),2))

