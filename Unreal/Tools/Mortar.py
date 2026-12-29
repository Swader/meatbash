"""Measure mortar joints for physical fracture from the Bell Street loft scan."""
import argparse
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.signal import find_peaks

def measure(source):
    pixels = np.asarray(Image.open(source).convert('RGB'), dtype=np.float64)
    h, w, _ = pixels.shape
    # A bed is visible on the piers even when glass fills the bay.
    # Clay is redder than lime. Emphasise the green and blue channels.
    red, green, blue = np.moveaxis(pixels, 2, 0)
    lime = .7 * green + .6 * blue - .3 * red
    pier = np.abs((np.arange(w) * 6 / w + .5) % 1 - .5) < .17
    beds, _ = find_peaks(lime[:, pier].mean(axis=1), distance=5, prominence=8)
    if not 100 <= len(beds) <= 125:
        raise ValueError(f'Check the loft texture. Found {len(beds)} mortar beds')
    # The brick returns are separate on each course. Retain the actual
    # location of each strong joint, including irregular half bricks.
    rows = []
    for top, bottom in zip(beds, np.r_[beds[1:], h + beds[0]]):
        strip = lime[np.arange(top + 2, bottom - 1) % h]
        head = np.median(strip, axis=0)
        contrast = head - (np.roll(head, 3) + np.roll(head, -3)) / 2
        seams, _ = find_peaks(contrast, distance=15, height=9, prominence=13)
        rows.append((top, seams))
    return w, h, rows

def write_header(source, destination):
    w, h, rows = measure(source)
    beds = []
    joints = []
    for y, row in rows:
        beds.append(f'    {{{y}, {len(joints)}}},')
        joints.extend(row)
    beds.append(f'    {{{rows[0][0]+h}, {len(joints)}}},')
    if len(joints) > 65535 or max(w, h*2) > 65535:
        raise ValueError('Texture exceeds the joint index range')
    lines = [
        '// Measured by Tools/Mortar.py from loft.webp. Coordinates are texel centres.',
        'namespace LoftMortar {',
        f'constexpr int Width={w}, Height={h};',
        'struct FCourse { uint16 Top,First; };',
        'constexpr FCourse Courses[]={', *beds, '};',
        'constexpr uint16 Heads[]={',
    ]
    for _, row in rows:
        if len(row):
            lines.append('    ' + ','.join(map(str, row)) + ',')
    lines.extend(['};', '}', ''])
    destination.write_text('\n'.join(lines), encoding='utf-8')
    print(f'{len(rows)} courses, {len(joints)} head joints')

if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('loft', type=Path)
    target = Path(__file__).resolve().parents[1] / 'Source/Meatbash/LoftMortar.inl'
    write_header(args.parse_args().loft, target)

