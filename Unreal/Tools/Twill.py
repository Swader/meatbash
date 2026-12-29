"""Weave a repeating 2/2 twill for taxi, bus and van seats."""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

out = Path(__file__).resolve().parents[1] / 'Saved' / 'Bake'
out.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(4362)
n = 512
y, x = np.mgrid[:n, :n] / 8.
# Warp and weft cross every two threads. Vary yarn dye and polish
# independently, with slower changes where a passenger wore the cloth.
u, v = np.floor(x), np.floor(y)
warp = (u-v) % 4 < 2
fiber = np.where(warp, np.sin(np.pi*(x-u)), np.sin(np.pi*(y-v)))
yarn = np.where(warp, rng.normal(.84,.047,64)[u.astype(int)], rng.normal(1.,.049,64)[v.astype(int)])
nap = rng.normal(0., .05, x.shape)
wear = gaussian_filter(nap, 14., mode='wrap')
wear /= wear.std()
dye = np.array([202.,177.,150.])
shade = (.76+.23*fiber)*yarn + nap + .039*wear
height = .86*fiber + .14*yarn + .41*nap
dx = np.roll(height,1,1)-np.roll(height,-1,1)
dy = np.roll(height,-1,0)-np.roll(height,1,0)
normal = np.stack((dx,dy,np.ones_like(x)),axis=-1)
normal /= np.linalg.norm(normal,axis=-1,keepdims=True)
for name, data in [('Twill',shade[...,None]*dye),('Twill_n',127.5*(1+normal))]:
    Image.fromarray(np.clip(np.round(data),0,255).astype('uint8')).save(out/(name+'.png'))

