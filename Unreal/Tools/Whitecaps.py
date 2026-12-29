"""Bake periodic water normals and foam coverage. Tile length is 3.85 metres."""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

N=1024
out=Path(__file__).resolve().parents[1]/'Saved'/'Bake'
out.mkdir(parents=True, exist_ok=True)
rng=np.random.default_rng(1284)
u,v=np.meshgrid(np.fft.rfftfreq(N)*N,np.fft.fftfreq(N)*N)
y,x=np.mgrid[:N,:N]/N
k=np.maximum(.00001,np.hypot(u,v))

def noise(low,high,exponent=1.6,wind=0.):
    spectrum=np.fft.rfft2(rng.normal(size=(N,N)))
    spectrum*=np.exp(-(low/k)**2-(k/high)**2)*k**(-exponent)
    spectrum*=1-wind+wind*((u+.4*v)/k)**2
    z=np.fft.irfft2(spectrum)
    return z/np.std(z)

def write(name,value):
    rgb=np.round(255*np.clip(value,0,1)).astype('uint8')
    Image.fromarray(rgb).save(out/(name+'.png'))
    if name=='whitecaps':
        # The same elevations drive impact spray and the rendered puddles.
        street=out.parents[1]/'Content'/'Street'
        street.mkdir(parents=True,exist_ok=True)
        rgb[:,:,1].tofile(street/'StormDepth.bin')

# Deep water k^-4 power spectrum plus short wind ripples. Use periodic
# central differences so the normal agrees on opposite sides of the tile.
waves=noise(5,86,2,.81)+.094*noise(38,233,2,.43)
def slope(axis):
    return np.roll(waves,1,axis)-np.roll(waves,-1,axis)
dx,dy=slope(1),-slope(0)
s=.33/np.sqrt(np.mean(dx*dx+dy*dy))
unit=np.stack([dx*s,dy*s,np.ones_like(x)],axis=-1)
unit/=np.linalg.norm(unit,axis=-1,keepdims=True)
write('swell_n',.5+.5*unit)

# Warp two scales of cellular film by eddies. High frequency droplets
# collect on the edges of the larger bubbles and break up the foam front.
X=x+.022*noise(3,37)+.002*noise(31,138)
Y=y+.022*noise(3,37)+.002*noise(31,138)
def lace(count,width):
    sites=cKDTree(rng.random((count,2)),boxsize=1.)
    dist,_=sites.query(np.stack([X%1,Y%1],axis=2),k=2)
    return np.exp(-((dist[:,:,1]-dist[:,:,0])/width)**2)

breakup=noise(4,214,1.27)
film=lace(1091,.0032)*.49+lace(14227,.0013)*.33
streaks=.39+film+.21*breakup+.085*rng.normal(size=(N,N))
wet=.45+.21*noise(2,118,1.42)
speckle=.46+.2*noise(18,218,1.16)
write('whitecaps',np.stack([streaks,wet,speckle],axis=-1))
