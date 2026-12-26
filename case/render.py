"""Renders the case with the boards in it: writes preview.png, or all views into a folder.

    pip install manifold3d numpy pillow
    python3 render.py [folder]
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image
def render(tris,ax,az,out,W=1300):
    ca,sa,cz,sz=np.cos(ax),np.sin(ax),np.cos(az),np.sin(az)
    M=np.array([[1,0,0],[0,ca,-sa],[0,sa,ca]])@np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])
    T=np.concatenate([t for t,_ in tris])@M.T; C=np.concatenate([np.tile(c,(len(t),1)) for t,c in tris]).astype(float)
    lo=T.reshape(-1,3).min(0); hi=T.reshape(-1,3).max(0); k=(W-40)/(hi[0]-lo[0]); H=int((hi[1]-lo[1])*k)+40
    z=np.full((H,W),-1e9); im=np.full((H,W,3),245.)
    N=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); N/=np.maximum(np.linalg.norm(N,axis=1,keepdims=True),1e-9); L=np.array([-.35,.45,.82]); sh=.35+.65*np.clip(N@L,0,1)
    for t,n,c,s in zip(T,N,C,sh):
        if n[2]<=1e-4: continue
        x=(t[:,0]-lo[0])*k+20; y=H-20-(t[:,1]-lo[1])*k; x0,x1=int(max(x.min(),0)),int(min(x.max()+1,W-1)); y0,y1=int(max(y.min(),0)),int(min(y.max()+1,H-1))
        d=(y[1]-y[2])*(x[0]-x[2])+(x[2]-x[1])*(y[0]-y[2])
        if abs(d)<1e-9: continue
        X,Y=np.meshgrid(np.arange(x0,x1+1),np.arange(y0,y1+1)); a=((y[1]-y[2])*(X-x[2])+(x[2]-x[1])*(Y-y[2]))/d; b=((y[2]-y[0])*(X-x[2])+(x[0]-x[2])*(Y-y[2]))/d; g=1-a-b
        zz=a*t[0,2]+b*t[1,2]+g*t[2,2]; w=z[y0:y1+1,x0:x1+1]; m=(a>=-1e-3)&(b>=-1e-3)&(g>=-1e-3)&(zz>w); w[m]=zz[m]; im[y0:y1+1,x0:x1+1][m]=c*s
    Image.fromarray(im.clip(0,255).astype('uint8')).save(out)


def tri(solid):
    m = solid.to_mesh()
    return np.asarray(m.vert_properties)[:, :3][np.asarray(m.tri_verts)].astype(float)


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    import case as c
    here = Path(__file__).resolve().parent
    f, b = (tri(c.front()), (90, 130, 200)), (tri(c.back()), (200, 205, 215))
    boards = [(tri(v), (40, 40, 45) if k == 'glass' else (190, 80, 60) if k.startswith('speaker ') and k[8:].isdigit() else (60, 150, 90))
              for k, v in c.dummy().items()]
    r = np.radians
    if len(sys.argv) < 2:
        render([f, b] + boards, r(-35), r(-20), here / 'preview.png')
    else:
        out = Path(sys.argv[1])
        out.mkdir(parents=True, exist_ok=True)
        render([f, b] + boards, r(-35), r(-20), out / 'front.png')
        render([f], np.pi + r(-25), r(15), out / 'front_inside.png')
        render([(tri(c.fit_test(c.front())), (90, 130, 200))], np.pi + r(-25), r(15), out / 'fit_test_inside.png')
        render([b] + boards, r(-45), r(-25), out / 'back_inside.png')
        render([f, b] + boards, r(-70), r(-65), out / 'right.png')
        render([f, b] + boards, np.pi + r(30), r(20), out / 'rear.png')
