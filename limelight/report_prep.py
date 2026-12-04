import sys; sys.path.insert(0,'limelight')
import numpy as np, pandas as pd
from dataclasses import replace
from vision_model import *

RUNS=[('Old blue (12/02)','vision_tuner_20261202_155644','BLUE'),
      ('New blue (12/04)','vision_tuner_20261204_155753','BLUE'),
      ('New red (12/04)','vision_tuner_20261204_160021','RED')]
SHIPPED=FixParams(dphi_deg=0,pivot_z=43.95,fwd=0,left=0,bx=-2.486,by=2.451,heading_off_deg=-0.82)
OLD={'BLUE':CurrentParams(), 'RED':CurrentParams(blue_bx=-1.392,blue_by=0.006)}
LAG=.12

def prep():
    out={}
    for name,f,al in RUNS:
        d=load(f'vision_data/{f}.csv'); tx,ty,th,v=odo_at_capture(d,LAG)
        d['tx'],d['ty'],d['th'],d['v']=tx,ty,th,v
        d['good']=v&(d.tagCount>=3)&(d.visionY>20)&(d.avgDist<80)&(d.visionRoll.abs()<.7)
        g=d[d.good].copy()
        o=physics_fix(g,SHIPPED,heading=g.th.to_numpy(),lock_k=1.0)
        g['nx'],g['ny'],g['nh'],g['nz'],g['ntilt']=o.x,o.y,o.heading,o.z_check,o.tilt_deg
        c=current_fix(g,OLD[al])
        g['ox'],g['oy']=c.x_full,c.y
        # lock-free "physics-only" raw error
        g['rx'],g['ry']=g.visionX,g.visionY
        for k in 'norx':
            pass
        g['e_n']=np.hypot(g.nx-g.tx,g.ny-g.ty)
        pb,_=fit_with_heading_lock(g,g.tx.to_numpy(),g.ty.to_numpy(),g.th.to_numpy(),replace(SHIPPED,bx=0,by=0,heading_off_deg=0))
        out[name]=dict(d=d,g=g,al=al,bias=pb)
    return out
if __name__=='__main__':
    R=prep()
    for k,r in R.items():
        g=r['g']; print(k,len(r['d']),len(g),'fitted bias',round(r['bias'].bx,2),round(r['bias'].by,2),'hoff',round(r['bias'].heading_off_deg,2))
        for lab,(a,b) in dict(raw=('rx','ry'),old=('ox','oy'),new=('nx','ny')).items():
            ex=(g[a]-g.tx); ey=(g[b]-g.ty); ok=ex.notna()&ey.notna()
            ex,ey=ex[ok],ey[ok]
            r2=np.hypot(ex-ex.mean(),ey-ey.mean())
            print('  ',lab,'n',ok.sum(),'mean %.2f/%.2f std %.2f/%.2f rms_raw %.2f rms_nobias %.2f p90 %.2f'%(ex.mean(),ey.mean(),ex.std(),ey.std(),np.hypot(ex,ey).pow(2).mean()**.5,np.sqrt((r2**2).mean()),np.percentile(r2,90)))
