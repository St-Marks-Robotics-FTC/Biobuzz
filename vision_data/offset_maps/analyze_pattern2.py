import pandas as pd, numpy as np
d=pd.read_csv('vision_tuner_20261205_112802.csv')
f=d.dropna(subset=['fixedX']).copy().reset_index(drop=True)
f['dx']=f.fixedX-f.odoX; f['dy']=f.fixedY-f.odoY
f['dh']=np.arctan2(np.sin(f.fixedHeading-f.odoHeading),np.cos(f.fixedHeading-f.odoHeading))
h=f.odoHeading
# robot-frame offset (camera/mount error would be constant here)
f['rx']= np.cos(h)*f.dx+np.sin(h)*f.dy
f['ry']=-np.sin(h)*f.dx+np.cos(h)*f.dy
print('field  dx std',f.dx.std().round(2),'dy std',f.dy.std().round(2))
print('robot  rx',f.rx.mean().round(2),f.rx.std().round(2),' ry',f.ry.mean().round(2),f.ry.std().round(2))
print('heading odo range',f.odoHeading.min().round(2),f.odoHeading.max().round(2))
print('dh mean deg',np.degrees(f.dh.mean()).round(2),'std',np.degrees(f.dh.std()).round(2))
print(f[['odoHeading','dh','dx','dy','rx','ry']].corr().round(2))
# latency: fit dx ~ c + k*Vx ; also lead odo by tau
for tau in [0,.05,.1,.15,.2,.3]:
    ex=f.fixedX-(f.odoX+tau*f.odoVx); ey=f.fixedY-(f.odoY+tau*f.odoVy)
    print('tau',tau,'std',ex.std().round(3),ey.std().round(3),'mean',ex.mean().round(2),ey.mean().round(2))
# does the offset move with time smoothly (odo drift) ? lag-1 autocorr of dx
print('autocorr dx',f.dx.autocorr(1).round(2),'dy',f.dy.autocorr(1).round(2))
# remove constant: remaining
print('after const: max|dx-med|',(f.dx-f.dx.median()).abs().max().round(1),'max|dy-med|',(f.dy-f.dy.median()).abs().max().round(1))
print('frac within 3in of median', (((f.dx-f.dx.median()).abs()<3)&((f.dy-f.dy.median()).abs()<3)).mean().round(3))
print('frac |dx|+|dy|<3 raw',((f.dx.abs()+f.dy.abs())<3).mean().round(3))
# regress with dh and stds, tags
X=np.c_[np.ones(len(f)),f.dh,f.tagCount,f.avgDist,f.stdX,f.stdY]
for t in ['dx','dy']:
    c=np.linalg.lstsq(X,f[t],rcond=None)[0];p=X@c
    print(t,c.round(2),'R2',round(1-((f[t]-p)**2).sum()/((f[t]-f[t].mean())**2).sum(),2))
print('std-gated: stdX<10&stdY<10', ((f.stdX<10)&(f.stdY<10)).mean().round(2))
g=f[(f.stdX<10)&(f.stdY<10)]
print(g[['dx','dy']].describe().round(2))
# time series bursts: segments by gap
print(f.groupby(pd.cut(f.odoHeading,[-3.2,-2,-1.6,-1.3,-1,0]),observed=True)[['dx','dy','dh']].agg(['mean','std','count']).round(2))
