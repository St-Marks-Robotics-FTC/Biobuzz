import pandas as pd, numpy as np
d=pd.read_csv('vision_tuner_20261205_112802.csv')
f=d.dropna(subset=['fixedX']).copy()
f['dx']=f.fixedX-f.odoX; f['dy']=f.fixedY-f.odoY
f['sp']=np.hypot(f.odoVx,f.odoVy); f['t']=(f.timeMs-f.timeMs.min())/1000
f['dh']=np.arctan2(np.sin(f.fixedHeading-f.odoHeading),np.cos(f.fixedHeading-f.odoHeading))
f['mag']=f.dx.abs()+f.dy.abs()
print(f[['dx','dy','dh']].describe().T)
cols=['odoX','odoY','odoHeading','sp','odoOmega','tagCount','avgDist','stdX','stdY','hiveTiltDeg','t','dh']
print(f[cols+['dx','dy','mag']].corr()[['dx','dy','mag']].round(2))
print(f.groupby('tagCount')[['dx','dy','mag']].agg(['mean','std','count']).round(2))
print(f.groupby('hiveState')[['dx','dy','mag']].agg(['mean','std','count']).round(2))
f['tb']=pd.cut(f.t,8)
print(f.groupby('tb',observed=True)[['dx','dy','mag','sp']].mean().round(2))
print(f.nlargest(15,'mag')[['t','odoX','odoY','odoHeading','sp','odoOmega','tagCount','avgDist','stdX','stdY','dx','dy','dh','hiveState']].round(2).to_string())
print(f.groupby(pd.cut(f.sp,[-1,2,5,10,20,40,100]),observed=True)[['dx','dy','mag']].agg(['mean','count']).round(2))
print(f.groupby(pd.cut(f.avgDist,6),observed=True)[['dx','dy','mag']].agg(['mean','std','count']).round(2))
print('fixed-full max', (f.fixedX-f.fullX).abs().max())
for tgt in ['dx','dy']:
    X=np.c_[np.ones(len(f)),f.odoX,f.odoY,f.odoHeading,f.avgDist,f.sp]
    c=np.linalg.lstsq(X,f[tgt],rcond=None)[0]; p=X@c
    print(tgt,'coef',c.round(3),'R2',round(1-((f[tgt]-p)**2).sum()/((f[tgt]-f[tgt].mean())**2).sum(),3),'resid std',round((f[tgt]-p).std(),2),'raw std',round(f[tgt].std(),2))
