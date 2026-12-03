import sys;sys.path.insert(0,'.')
from vision_model import *
d=load('../vision_data/vision_tuner_20261202_155644.csv')
g=good_frames(d);tx,ty,th,v=odo_at_capture(d,0.12);m=d.index.isin(g.index)&v
gg=d[m].copy();h=th[m]
p=FixParams(dphi_deg=0,pivot_z=43.95,fwd=0,left=0,bx=-2.486,by=2.451,heading_off_deg=-0.82)
o=physics_fix(gg,p,heading=h,lock_k=1.0)
out=pd.DataFrame({'rx':gg.visionX,'ry':gg.visionY,'rz':gg.visionZ,'yaw':gg.visionHeading+np.pi/2,'pitch':gg.visionPitch,'roll':gg.visionRoll,'dist':gg.avgDist,'h':h,
 'ex':o.x,'ey':o.y,'eh':o.heading,'et':np.radians(o.tilt_deg),'ez':o.z_check})
out.to_csv('hparity/ref.csv',index=False,float_format='%.12g');print(len(out))
