"""Builds the 4-page PDF report (vision_data/vision_report_20261204.pdf) comparing the 12/02 and 12/04 VisionTuner runs. USAGE (repo root): python limelight/make_vision_report.py"""
import sys, textwrap; sys.path.insert(0,'limelight'); sys.path.insert(0,'limelight')
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.ticker
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Ellipse, Rectangle
from report_prep import *

R=prep(); names=list(R)
COL={'Old blue (12/02)':'#7aa6e8','New blue (12/04)':'#1a56c4','New red (12/04)':'#d0312d'}
plt.rcParams.update({'font.size':7,'axes.titlesize':8,'axes.titleweight':'bold','axes.grid':True,'grid.alpha':.25})

def err(g,a,b): return (g[a]-g.tx).to_numpy(), (g[b]-g.ty).to_numpy()
def stats(ex,ey):
    ok=np.isfinite(ex)&np.isfinite(ey); ex,ey=ex[ok],ey[ok]
    r=np.hypot(ex-ex.mean(),ey-ey.mean())
    return dict(n=ok.sum(),mx=ex.mean(),my=ey.mean(),sx=ex.std(),sy=ey.std(),rms=np.sqrt((ex**2+ey**2).mean()),prec=np.sqrt((r**2).mean()),p90=np.percentile(r,90))
S={k:{m:stats(*err(r['g'],a,b)) for m,(a,b) in dict(raw=('rx','ry'),old=('ox','oy'),new=('nx','ny')).items()} for k,r in R.items()}
acc={k:(r['d'].status=='accepted').mean()*100 for k,r in R.items()}
cnt={k:len(r['d']) for k,r in R.items()}

def para(fig,x,y,txt,w=100,fs=7.6,dy=0.0132,**kw):
    for line in txt.split('\n'):
        for l in (textwrap.wrap(line,w,subsequent_indent='   ') or ['']):
            fig.text(x,y,l,fontsize=fs,va='top',**kw); y-=dy
    return y

def field(ax,title):
    ax.set_xlim(0,144); ax.set_ylim(0,144); ax.set_aspect('equal'); ax.set_xticks(range(0,145,24)); ax.set_yticks(range(0,145,24))
    ax.add_patch(Rectangle((0,0),144,144,fill=False,ec='k',lw=1)); ax.axhline(72,color='purple',ls='--',lw=.8); ax.set_title(title)
    ax.tick_params(labelsize=6)

pdf=PdfPages('vision_data/vision_report_20261204.pdf')
# ====================================================== PAGE 1
fig=plt.figure(figsize=(8.5,11))
fig.text(.06,.965,'Biobuzz Vision Fixer - Test-Run Report',fontsize=16,weight='bold',va='top')
fig.text(.06,.943,'VisionTuner runs: 12/02 blue (before fixes)  |  12/04 blue and red (new rotation-based fixer)  |  truth = odometry at frame capture (-120 ms)',fontsize=7.5,va='top',color='#444')
nb,nr,ob=S['New blue (12/04)'],S['New red (12/04)'],S['Old blue (12/02)']
txt=f"""HEADLINES
- The hive tilt shifts the raw Limelight botpose by ~27-31 in in Y (raw RMS error {ob['raw']['rms']:.0f} / {nb['raw']['rms']:.0f} / {nr['raw']['rms']:.0f} in on the three runs). The fixer cuts that to {ob['new']['rms']:.1f} / {nb['new']['rms']:.1f} / {nr['new']['rms']:.1f} in absolute RMS and {ob['new']['prec']:.1f} / {nb['new']['prec']:.1f} / {nr['new']['prec']:.1f} in once each run's constant offset is removed (precision).
- Out-of-sample the fixer works: parameters were fitted ONLY on the 12/02 run, yet the 12/04 blue run has better precision ({nb['new']['sx']:.2f} x {nb['new']['sy']:.2f} in std vs {ob['new']['sx']:.2f} x {ob['new']['sy']:.2f}). Replaying the previous algorithm on the same frames gives Y std {nb['old']['sy']:.1f} (blue) / {nr['old']['sy']:.1f} (red) in: 4-7x worse.
- Accepted-frame rate rose from {acc['Old blue (12/02)']:.0f}% to {acc['New blue (12/04)']:.0f}% (blue) and {acc['New red (12/04)']:.0f}% (red). The old "hive tilt out of range" + "pitch check failed" gates (142 rejections on 12/02) are gone; what remains is "too few tags" and the jump gate.
- Remaining error is mostly a CONSTANT offset, not noise: blue +{nb['new']['mx']:.1f}/{nb['new']['my']:.1f} in, red +{nr['new']['mx']:.1f}/{nr['new']['my']:.1f} in (x/y). The bias fitted on 12/02 (-2.49/+2.45) does not transfer to the 12/04 runs because the odometry origin differs per run (see p.4). Red uses a copy of the blue bias - never fitted on its own.
- Red is noisier than blue (std {nr['new']['sx']:.1f} x {nr['new']['sy']:.1f} vs {nb['new']['sx']:.1f} x {nb['new']['sy']:.1f} in) and its camera z-check scatters 3.6 in vs 2.0 in; red also leans on tilt of opposite sign (hive AUDIENCE_UP)."""
y=para(fig,.06,.915,txt,w=118,fs=7.6)
# table
rows=[]
for k in names:
    for m,lab in (('raw','raw Limelight'),('old','old fixer (replay)'),('new','NEW fixer')):
        s=S[k][m]; rows.append([k if m=='raw' else '',lab,s['n'],f"{s['mx']:+.2f}",f"{s['my']:+.2f}",f"{s['sx']:.2f}",f"{s['sy']:.2f}",f"{s['rms']:.2f}",f"{s['prec']:.2f}",f"{s['p90']:.2f}"])
ax=fig.add_axes([.04,.36,.92,.30]); ax.axis('off')
t=ax.table(cellText=rows,colLabels=['Run','Method','frames','mean x','mean y','std x','std y','RMS (abs)','RMS (no bias)','p90 (no bias)'],loc='upper center',cellLoc='center')
t.auto_set_font_size(False); t.set_fontsize(6.8); t.scale(1,1.22); t.auto_set_column_width(list(range(10)))
for (r,c),cell in t.get_celld().items():
    if r==0: cell.set_facecolor('#222'); cell.get_text().set_color('w'); cell.get_text().set_weight('bold')
    elif rows[r-1][1]=='NEW fixer': cell.set_facecolor('#dff3e0')
ax.set_title('Position error vs odometry truth, inches (frames with >=3 tags, valid capture-time label)',loc='left',fontsize=8)
# bar charts
ax1=fig.add_axes([.07,.07,.40,.26]); ax2=fig.add_axes([.56,.07,.40,.26])
x=np.arange(3); w=.26
for i,(m,c) in enumerate((('raw','#bbb'),('old','#e8a33d'),('new','#2e9e45'))):
    ax1.bar(x+(i-1)*w,[S[k][m]['rms'] for k in names],w,color=c,label={'raw':'raw Limelight','old':'old fixer','new':'new fixer'}[m])
    ax2.bar(x+(i-1)*w,[S[k][m]['prec'] for k in names],w,color=c)
    for j,k in enumerate(names): ax2.text(j+(i-1)*w,S[k][m]['prec']+.3,f"{S[k][m]['prec']:.1f}",ha='center',fontsize=6)
    for j,k in enumerate(names): ax1.text(j+(i-1)*w,S[k][m]['rms']*1.15,f"{S[k][m]['rms']:.1f}",ha='center',fontsize=6)
ax1.set_yscale('log'); ax1.set_ylim(2,80); ax1.yaxis.set_major_formatter(matplotlib.ticker.ScalarFormatter()); ax1.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter()); ax1.set_yticks([2,3,5,10,20,40]); ax1.set_title('Absolute RMS error (in, log) incl. offset'); ax2.set_title('Precision: RMS after removing run offset (in)')
for a in (ax1,ax2): a.set_xticks(x); a.set_xticklabels([n.replace(' (','\n(') for n in names])
ax1.legend(fontsize=6.5,loc='upper right'); 
pdf.savefig(fig); plt.close(fig)

# ====================================================== PAGE 2  field maps
fig=plt.figure(figsize=(8.5,11))
fig.text(.06,.975,'FTC field (144 x 144 in): odometry vs raw vision vs fixed',fontsize=12,weight='bold',va='top')
axs=[[fig.add_axes([.06+i*.31,.67-j*.30,.27,.27]) for i in range(3)] for j in range(2)]
for i,k in enumerate(names):
    g=R[k]['g']; d=R[k]['d']; a=axs[0][i]; field(a,f'{k}: paths')
    a.plot(d.odoX,d.odoY,'-',color='k',lw=.8,label='odometry (truth)',zorder=3)
    a.scatter(g.rx,g.ry,s=2,color='#e8a33d',alpha=.5,label='raw Limelight',zorder=2)
    a.scatter(g.nx,g.ny,s=2.5,color='#2e9e45',alpha=.7,label='fixed',zorder=4)
    a.legend(fontsize=5.5,loc='lower left' if i<2 else 'upper left',markerscale=3)
    a=axs[1][i]; field(a,f'{k}: fixed error vectors')
    ex,ey=err(g,'nx','ny'); ex=ex-np.nanmean(ex); ey=ey-np.nanmean(ey); mag=np.hypot(ex,ey)
    q=a.quiver(g.tx,g.ty,ex,ey,mag,angles='xy',scale_units='xy',scale=.35,cmap='viridis_r',width=.003,clim=(0,5))
    a.text(2,3,f'arrow = error x{1/.35:.1f} (offset removed)',fontsize=5.5,va='bottom')
fig.colorbar(q,cax=fig.add_axes([.36,.305,.3,.01]),orientation='horizontal',label='error magnitude (in)')
# bottom: heatmaps of per-cell precision (new blue+red combined)
bx=[fig.add_axes([.06+i*.31,.05,.27,.2]) for i in range(3)]
for i,k in enumerate(names):
    g=R[k]['g']; ex,ey=err(g,'nx','ny'); e=np.hypot(ex-np.nanmean(ex),ey-np.nanmean(ey))
    a=bx[i]; field(a,f'{k}: error by cell (in)')
    H=np.full((6,6),np.nan)
    for ci in range(6):
        for cj in range(6):
            m=(g.tx>=ci*24)&(g.tx<ci*24+24)&(g.ty>=cj*24)&(g.ty<cj*24+24)
            if m.sum()>=5: H[cj,ci]=np.nanmean(e[m.to_numpy()])
    im=a.imshow(H,origin='lower',extent=(0,144,0,144),cmap='RdYlGn_r',vmin=0,vmax=4,alpha=.85); a.grid(False)
    for ci in range(6):
        for cj in range(6):
            if np.isfinite(H[cj,ci]): a.text(ci*24+12,cj*24+12,f'{H[cj,ci]:.1f}',ha='center',va='center',fontsize=6)
fig.text(.06,.012,'Dashed purple = hive hinge line (y=72). Odometry is the reference but is itself only accurate to a few inches, and its origin is not tape-measured.',fontsize=6.5,color='#444')
pdf.savefig(fig); plt.close(fig)

# ====================================================== PAGE 3  statistics
fig,axs=plt.subplots(3,2,figsize=(8.5,11)); fig.subplots_adjust(left=.08,right=.97,top=.94,bottom=.05,hspace=.38,wspace=.25)
fig.text(.06,.975,'Error statistics, trends and patterns',fontsize=12,weight='bold',va='top')
a=axs[0,0]; a.set_title('Fixed-position error scatter, offset removed (1/2 sigma ellipses)')
for k in names:
    ex,ey=err(R[k]['g'],'nx','ny'); ex=ex-np.nanmean(ex); ey=ey-np.nanmean(ey)
    a.scatter(ex,ey,s=2,color=COL[k],alpha=.35,label=f'{k}: {np.nanstd(ex):.2f} x {np.nanstd(ey):.2f}')
    for n in (1,2): a.add_patch(Ellipse((0,0),2*n*np.nanstd(ex),2*n*np.nanstd(ey),fill=False,ec=COL[k],lw=1.2))
a.set_xlim(-8,8); a.set_ylim(-8,8); a.set_aspect('equal'); a.set_xlabel('x error (in)'); a.set_ylabel('y error (in)'); a.legend(fontsize=5.5,loc='lower right')
a=axs[0,1]; a.set_title('Precision (std) vs tags seen')
for k in names[1:]:
    g=R[k]['g']; ex,ey=err(g,'nx','ny'); g=g.assign(e=np.hypot(ex-np.nanmean(ex),ey-np.nanmean(ey)))
    r=g.groupby(g.tagCount.clip(upper=6)).e.agg(lambda s: np.sqrt((s**2).mean())); a.plot(r.index,r.values,'o-',color=COL[k],label=k)
a.set_xticks([3,4,5,6]); a.set_xticklabels(['3','4','5','6+']); a.set_xlabel('tag count'); a.set_ylabel('RMS error (in)'); a.legend(fontsize=6)
for k in names[1:]:
    g=R[k]['g']; a.text(.02 if k.endswith('blue (12/04)') else .02,.97 if 'blue' in k else .90,k.split()[1]+' frames per tag count 3/4/5/6+: '+'/'.join(str(int(v)) for v in g.tagCount.clip(upper=6).value_counts().sort_index().values),transform=a.transAxes,fontsize=5.5,va='top',color=COL[k])
a=axs[1,0]; a.set_title('Precision vs robot speed (in/s)')
for k in names:
    g=R[k]['g']; ex,ey=err(g,'nx','ny'); g=g.assign(e=np.hypot(ex-np.nanmean(ex),ey-np.nanmean(ey)))
    r=g.groupby(pd.cut(g.speed,[-1,2,15,30,100]),observed=True).e.agg(lambda s: np.sqrt((s**2).mean())); a.plot(range(len(r)),r.values,'o-',color=COL[k],label=k)
a.set_xticks(range(4)); a.set_xticklabels(['<2','2-15','15-30','>30']); a.set_ylabel('RMS error (in)'); a.legend(fontsize=6)
a=axs[1,1]; a.set_title('Error over time (offset removed, 3-frame median)')
for k in names[1:]:
    g=R[k]['g']; ex,ey=err(g,'nx','ny'); e=pd.Series(np.hypot(ex-np.nanmean(ex),ey-np.nanmean(ey))).rolling(3,center=True,min_periods=1).median()
    a.plot((g.t-g.t.iloc[0]).to_numpy(),e.to_numpy(),color=COL[k],lw=.8,label=k)
a.set_xlabel('time (s)'); a.set_ylabel('error (in)'); a.legend(fontsize=6)
a=axs[2,0]; a.set_title('Why frames are rejected (shipped gates) - % of all frames')
cats=['accepted','too few tags','jump gate','hive tilt out of range','pitch check failed','closer to hinge than floor allows']; cc=['#2e9e45','#bbb','#e8a33d','#d0312d','#8e44ad','#555']
bot=np.zeros(3)
for c,col in zip(cats,cc):
    v=np.array([(R[k]['d'].status==c).mean()*100 for k in names]); a.bar(range(3),v,bottom=bot,color=col,label=c)
    for j in range(3):
        if v[j]>4: a.text(j,bot[j]+v[j]/2,f'{v[j]:.0f}%',ha='center',va='center',fontsize=6,color='w' if c!='too few tags' else 'k')
    bot+=v
a.set_xticks(range(3)); a.set_xticklabels([n.replace(' (','\n(') for n in names]); a.legend(fontsize=5.2,loc='lower center',bbox_to_anchor=(.5,-.42),ncol=2)
a=axs[2,1]; a.set_title('Latency scan: precision vs assumed capture delay')
lags=np.arange(0,.31,.02)
for k in names:
    d=R[k]['d']; res=[]
    for L in lags:
        tx,ty,th,v=odo_at_capture(d,L); m=v&d.good.to_numpy()
        gg=d[m]; o=physics_fix(gg,SHIPPED,heading=th[m],lock_k=1.0); ex=o.x.to_numpy()-tx[m]; ey=o.y.to_numpy()-ty[m]
        res.append(np.sqrt(np.mean((ex-ex.mean())**2+(ey-ey.mean())**2)))
    a.plot(lags*1000,res,'o-',ms=2.5,color=COL[k],label=f'{k} (best {lags[int(np.argmin(res))]*1000:.0f} ms)')
a.axvline(120,color='k',ls=':',lw=.8); a.set_xlabel('capture delay (ms)'); a.set_ylabel('RMS precision (in)'); a.legend(fontsize=5.5)
pdf.savefig(fig); plt.close(fig)

# ====================================================== PAGE 4 patterns + recs
fig=plt.figure(figsize=(8.5,11))
fig.text(.06,.975,'New patterns and recommended changes',fontsize=12,weight='bold',va='top')
ax=[fig.add_axes([.07,.60,.26,.30]),fig.add_axes([.41,.60,.26,.30]),fig.add_axes([.75,.60,.22,.30])]
a=ax[0]; a.set_title('Fitted constant offset per run (bx, by)')
for j,k in enumerate(names):
    b=R[k]['bias']; a.bar(j-.18,b.bx,.35,color='#4c72b0',label='bx' if j==0 else None); a.bar(j+.18,b.by,.35,color='#dd8452',label='by' if j==0 else None)
    a.text(j-.18,b.bx+(.15 if b.bx>0 else -.35),f'{b.bx:.1f}',ha='center',fontsize=6); a.text(j+.18,b.by+(.15 if b.by>0 else -.35),f'{b.by:.1f}',ha='center',fontsize=6)
a.axhline(0,color='k',lw=.6); a.set_ylim(-3.3,3.3); a.set_xticks(range(3)); a.set_xticklabels([n.replace(' (','\n(') for n in names]); a.legend(fontsize=6); a.set_ylabel('inches')
a=ax[1]; a.set_title('Red: camera z-check vs robot heading')
d=R['New red (12/04)']['g']; zd=d.nz-d.nz.median()
a.scatter(np.degrees(d.th),zd,s=3,color='#d0312d',alpha=.4); a.set_xlabel('robot heading (deg)'); a.set_ylabel('z-check minus median (in)')
cut=pd.cut(np.degrees(d.th),np.arange(-20,200,40)); mm=zd.groupby(cut,observed=True).mean(); a.plot([iv.mid for iv in mm.index],mm.values,'k-o',ms=3,lw=1.2)
a=ax[2]; a.set_title('z-check gate: kept vs RMS')
for k in names[1:]:
    g=R[k]['g']; ex,ey=err(g,'nx','ny'); ex=ex-np.nanmean(ex); ey=ey-np.nanmean(ey); z=np.abs(g.nz-g.nz.median()).to_numpy(); e=np.hypot(ex,ey)
    ths=np.array([1,2,3,4,6,8,12]); keep=[(z<=t).mean()*100 for t in ths]; rm=[np.sqrt((e[z<=t]**2).mean()) for t in ths]
    a.plot(keep,rm,'o-',color=COL[k],label=k)
    for t,kp,r_ in zip(ths,keep,rm): a.text(kp,r_+.03,f'{t}',fontsize=5.5,ha='center')
a.set_xlabel('% frames kept (labels = gate, in)'); a.set_ylabel('RMS (in)'); a.legend(fontsize=6)
# text
# numbers for text
zb=R['New blue (12/04)']['g']; zr=R['New red (12/04)']['g']
def zg(g,t):
    ex,ey=err(g,'nx','ny'); ex=ex-np.nanmean(ex); ey=ey-np.nanmean(ey); z=np.abs(g.nz-g.nz.median()).to_numpy(); e=np.hypot(ex,ey); return (z<=t).mean()*100,np.sqrt((e**2).mean()),np.sqrt((e[z<=t]**2).mean())
kb,b0,b1=zg(zb,3); kr,r0,r1=zg(zr,3)
bx_=[R[k]['bias'].bx for k in names]; by_=[R[k]['bias'].by for k in names]
# tag/speed numbers
def rms_by(g,col,bins):
    ex,ey=err(g,'nx','ny'); e=np.hypot(ex-np.nanmean(ex),ey-np.nanmean(ey)); return pd.Series(e**2,index=g.index).groupby(pd.cut(g[col],bins),observed=True).mean().pow(.5)
tg={k:rms_by(R[k]['g'].assign(tc=R[k]['g'].tagCount.clip(upper=5)),'tc',[2,4,5]) for k in names[1:]}
sp={k:rms_by(R[k]['g'],'speed',[-1,2,30,200]) for k in names[1:]}
hd=lambda k: np.nanstd(np.degrees(wrap(R[k]['d'].fixedHeading.to_numpy()-R[k]['d'].th.to_numpy())))
txt=f"""WHAT CHANGED VS 12/02 (improvements)
- Raw Limelight Y error of ~27-30 in is corrected to ~1-2 in of scatter. Frames rejected by the tilt gates (hive tilt out of range / pitch check failed) went from 9% of the 12/02 log to 0%, so accepted frames grew from {acc['Old blue (12/02)']:.0f}% to {acc['New blue (12/04)']:.0f}% (blue) / {acc['New red (12/04)']:.0f}% (red).
- Heading: fixed heading minus odometry heading has {hd('New blue (12/04)'):.1f} deg std (blue) and {hd('New red (12/04)'):.1f} deg std (red). The heading lock pins the pose to the gyro heading, which removes the x-error vs heading-error coupling (corr -0.93) found on 12/02.
- Latency: best capture delay is 120 ms on all three runs (see latency scan, p.3), matching visionHeadingLagMs = 120.
- Python model vs shipped Java output on the new logs: blue x/y std 0.31/0.12 in, red 0.55/0.48 in, so the analysis describes the shipped code.

NEW PATTERNS
1. The constant offset belongs to the RUN, not the camera. Fitted (bx, by): 12/02 blue ({bx_[0]:+.1f}, {by_[0]:+.1f}), 12/04 blue ({bx_[1]:+.1f}, {by_[1]:+.1f}), 12/04 red ({bx_[2]:+.1f}, {by_[2]:+.1f}). The two blue runs disagree by {abs(bx_[0]-bx_[1]):.1f} / {abs(by_[0]-by_[1]):.1f} in, which is exactly the shipped fixer's mean error on the new blue run. A same-alliance, same-camera shift like that points at odometry-origin drift between runs; offsets cannot be learned from odometry alone.
2. More tags is NOT better: RMS for 3-4 tags is {tg['New blue (12/04)'].iloc[0]:.1f} (blue) / {tg['New red (12/04)'].iloc[0]:.1f} (red) in but {tg['New blue (12/04)'].iloc[1]:.1f} / {tg['New red (12/04)'].iloc[1]:.1f} in for 5+ tags. Those frames are few (see p.3) and come from specific spots on the field, so likely a location-dependent tag-layout bias, not noise.
3. Motion costs accuracy: RMS rises from {sp['New blue (12/04)'].iloc[0]:.1f} (standing) to {sp['New blue (12/04)'].iloc[2]:.1f} in (>30 in/s) on blue and {sp['New red (12/04)'].iloc[0]:.1f} to {sp['New red (12/04)'].iloc[2]:.1f} in on red: capture-time jitter/motion blur.
4. Red is the harder side: camera z-check std 3.6 in (blue 2.0). It changes with heading (mid panel: ~-2 in at 0 deg to +3 in near 110 deg) and with tag count (5-7 tags read ~+6 in, 3 tags ~-0.6 in) and correlates -0.64 with the hive tilt, so red's tilt is not fully described by one constant. Likely cause: camera mount asymmetry or red tag-layout effect [INFERENCE].
5. The z-check works as a quality gate (right panel): |z - median| <= 3 in keeps {kb:.0f}% of blue frames (RMS {b0:.2f} -> {b1:.2f}) and {kr:.0f}% of red frames (RMS {r0:.2f} -> {r1:.2f}). Using it to ADJUST the tilt instead made things worse (blue RMS 1.8 -> 2.6), so gate only.
6. 1-2 tag frames (currently rejected, correctly) have 3-4x larger error with x std up to 4.7 in.

RECOMMENDATIONS (not applied - say the word and I will)
A. Tape-measure the starting pose, rerun blue and red 2-3 times, then set visionBlueBias / visionRedBias to the pooled fit. Red currently reuses the blue bias (a guess); fitting it alone would take red absolute RMS from {nr['new']['rms']:.1f} to ~{nr['new']['prec']:.1f} in.
B. Add a z-check gate (|z - (-45.7)| > ~6 in -> reject); nothing else loosened.
C. Give Fusion a vision std that grows with speed and is >= ~1.5 in (red >= 2): measured scatter is 1.2-1.8 in std, while the floor is fusionMinVisionStd = 0.7.
D. Log 3+ runs per alliance, spinning at several spots, so heading offset and camera offset (fwd, left) become identifiable; with one heading per run they are degenerate with the bias.
E. Treat the old-blue accuracy (3.3 in) as in-sample and the 12/04 numbers as the honest estimate; red has no out-of-sample check yet."""
para(fig,.06,.555,txt,w=118,fs=7.6,dy=.0128)
pdf.savefig(fig); plt.close(fig)
pdf.close()
print('ok')
