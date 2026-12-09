"""Fits the delay between a CSV row's timeMs and the Limelight frame capture time, by comparing fixed vision to interpolated odo history."""
import sys, numpy as np, pandas as pd
d = pd.read_csv(sys.argv[1]).sort_values('timeMs').drop_duplicates('timeMs')
t = d.timeMs.to_numpy(float); ox = d.odoX.to_numpy(); oy = d.odoY.to_numpy()
f = d.dropna(subset=['fixedX'])
ft = f.timeMs.to_numpy(float); fx = f.fixedX.to_numpy(); fy = f.fixedY.to_numpy()
sp = np.hypot(f.odoVx, f.odoVy).to_numpy()
def resid(L, mask=slice(None)):
    ex = fx - np.interp(ft - L, t, ox); ey = fy - np.interp(ft - L, t, oy)
    return ex[mask], ey[mask]
print("lag_ms  std_x std_y  rms(after removing mean)  [all rows | speed>5 rows]")
best = None
for L in range(0, 401, 20):
    ex, ey = resid(L); m = sp > 5; mx, my = resid(L, m)
    rms = np.hypot(ex.std(), ey.std()); rms_m = np.hypot(mx.std(), my.std())
    print(f"{L:5d}  {ex.std():.2f}  {ey.std():.2f}   {rms:.3f} | {rms_m:.3f}  mean=({ex.mean():+.2f},{ey.mean():+.2f})")
    if best is None or rms < best[1]: best = (L, rms)
print("best lag (all rows):", best)
