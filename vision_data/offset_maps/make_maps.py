"""Plots odo-position heatmaps of fixed-vision offset (white=0in, deep blue=10in) on the 144x144 FTC field."""
import sys
import numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, Normalize
from scipy.spatial import cKDTree

CSV = sys.argv[1]; OUT = sys.argv[2]
d = pd.read_csv(CSV).dropna(subset=["fixedX", "fixedY"])
assert len(d) > 0, "no rows with fixed vision"
ox, oy = d.odoX.to_numpy(), d.odoY.to_numpy()
dx = (d.fixedX - d.odoX).abs().to_numpy()
dy = (d.fixedY - d.odoY).abs().to_numpy()
cmap = LinearSegmentedColormap.from_list("wb", ["#ffffff", "#00008b"])
norm = Normalize(0, 10, clip=True)
panels = [("X offset |fixedX - odoX|", dx, "x"), ("Y offset |fixedY - odoY|", dy, "y"),
          ("Abs sum |dX| + |dY|", dx + dy, "sum")]

gx, gy = np.meshgrid(np.linspace(0, 144, 577), np.linspace(0, 144, 577))
tree = cKDTree(np.c_[ox, oy])
dist, _ = tree.query(np.c_[gx.ravel(), gy.ravel()])
near = (dist < 3.0).reshape(gx.shape)   # only paint where odo actually visited
SIGMA = 2.5
def smooth(v):
    # Gaussian-weighted average of nearby samples, via neighbour query
    pts = np.c_[gx.ravel()[near.ravel()], gy.ravel()[near.ravel()]]
    idx = tree.query_ball_point(pts, 3 * SIGMA)
    out = np.full(gx.size, np.nan)
    sel = np.flatnonzero(near.ravel())
    for k, ids in zip(sel, idx):
        if not ids: continue
        w = np.exp(-(((ox[ids] - gx.ravel()[k]) ** 2 + (oy[ids] - gy.ravel()[k]) ** 2)) / (2 * SIGMA ** 2))
        out[k] = (w * v[ids]).sum() / w.sum()
    return out.reshape(gx.shape)

for title, v, tag in panels:
    fig, ax = plt.subplots(figsize=(8, 7.2))
    ax.set_facecolor("#f2f2f2")
    z = smooth(v)
    im = ax.pcolormesh(gx, gy, np.ma.masked_invalid(z), cmap=cmap, norm=norm, shading="auto")
    ax.scatter(ox, oy, c=v, cmap=cmap, norm=norm, s=6, edgecolors="none", alpha=0.6)
    ax.set_xlim(0, 144); ax.set_ylim(0, 144); ax.set_aspect("equal")
    ax.set_xticks(range(0, 145, 24)); ax.set_yticks(range(0, 145, 24)); ax.grid(alpha=.3)
    ax.set_xlabel("odo X (in)"); ax.set_ylabel("odo Y (in)")
    ax.set_title(f"{title}\n(odo trusted, fixed vision as measurement; n={len(d)}, mean={v.mean():.2f} in, max={v.max():.2f} in)")
    cb = fig.colorbar(im, ax=ax, shrink=.8); cb.set_label("offset (in): white=0, deep blue>=10")
    fig.tight_layout(); fig.savefig(f"{OUT}/offset_{tag}.png", dpi=130); plt.close(fig)
    print(tag, "mean", v.mean(), "max", v.max())
