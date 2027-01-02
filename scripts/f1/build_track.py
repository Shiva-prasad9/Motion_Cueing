"""Build and save a centreline: python scripts/f1/build_track.py <name> <session_key> <driver> <lap>"""
import sys
from pathlib import Path
from mcue.sources.f1.centreline import fetch_lap_location, build_centreline

name, sk, drv, lap = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
t, x, y, z, T = fetch_lap_location(sk, drv, lap)
c = build_centreline(t, x, y, z, T)
out = Path(__file__).resolve().parents[2] / "data" / "tracks" / f"{name}.npz"
c.save(out)
print(f"{name}: length {c.length:.0f} m, closure error {c.closure_error_m:.1f} m, "
      f"|kappa| max {abs(c.curvature).max():.4f} 1/m, z range {c.z.min():.1f}..{c.z.max():.1f} m, "
      f"max slope {abs(c.slope).max()*100:.1f} %  -> {out}")
