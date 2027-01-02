"""Record the road-car manoeuvre results (figures and table in docs/road/).

Usage: python scripts/run_manoeuvres.py [washout settings yaml]     (default: config/road/washout.yaml)
"""
import sys
from pathlib import Path

from mcue.cueing import load_profile
from mcue.evaluation.report import export
from mcue.paths import ROOT

path = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / "config" / "road" / "washout.yaml"
print("wrote", export(load_profile("road", path), source=str(path.relative_to(ROOT))))
