"""Repository locations, defined once."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config"
DATA = ROOT / "data"
DOCS = ROOT / "docs"
