"""python scripts/run_gate.py [circuit ...]   (default: all in config/circuits.yaml)"""
import json, sys
from mcue.gate import ROOT, load_yaml, run_circuit, print_result

circuits, cfg = load_yaml("circuits.yaml"), load_yaml("gate.yaml")
names = sys.argv[1:] or list(circuits)
out = {}
for n in names:
    out[n] = run_circuit(n, circuits[n], cfg); print_result(out[n])
(ROOT / "docs" / "gate_results.json").write_text(json.dumps(out, indent=1, default=float))
