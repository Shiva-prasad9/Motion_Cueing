"""Motion-input contract: the ONLY thing the cueing code may consume.

A MotionInput is a uniformly sampled (default 100 Hz) record of the vehicle motion a driver would
feel, in the car's body frame. Any source (reconstruction from F1 telemetry, synthetic truth, a game
recording) writes this format; cueing code reads it and never touches OpenF1 or reconstruction code.

Channels (SI units):
  f_x, f_y, f_z  specific force (m/s^2): forward, left, up. At rest on flat ground f_z = +g.
  p, q, r        angular rates (rad/s): roll, pitch, yaw.
  v              speed (m/s)
Meta (JSON): source, version, track, lap, what is measured vs reconstructed, known limits, params.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SCHEMA_VERSION = "1.0"
CHANNELS = ("f_x", "f_y", "f_z", "p", "q", "r", "v")
G = 9.80665


@dataclass
class MotionInput:
    t: np.ndarray
    f_x: np.ndarray; f_y: np.ndarray; f_z: np.ndarray
    p: np.ndarray; q: np.ndarray; r: np.ndarray
    v: np.ndarray
    meta: dict = field(default_factory=dict)

    @property
    def rate_hz(self) -> float:
        return 1.0 / float(np.median(np.diff(self.t)))

    def validate(self) -> "MotionInput":
        n = len(self.t)
        if n < 2:
            raise ValueError("MotionInput needs at least 2 samples")
        dt = np.diff(self.t)
        if not np.allclose(dt, dt[0], rtol=1e-6, atol=1e-9):
            raise ValueError("time grid must be uniform")
        for c in CHANNELS:
            a = getattr(self, c)
            if a.shape != (n,):
                raise ValueError(f"channel {c} has shape {a.shape}, expected ({n},)")
            if not np.all(np.isfinite(a)):
                raise ValueError(f"channel {c} has non-finite values")
        if self.v.min() < -1e-6:
            raise ValueError("negative speed")
        for k in ("source", "version"):
            if k not in self.meta:
                raise ValueError(f"meta missing '{k}'")
        return self

    def save(self, path) -> None:
        self.validate()
        meta = dict(self.meta, schema_version=SCHEMA_VERSION, rate_hz=self.rate_hz)
        np.savez_compressed(path, t=self.t, meta=json.dumps(meta), **{c: getattr(self, c) for c in CHANNELS})

    @classmethod
    def load(cls, path) -> "MotionInput":
        d = np.load(path, allow_pickle=False)
        meta = json.loads(str(d["meta"]))
        if meta.get("schema_version", "").split(".")[0] != SCHEMA_VERSION.split(".")[0]:
            raise ValueError(f"unsupported schema {meta.get('schema_version')}")
        return cls(t=d["t"], meta=meta, **{c: d[c] for c in CHANNELS}).validate()


def from_kinematics(t, v, a_long, kappa, slope, dslope_ds, bank=None, meta=None, rate_hz=100.0) -> MotionInput:
    """Build body-frame signals from path kinematics, then resample to a uniform grid.

    bank: inside-bank angle (rad), >=0; None = flat (what the reconstruction assumes).
    """
    bank = np.zeros_like(v) if bank is None else bank
    theta = np.arctan(slope)
    sgn = np.sign(kappa)
    f_x = a_long + G * np.sin(theta)
    f_y = v * v * kappa * np.cos(bank) - sgn * G * np.sin(bank)
    f_z = G * np.cos(theta) * np.cos(bank) + v * v * dslope_ds
    r = v * kappa
    q = -v * dslope_ds                      # nose-up road rotation is negative about +y
    p = -np.gradient(sgn * bank, t)         # inside-down bank in a left turn = left side down = negative about +x
    tu = np.arange(t[0], t[-1], 1.0 / rate_hz)
    rs = lambda a: np.interp(tu, t, a)
    return MotionInput(t=tu - tu[0], f_x=rs(f_x), f_y=rs(f_y), f_z=rs(f_z), p=rs(p), q=rs(q), r=rs(r),
                       v=rs(v), meta=meta or {}).validate()
