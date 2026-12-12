"""Python port of the firmware's per-sample pipeline, for offline replay.

Mirrors (keep in sync when the C changes):
  barbell/Core/Src/kalman.c   kalman_init / kalman_predict / kalman_update
  barbell/Core/Src/main.c     accel-norm gate around kalman_update
  barbell/Core/Src/physics.c  update_force_xl (bias, ZVR, integration, state machine)

Every tunable lives in Params, so a replay can change one thing and compare.
Defaults match the firmware as of 2026-12-12. Python runs in float64, the MCU
in float32, so expect small (not systematic) differences from the logged columns.
"""
from dataclasses import dataclass
import math

import numpy as np

G = 9.80665
XL_SF = 0.000488 * G      # m/s^2 per LSB (16 g)
GYRO_SF = 0.070           # deg/s per LSB (2000 dps)
TICK_S = 25e-6
TS_MASK = 0xFFFFFF

LOCKOUT, DESCENDING, BOTTOM, ASCENDING = range(4)
STATE_NAMES = ["LOCKOUT", "DESCENDING", "BOTTOM", "ASCENDING"]


@dataclass
class Params:
    # kalman.c
    q_theta: float = 0.001
    q_bias: float = 0.003
    r: float = 0.5
    q_scale_dt: bool = False     # firmware adds Q per sample; True = Q * dt (per second)
    # main.c gate: kalman_update only when | |a| - g | < gate
    gate: float = 0.5            # m/s^2; None disables the gate
    # physics.c
    still_va: float = 0.2        # |va| below this counts as still
    still_gyro: float = 10.0     # deg/s
    bias_alpha: float = 0.01
    zvr_samples: int = 30
    lockout_samples: int = 50
    min_rom: float = 0.02        # m
    use_bias: bool = True


def xl_angle(ax, ay, az, axis):
    """spi_imu.c imu_xl_angle, degrees. Works on scalars or arrays."""
    if axis == 0:
        return np.degrees(np.arctan2(ay, np.sqrt(ax * ax + az * az)))
    return np.degrees(np.arctan2(-ax, np.sqrt(ay * ay + az * az)))


class Kalman:
    def __init__(self, theta, p: Params):
        self.p = p
        self.theta = theta
        self.bias = 0.0
        self.P00, self.P01, self.P10, self.P11 = 1.0, 0.0, 0.0, 0.001

    def predict(self, gyro_dps, dt):
        p00, p01, p10, p11 = self.P00, self.P01, self.P10, self.P11
        k = dt if self.p.q_scale_dt else 1.0
        self.P00 = p11 * dt * dt - 2 * p01 * dt + p00 + self.p.q_theta * k
        self.P01 = p01 - p11 * dt
        self.P10 = p10 - p11 * dt
        self.P11 = p11 + self.p.q_bias * k
        self.theta += (gyro_dps - self.bias) * dt

    def update(self, angle):
        S = self.P00 + self.p.r
        K0 = self.P00 / S
        K1 = self.P01 / S
        y = angle - self.theta
        self.theta += K0 * y
        self.bias += K1 * y
        p00, p01 = self.P00, self.P01
        self.P00 = p00 * (1 - K0)
        self.P01 = p01 * (1 - K0)
        self.P10 = self.P10 - p00 * K1
        self.P11 = self.P11 - p01 * K1


def replay(d, p: Params = None):
    """Run the pipeline over a loaded log (see analyze.load). Returns a dict of arrays."""
    p = p or Params()
    n = len(d["t"])
    ax, ay, az = d["ax"], d["ay"], d["az"]          # m/s^2
    gx, gy, gz = d["gx"], d["gy"], d["gz"]          # deg/s
    dts = d["dt"]

    out = {k: np.zeros(n) for k in
           ["roll", "pitch", "gbias_x", "gbias_y", "va", "va_raw", "v_bias", "v_v", "v_x", "rom"]}
    out["state"] = np.zeros(n, dtype=int)
    out["trusted"] = np.zeros(n, dtype=bool)
    out["still"] = np.zeros(n, dtype=bool)
    out["reps"] = np.zeros(n, dtype=int)
    rep_events = []   # (index, rom)

    kf = [Kalman(xl_angle(ax[0], ay[0], az[0], a), p) for a in range(2)]
    gyro = (gx, gy)

    # physics state
    v_xl = v_v = v_x = rom = v_bias = 0.0
    n_still = reps = 0
    state = LOCKOUT

    for i in range(n):
        # --- main.c: kalman ---
        if i > 0:
            a_norm = math.sqrt(ax[i] ** 2 + ay[i] ** 2 + az[i] ** 2)
            trust = p.gate is None or abs(a_norm - G) < p.gate
            out["trusted"][i] = trust
            for a in range(2):
                kf[a].predict(gyro[a][i], dts[i])
                if trust:
                    kf[a].update(xl_angle(ax[i], ay[i], az[i], a))

        # --- physics.c: update_force_xl ---
        s_roll = math.sin(math.radians(kf[0].theta))
        s_pitch = math.sin(math.radians(kf[1].theta))
        gz2 = 1.0 - s_roll * s_roll - s_pitch * s_pitch
        uz = math.sqrt(gz2) if gz2 > 0 else 0.0
        va = (ax[i] * -s_pitch + ay[i] * s_roll + az[i] * uz) - G

        if i == 0:
            v_xl = va
        else:
            dt = dts[i]
            g_mag = math.sqrt(gx[i] ** 2 + gy[i] ** 2 + gz[i] ** 2)
            va_raw = va
            if p.use_bias:
                va = va_raw - v_bias
            still = abs(va) < p.still_va and g_mag < p.still_gyro
            out["still"][i] = still
            if still:
                if p.use_bias:
                    v_bias += p.bias_alpha * (va_raw - v_bias)
                n_still = min(n_still + 1, 65535)
                if n_still > p.zvr_samples:
                    v_v = v_x = 0.0
            else:
                n_still = 0

            vv = v_v
            v_v += 0.5 * dt * (va + v_xl)
            v_x += 0.5 * dt * (vv + v_v)

            if state == LOCKOUT:
                if va < 0 and v_v < 0:
                    state = DESCENDING
                    v_x = 0.0
            elif state == DESCENDING:
                if va > 0 and v_v < 0:
                    state = BOTTOM
                    rom = -v_x
            elif state == BOTTOM:
                if v_v > 0:
                    state = ASCENDING
                    rom = -v_x
            elif state == ASCENDING:
                if va < 0 and n_still > p.lockout_samples:
                    state = LOCKOUT
                    if rom > p.min_rom:
                        reps += 1
                        rep_events.append((i, rom))
            v_xl = va
            out["va_raw"][i] = va_raw

        out["roll"][i], out["pitch"][i] = kf[0].theta, kf[1].theta
        out["gbias_x"][i], out["gbias_y"][i] = kf[0].bias, kf[1].bias
        out["va"][i] = v_xl
        out["v_bias"][i] = v_bias
        out["v_v"][i], out["v_x"][i], out["rom"][i] = v_v, v_x, rom
        out["state"][i] = state
        out["reps"][i] = reps

    out["rep_events"] = rep_events
    return out
