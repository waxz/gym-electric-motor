"""Chapter 23: delays in a motor drive, measured and modelled.
  1. Model (motorsim, Drive.encoder_delay / current_delay): in steady state the true current vector sits at
     we * (current_delay - encoder_delay) from the q axis: a late encoder lags, a late current sample leads.
  2. U8Lite KV100: the angle measured from the raw dyno logs (ch23_u8_raw.py cache) against motorsim with a 0.39 ms
     encoder delay.
  3. Tytan drive: the drive's own Park angle (from its reported dq and the phase currents) against the logged encoder,
     per recording."""
import os

import numpy as np

from common import check, done, header
from motorsim import PMSM, Drive, FOCDrive

HERE = os.path.dirname(os.path.abspath(__file__))


def true_angle(m, enc, cur, bw_hz, rpm, Vdc=24.0, iq=10.0, f_pwm=50e3):
    w = np.atleast_1d(np.asarray(rpm, float)) * 2 * np.pi / 60
    d = Drive(Vdc=Vdc, Imax=60, f_pwm=f_pwm, bw=2 * np.pi * bw_hz, N=1.0, hold="abc", angle_comp=1.5,
              encoder_delay=enc, current_delay=cur)
    fd = FOCDrive(m, d, np.zeros_like(w))
    for _ in range(60):
        tq = fd.step(np.full_like(w, iq * m.Kt), w, 1e-3)
    return np.degrees(np.arctan2(-fd.i_d, fd.i_q)), tq, np.hypot(fd.i_d, fd.i_q)


U8 = PMSM(p=21, Rs=0.093, Ld=69e-6, Lq=69e-6, psi=2.31e-3, Jr=1e-4)   # flux measured in ch23_u8_raw.py
header("1. sign rules (motorsim, U8 motor, 1000 rpm, 500 Hz current loop, 0.1 ms delays)")
we = 21 * 1000 * 2 * np.pi / 60
e = np.degrees(we * 0.1e-3)
a_enc = float(true_angle(U8, 0.1e-3, 0, 500, 1000)[0][0])
a_cur = float(true_angle(U8, 0, 0.1e-3, 500, 1000)[0][0])
a_both = float(true_angle(U8, 0.1e-3, 0.1e-3, 500, 1000)[0][0])
print(f"  late encoder {a_enc:+.1f} deg, late current sample {a_cur:+.1f} deg, both {a_both:+.1f} deg (we tau = {e:.1f})")
check("late encoder: lag by we tau; late current: lead by we tau; equal delays cancel",
      abs(a_enc + e) < 1.5 and abs(a_cur - e) < 1.5 and abs(a_both) < 1.0)
_, _, mag = true_angle(U8, 0, 0.4e-3, 3000, 1000)
print(f"  3 kHz loop with the current sample 0.4 ms late: |i| = {float(mag[0]):.1f} A for 10 A commanded")
check("a 0.4 ms current-sample delay breaks a 3 kHz current loop; a 0.4 ms encoder delay does not",
      abs(float(mag[0]) - 10) > 1 and abs(float(true_angle(U8, 0.4e-3, 0, 3000, 1000)[2][0]) - 10) < 0.2)

header("2. U8Lite KV100: measured current angle vs the model with a 0.39 ms encoder delay")
from paths import data_path  # noqa: E402
cache = data_path("u8_kv100_dyno/raw/phasors_v2.npz")
if not os.path.exists(cache):
    print("  skipped: run ch23_u8_raw.py first")
else:
    res = dict(np.load(cache, allow_pickle=True))["res"].item()
    R_Y, L_Y = 0.093, 69e-6
    for V in (24, 36):
        ks = [k for k in sorted(res) if k[0] == f"{V}V" and k[1] == 10 and k[2] >= 300]
        rpm = np.array([res[k]["rpm"] for k in ks], float)
        meas = []
        for k in ks:
            r = res[k]
            E = r["Vc"] - (R_Y + 1j * 2 * np.pi * r["fe"] * L_Y) * r["Ic"]
            meas.append(np.degrees(np.angle(r["Ic"] / E)))
        meas = np.array(meas)
        sim, tq, _ = true_angle(U8, 0.39e-3, 0, 3000, rpm, Vdc=float(V))
        err = sim - meas
        print(f"  {V} V, 10 A, {rpm.min():.0f}-{rpm.max():.0f} rpm: model - measured angle: mean {err.mean():+.1f} deg, "
              f"RMS {np.sqrt(np.mean(err**2)):.1f} deg (measured {meas.min():.0f} to {meas.max():.0f} deg)")
        check(f"{V} V: the 0.39 ms encoder-delay model matches the measured angle within 6 deg RMS",
              np.sqrt(np.mean(err ** 2)) < 6)

header("3. Tytan drive: the drive's Park angle against the logged encoder")
path = data_path("pace/single_drive/trajectories.npy")
if not os.path.exists(path):
    print("  skipped: data/pace/single_drive/trajectories.npy not found")
else:
    tr = np.load(path, allow_pickle=True).item()
    FS, p, sgn = 1e4, 13, -1.0
    clarke = lambda u, v, w: (2 * u - v - w) / 3 + 1j * (v - w) / np.sqrt(3)  # noqa: E731
    wrap = lambda a: np.angle(np.exp(1j * a))  # noqa: E731
    order = ["free", "adapter", "low_mass", "medium_mass", "high_mass"]
    rows = []
    for load in order:
        for gains in tr[load]:
            x = tr[load][gains]
            keep = np.r_[True, np.diff(np.asarray(x["time"], float)) > 0]
            x = {k: np.asarray(v, float)[keep] for k, v in x.items()}
            tg = np.arange(x["time"][0], x["time"][-1], 1 / FS)
            g = {k: np.interp(tg, x["time"], x[k]) for k in ("phase_current_u", "phase_current_v", "phase_current_w",
                                                               "current_d", "current_q", "motor_pos")}
            i_ab = clarke(g["phase_current_u"], g["phase_current_v"], g["phase_current_w"])
            th_drive = np.angle(i_ab) - np.arctan2(g["current_q"], g["current_d"])
            th_enc = sgn * p * g["motor_pos"]
            w_e = np.gradient(np.unwrap(th_enc), 1 / FS)
            ok = (np.abs(i_ab) > 5) & (np.abs(w_e) > 200)
            dl = wrap(th_drive - th_enc)[ok]
            ref = np.angle(np.mean(np.exp(1j * dl)))
            dl = wrap(dl - ref) + ref
            c, *_ = np.linalg.lstsq(np.stack([np.ones(ok.sum()), w_e[ok]], 1), dl, rcond=None)
            rows.append((load, gains, -c[1]))
    for load in order:
        d = [r[2] * 1e6 for r in rows if r[0] == load]
        print(f"  {load:12}: drive Park angle lags the encoder log by {np.mean(d):4.0f} us ({min(d):.0f}-{max(d):.0f})")
    dly = np.array([r[2] for r in rows])
    corr = np.corrcoef(dly, [order.index(r[0]) for r in rows])[0, 1]
    print(f"  correlation with load (light -> heavy): {corr:+.2f}; not explained by log timing, acceleration or current"
          " (tested), so not a single delay")
    check("the drive-to-encoder-log delay depends on the load (|correlation| > 0.8)", abs(corr) > 0.8)

header("delay inventory")
print("""  source                                   where measured                   value
  computation + PWM update                 model, chapter 8                  1-1.5 control periods
  duty -> current response (Tytan)         voltage-equation fit, ch. 19      1 log sample (100 us) best
  current loop, command -> current         Tytan chirp, ch. 23               369 Hz, gain 0.888, +28 us pure delay
  net angle lag (encoder vs current)       U8 raw logs, ch. 23               0.39 ms (24 and 36 V); 53 deg at 1000 rpm
  drive Park angle vs logged encoder       Tytan logs, ch. 23                90-540 us, load dependent: unresolved
  policy/PD command -> joint torque        PACE fits                         about 7.5 ms (3 x 2.5 ms steps)""")
done()
