"""Calibrate MPU6050 against servo and log servo angle vs MPU angle.

Usage: python calibrate_log.py [COM17] [--min 0] [--max 180] [--step 10] [--cycles 2] [--out ../logs/calibration]

Steps
 1. Gyro bias at rest (servo at min).
 2. Staircase sweep min->max->min (cycles times). At each step wait until gyro is quiet, average
    1 s of accel. Every raw sample is also logged.
 3. Rotation axis found from data (SVD plane fit of gravity vectors), circle fit in that plane,
    angle = atan2 in plane, sign/zero set so MPU angle rises with servo angle and is 0 at min.
 4. Fit servo -> MPU (gain, offset), up/down hysteresis, RMS residual.
 5. Writes raw log, step datalog, calibration.json, plot.
Servo always returned to min at the end.
"""
import argparse, csv, json, os, sys, threading, time
import numpy as np, serial

ACC_LSB = 16384.0   # LSB/g  (+-2 g)
GYR_LSB = 131.0     # LSB/dps (+-250 dps)


class Rig:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.1)
        self.s.dtr = True
        self.rows, self.msgs = [], []
        self.lock = threading.Lock()
        self.run = True
        self.th = threading.Thread(target=self._rd, daemon=True)
        self.th.start()
        time.sleep(2.0)

    def _rd(self):
        buf = b""
        while self.run:
            buf += self.s.read(1024)
            *lines, buf = buf.split(b"\n")
            for l in lines:
                l = l.decode(errors="ignore").strip()
                if l.startswith("#"):
                    self.msgs.append(l)
                    continue
                try:
                    p = l.split(",")
                    if len(p) != 9:
                        continue
                    r = [float(x) for x in p]
                    with self.lock:
                        self.rows.append(r)
                except ValueError:
                    pass

    def servo(self, deg):
        self.s.write(f"A{deg:.2f}\n".encode())

    def n(self):
        with self.lock:
            return len(self.rows)

    def since(self, m):
        with self.lock:
            return np.array(self.rows[m:])

    def close(self):
        self.run = False
        self.th.join()
        self.s.close()


def split(a):
    """rows -> t_ms, servo_deg, acc[g] Nx3, gyro[dps] Nx3, temp[C]"""
    return a[:, 0], a[:, 1], a[:, 2:5] / ACC_LSB, a[:, 5:8] / GYR_LSB, a[:, 8] / 340.0 + 36.53


def wait_quiet(r, bias, timeout=6.0, thr=1.5, win=30, min_wait=0.4):
    """Wait until |gyro - bias| < thr dps over last win samples."""
    t0 = time.time()
    time.sleep(min_wait)
    while time.time() - t0 < timeout:
        a = r.since(max(0, r.n() - win))
        if len(a) >= win:
            g = a[:, 5:8] / GYR_LSB - bias
            if np.abs(g).max() < thr:
                return True
        time.sleep(0.05)
    return False


def circle_fit(x, y):
    A = np.c_[2 * x, 2 * y, np.ones_like(x)]
    b = x ** 2 + y ** 2
    (cx, cy, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    return cx, cy, float(np.sqrt(c + cx ** 2 + cy ** 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM17")
    ap.add_argument("--min", type=float, default=0)
    ap.add_argument("--max", type=float, default=180)
    ap.add_argument("--step", type=float, default=10)
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--out", default="../logs/calibration")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    r = Rig(args.port)
    try:
        for m in r.msgs:
            print(m)
        if r.n() < 50:
            sys.exit("no data from board (MPU not found? check wiring / 0x69)")
        # ---- 1. gyro bias
        r.servo(args.min)
        time.sleep(2.5)
        m = r.n()
        time.sleep(3.0)
        _, _, _, g, _ = split(r.since(m))
        bias = g.mean(0)
        print("gyro bias dps:", np.round(bias, 3), " rest noise:", np.round(g.std(0), 3))

        # ---- 2. staircase
        up = list(np.arange(args.min, args.max + 1e-6, args.step))
        seq = []
        for _ in range(args.cycles):
            seq += [(a, "up") for a in up] + [(a, "down") for a in up[-2::-1]]
        seq.append((args.min, "down"))
        raw_start = r.n()
        steps = []
        for i, (a, d) in enumerate(seq):
            r.servo(a)
            ok = wait_quiet(r, bias)
            time.sleep(0.2)
            m = r.n()
            time.sleep(1.0)
            t, sv, acc, gy, tc = split(r.since(m))
            steps.append(dict(i=i, dir=d, servo=a, t_ms=float(t.mean()), acc=acc.mean(0), acc_std=acc.std(0),
                              temp=float(tc.mean()), settled=ok))
            print(f"[{i+1}/{len(seq)}] servo {a:6.1f} {d:4s} acc={np.round(acc.mean(0),3)} {'' if ok else 'NOT QUIET'}")
        r.servo(args.min)
        time.sleep(1.5)
        raw = r.since(raw_start)
    finally:
        try:
            r.servo(args.min)
            time.sleep(0.3)
        finally:
            r.close()

    # ---- 3. axis / angle
    A = np.array([s["acc"] for s in steps])
    if np.linalg.norm(A.std(0)) < 0.05:
        sys.exit("accel barely changes with servo: tilt axis near vertical or MPU not moving")
    # rotation axis = dominant gyro direction while moving (accel arc is too short to fit a plane)
    gm = (raw[:, 5:8] / GYR_LSB) - bias
    mov = gm[np.linalg.norm(gm, axis=1) > 3.0]
    if len(mov) < 50:
        sys.exit("too little motion seen by gyro")
    w_, V_ = np.linalg.eigh(mov.T @ mov)
    n_ax = V_[:, -1]
    n_ax = n_ax * np.sign(n_ax[np.argmax(np.abs(n_ax))])
    sv_ = w_
    # in-plane basis: u = mean gravity direction projected perpendicular to the axis
    gp = A.mean(0) - (A.mean(0) @ n_ax) * n_ax
    u = gp / np.linalg.norm(gp)
    v = np.cross(n_ax, u)

    def plane(acc):
        p = acc - np.outer(acc @ n_ax, n_ax)
        return np.c_[p @ u, p @ v]

    cx, cy = 0.0, 0.0                               # circle centre assumed at 0 (accel offsets small)
    rad = float(np.linalg.norm(plane(A), axis=1).mean())
    if rad < 0.15:
        print("WARNING: gravity circle radius %.3f g small -> accel angle noisy (axis near vertical)" % rad)

    def phi_of(acc):
        q = plane(acc)
        return np.degrees(np.arctan2(q[:, 1] - cy, q[:, 0] - cx))

    sv_cmd = np.array([s["servo"] for s in steps])
    phi = np.degrees(np.unwrap(np.radians(phi_of(A))))
    sign = 1.0 if np.corrcoef(sv_cmd, phi)[0, 1] >= 0 else -1.0
    first_min = np.where(sv_cmd == args.min)[0][0]
    phi0 = phi[first_min]
    mpu_step = sign * (phi - phi0)

    # ---- 4. servo -> mpu fit
    gain, off = np.polyfit(sv_cmd, mpu_step, 1)
    resid = mpu_step - (gain * sv_cmd + off)
    span = mpu_step.max() - mpu_step.min()
    act = mpu_step > mpu_step.min() + 0.1 * span          # beyond dead zone
    gain_a, off_a = np.polyfit(sv_cmd[act], mpu_step[act], 1)
    resid_a = mpu_step[act] - (gain_a * sv_cmd[act] + off_a)
    dead_servo = float(-off_a / gain_a) if gain_a else float("nan")
    dirs = np.array([s["dir"] for s in steps])
    hyst = {}
    for a in up:
        iu = mpu_step[(sv_cmd == a) & (dirs == "up")]
        idn = mpu_step[(sv_cmd == a) & (dirs == "down")]
        if len(iu) and len(idn):
            hyst[float(a)] = float(idn.mean() - iu.mean())
    # gyro cross-check: integrate rotation rate about axis over whole raw log
    t, sv_raw, acc_raw, gyr_raw, tc_raw = split(raw)
    dt = np.diff(t, prepend=t[0]) / 1000.0
    rate = (gyr_raw - bias) @ n_ax * sign
    # sign of gyro axis vs accel angle: choose sign by correlation of integrated gyro and servo
    gi = np.cumsum(rate * dt)
    if np.corrcoef(gi, sv_raw)[0, 1] < 0:
        gi = -gi
    gi -= gi[0]

    # per-sample accel angle and complementary filter
    ph = np.degrees(np.unwrap(np.radians(phi_of(acc_raw))))
    mpu_acc = sign * (ph - phi0)
    alpha = 0.98
    comp = np.empty_like(mpu_acc)
    comp[0] = mpu_acc[0]
    sgn_g = 1.0 if np.corrcoef(np.cumsum(rate * dt), sv_raw)[0, 1] >= 0 else -1.0
    for k in range(1, len(t)):
        comp[k] = alpha * (comp[k - 1] + sgn_g * rate[k] * dt[k]) + (1 - alpha) * mpu_acc[k]

    cal = dict(port=args.port, gyro_bias_dps=bias.tolist(), axis=n_ax.tolist(), plane_u=u.tolist(),
               plane_v=v.tolist(), circle_center=[cx, cy], circle_radius_g=rad, sign=sign, phi0_deg=phi0,
               servo_to_mpu=dict(gain=float(gain), offset_deg=float(off)),
               servo_to_mpu_active=dict(gain=float(gain_a), offset_deg=float(off_a), rms_deg=float(np.sqrt(np.mean(resid_a**2))), zero_cross_servo_deg=dead_servo),
               mpu_span_deg=float(span),
               fit_rms_deg=float(np.sqrt(np.mean(resid ** 2))), fit_max_abs_deg=float(np.abs(resid).max()),
               hysteresis_down_minus_up_deg=hyst, range=[args.min, args.max, args.step],
               svd_singular_values=sv_.tolist())
    json.dump(cal, open(os.path.join(args.out, "calibration.json"), "w"), indent=2)

    # ---- 5. datalogs
    with open(os.path.join(args.out, "datalog_steps.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["step", "dir", "servo_deg", "mpu_deg", "mpu_pred_from_servo_deg", "residual_deg",
                    "ax_g", "ay_g", "az_g", "acc_std_g", "temp_c", "settled"])
        for s, ms, rs in zip(steps, mpu_step, resid):
            w.writerow([s["i"], s["dir"], f'{s["servo"]:.2f}', f"{ms:.3f}", f"{ms-rs:.3f}", f"{rs:.3f}",
                        *[f"{x:.4f}" for x in s["acc"]], f'{np.linalg.norm(s["acc_std"]):.4f}',
                        f'{s["temp"]:.2f}', int(s["settled"])])
    with open(os.path.join(args.out, "datalog_raw.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "servo_deg", "mpu_acc_deg", "mpu_comp_deg", "mpu_gyro_int_deg",
                    "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temp_c"])
        for k in range(len(t)):
            w.writerow([int(t[k]), f"{sv_raw[k]:.2f}", f"{mpu_acc[k]:.3f}", f"{comp[k]:.3f}", f"{gi[k]:.3f}",
                        *[f"{x:.4f}" for x in acc_raw[k]], *[f"{x:.3f}" for x in gyr_raw[k]], f"{tc_raw[k]:.2f}"])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(17, 5))
    for d, c in (("up", "tab:blue"), ("down", "tab:red")):
        k = dirs == d
        ax[0].plot(sv_cmd[k], mpu_step[k], "o", color=c, label=d, ms=5)
    xs = np.array([args.min, args.max])
    ax[0].plot(xs, gain * xs + off, "k--", lw=1, label=f"fit: {gain:.3f}*servo{off:+.2f}")
    ax[0].set_xlabel("servo angle [deg]"); ax[0].set_ylabel("MPU angle [deg]")
    ax[0].set_title("Servo vs MPU (settled steps)"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(sv_cmd, resid, "o-", ms=4)
    ax[1].set_xlabel("servo angle [deg]"); ax[1].set_ylabel("residual to linear fit [deg]")
    ax[1].set_title(f"Residual (rms {cal['fit_rms_deg']:.2f} deg)"); ax[1].grid(alpha=.3)
    ts = (t - t[0]) / 1000
    ax[2].plot(ts, sv_raw, "k", lw=1, label="servo cmd")
    ax[2].plot(ts, mpu_acc, lw=.7, alpha=.6, label="MPU accel")
    ax[2].plot(ts, comp, lw=1, label="MPU complementary")
    ax[2].set_xlabel("time [s]"); ax[2].set_ylabel("angle [deg]"); ax[2].legend(); ax[2].grid(alpha=.3)
    ax[2].set_title("Time log")
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "servo_vs_mpu.png"), dpi=120)

    print("\naxis (sensor frame):", np.round(n_ax, 3), " circle radius %.3f g" % rad)
    print(f"active region fit: MPU = {gain_a:.4f} * servo {off_a:+.3f}, rms {np.sqrt(np.mean(resid_a**2)):.3f} deg, extrapolated zero at servo {dead_servo:.1f}; MPU span {span:.1f} deg")
    print(f"full-range linear: MPU = {gain:.4f} * servo {off:+.3f}  | fit rms {cal['fit_rms_deg']:.3f} deg, max {cal['fit_max_abs_deg']:.3f} deg")
    print("hysteresis (down-up) max abs: %.3f deg" % (max(abs(x) for x in hyst.values()) if hyst else float('nan')))
    print("gyro-integrated end angle vs accel end angle (min->max range check):",
          f"{gi[np.argmax(sv_raw)]:.1f} vs {mpu_acc[np.argmax(sv_raw)]:.1f}")
    print("saved to", os.path.abspath(args.out))


if __name__ == "__main__":
    main()
