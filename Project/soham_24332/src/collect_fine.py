"""High-accuracy servo->MPU data collection (fine staircase + random targets + dynamics).

Usage: python collect_fine.py [COM17] [--cal ../logs/calibration/calibration.json] [--out ../logs/fine] [--cycles 3] [--avg 1.5]

Phases
  stair : 0,10,20,30, then 40..180 step 2 (cycles 1 and 3 on even deg, cycle 2 on odd deg, offset +1), up then down.
  rand  : random servo targets (history diversity for hysteresis / NN training).
  dyn   : large step tests for dynamics (FOPDT), full-rate logged.
Outputs: points.csv (settled means), raw_log.csv (all samples + tags), meta.json.
Servo always returned to 0 at the end.
"""
import argparse, csv, json, os, sys, time
import numpy as np
from calibrate_log import Rig, split, wait_quiet, GYR_LSB


class Cal:
    def __init__(self, path):
        c = json.load(open(path))
        self.n = np.array(c["axis"]); self.u = np.array(c["plane_u"]); self.v = np.array(c["plane_v"])
        self.sign = c["sign"]; self.phi0 = None
        self.phi0_old = c["phi0_deg"]

    def phi(self, acc):
        acc = np.atleast_2d(acc)
        p = acc - np.outer(acc @ self.n, self.n)
        return np.degrees(np.arctan2(p @ self.v, p @ self.u))

    def angle(self, acc):
        return self.sign * (self.phi(acc) - self.phi0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM17")
    ap.add_argument("--cal", default="../logs/calibration/calibration.json")
    ap.add_argument("--out", default="../logs/fine")
    ap.add_argument("--cycles", type=int, default=3)
    ap.add_argument("--avg", type=float, default=1.5)
    ap.add_argument("--nrand", type=int, default=100)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    cal = Cal(args.cal)
    rng = np.random.default_rng(args.seed)

    r = Rig(args.port)
    pts = []          # dict rows
    tags = []         # (row_start,row_end,phase,idx)
    fpts = open(os.path.join(args.out, "points.csv"), "w", newline="")
    wp = csv.writer(fpts)
    wp.writerow(["idx", "phase", "cycle", "dir", "servo_prev", "servo", "mpu_deg", "mpu_std_deg", "temp_c",
                 "quiet", "t_s"])
    t_start = time.time()
    cur = {"servo": 0.0}
    bias = np.zeros(3)

    def go(servo, phase, cycle, direction, bias_, avg=args.avg, timeout=7.0):
        prev = cur["servo"]
        r.servo(servo)
        ok = wait_quiet(r, bias_, timeout=timeout, min_wait=0.5 + abs(servo - prev) / 180 * 0.8)
        time.sleep(0.25)
        m = r.n()
        time.sleep(avg)
        a = r.since(m)
        _, _, acc, _, tc = split(a)
        ang = cal.angle(acc)
        row = dict(idx=len(pts), phase=phase, cycle=cycle, dir=direction, servo_prev=prev, servo=servo,
                   mpu=float(ang.mean()), std=float(ang.std()), temp=float(tc.mean()), quiet=ok)
        pts.append(row)
        tags.append((m, m + len(a), phase, row["idx"]))
        wp.writerow([row["idx"], phase, cycle, direction, f"{prev:.2f}", f"{servo:.2f}", f"{row['mpu']:.4f}",
                     f"{row['std']:.4f}", f"{row['temp']:.2f}", int(ok), f"{time.time()-t_start:.1f}"])
        fpts.flush()
        cur["servo"] = servo
        return row

    dyn_events = []
    try:
        if r.n() < 50:
            sys.exit("no data from board")
        for mm in r.msgs:
            print(mm)
        r.servo(0); time.sleep(3.0)
        m = r.n(); time.sleep(5.0)
        _, _, acc0, g0, _ = split(r.since(m))
        bias = g0.mean(0)
        cal.phi0 = float(np.mean(cal.phi(acc0)))
        print(f"gyro bias {np.round(bias,3)}  phi0 {cal.phi0:.3f} (old {cal.phi0_old:.3f})")
        raw0 = m

        # ---- stair
        coarse = [0, 10, 20, 30]
        fine_even = list(np.arange(40, 181, 2.0))
        fine_odd = list(np.arange(41, 180, 2.0))
        for c in range(args.cycles):
            fine = fine_odd if c == 1 else fine_even
            upseq = coarse + fine + ([180.0] if c == 1 else [])
            dnseq = list(reversed(upseq[:-1])) if c != 1 else list(reversed(upseq[:-1]))
            for a in upseq:
                row = go(float(a), "stair", c, "up", bias)
                print(f"[stair c{c} up  ] servo {a:6.1f} mpu {row['mpu']:7.3f} ±{row['std']:.3f} {'' if row['quiet'] else 'NQ'}")
            if c == 0:
                top = [p for p in pts if p["servo"] >= 170]
                if np.mean([p["mpu"] for p in top]) < 8:
                    sys.exit("coupling lost: MPU barely moved at servo>=170. Check rope/horn.")
            for a in dnseq:
                row = go(float(a), "stair", c, "down", bias)
                print(f"[stair c{c} down] servo {a:6.1f} mpu {row['mpu']:7.3f} ±{row['std']:.3f} {'' if row['quiet'] else 'NQ'}")

        # ---- random targets
        for i in range(args.nrand):
            tgt = float(rng.uniform(45, 180)) if rng.random() < 0.85 else float(rng.uniform(0, 45))
            tgt = round(tgt, 1)
            row = go(tgt, "rand", 0, "up" if tgt > cur["servo"] else "down", bias)
            print(f"[rand {i+1}/{args.nrand}] servo {tgt:6.1f} mpu {row['mpu']:7.3f} ±{row['std']:.3f}")

        # ---- dynamics (full-rate)
        go(0.0, "stair", -1, "down", bias)
        for lo, hi in ((60.0, 150.0), (90.0, 130.0), (100.0, 180.0)):
            for k in range(3):
                for tgt, nm in ((lo, "dyn_lo"), (hi, "dyn_hi")):
                    r.servo(tgt)
                    m = r.n(); time.sleep(4.0)
                    dyn_events.append((m, r.n(), tgt, lo, hi, k))
                    tags.append((m, r.n(), nm, len(dyn_events) - 1))
                    cur["servo"] = tgt
                    print(f"[dyn {lo:.0f}<->{hi:.0f} #{k}] -> {tgt:.0f}")
    finally:
        try:
            r.servo(0); time.sleep(1.5)
        finally:
            fpts.close()
            rows = np.array(r.rows)
            r.close()
            if len(rows):
                tag_arr = [""] * len(rows)
                for s0, s1, ph, ix in tags:
                    for k in range(s0, min(s1, len(rows))):
                        tag_arr[k] = f"{ph}:{ix}"
                t, sv, acc, gy, tc = split(rows)
                ang = cal.angle(acc) if cal.phi0 is not None else np.zeros(len(rows))
                with open(os.path.join(args.out, "raw_log.csv"), "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["t_ms", "servo_deg", "mpu_acc_deg", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps",
                                "gz_dps", "temp_c", "tag"])
                    for k in range(len(rows)):
                        w.writerow([int(t[k]), f"{sv[k]:.2f}", f"{ang[k]:.3f}", *[f"{x:.4f}" for x in acc[k]],
                                    *[f"{x:.3f}" for x in gy[k]], f"{tc[k]:.2f}", tag_arr[k]])
            json.dump(dict(phi0_deg=cal.phi0, gyro_bias_dps=list(map(float, bias)), axis=cal.n.tolist(),
                           plane_u=cal.u.tolist(), plane_v=cal.v.tolist(), sign=cal.sign,
                           dyn_events=[list(map(float, e)) for e in dyn_events],
                           duration_s=time.time() - t_start, avg_s=args.avg),
                      open(os.path.join(args.out, "meta.json"), "w"), indent=2)
            print("saved", os.path.abspath(args.out))


if __name__ == "__main__":
    main()
