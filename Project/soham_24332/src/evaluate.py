"""Evaluate the on-ESP NN controller: accuracy on random targets (FF only vs FF+trim) and recall (repeatability).

Usage: python evaluate.py [COM17] [--out ../logs/eval] [--n 40] [--ymax 32] [--trim-only] [--reps 3]
Needs firmware env 'ctrl' flashed. Servo ends at 0.
"""
import argparse, csv, json, os, queue, threading, time
import numpy as np, serial

ap = argparse.ArgumentParser()
ap.add_argument("port", nargs="?", default="COM17")
ap.add_argument("--out", default="../logs/eval")
ap.add_argument("--n", type=int, default=40)
ap.add_argument("--ymax", type=float, default=32.0)
ap.add_argument("--seed", type=int, default=11)
ap.add_argument("--trim-only", action="store_true")
ap.add_argument("--reps", type=int, default=5)
args = ap.parse_args()
os.makedirs(args.out, exist_ok=True)

s = serial.Serial(args.port, 115200, timeout=0.1); s.dtr = True
q = queue.Queue(); stream = []; run = True


def rd():
    buf = b""
    while run:
        buf += s.read(1024)
        *lines, buf = buf.split(b"\n")
        for l in lines:
            l = l.decode(errors="ignore").strip()
            if l.startswith("#"):
                q.put(l)
            else:
                try:
                    stream.append([float(x) for x in l.split(",")])
                except ValueError:
                    pass


threading.Thread(target=rd, daemon=True).start()
time.sleep(1.0)
t0 = time.time()
while len(stream) < 20 and time.time() - t0 < 15:      # firmware takes ~5 s to boot (bias measure)
    time.sleep(0.2)
assert len(stream) >= 20, "no stream - flash env ctrl first"


def cmd(c): s.write((c + "\n").encode())


def drain():
    while not q.empty():
        q.get()


def goto(y, trim, timeout=30):
    drain(); cmd(f"C{1 if trim else 0}"); time.sleep(0.05)
    m = len(stream); cmd(f"T{y:.3f}"); t1 = time.time()
    while time.time() - t1 < timeout:
        try:
            l = q.get(timeout=0.2)
        except queue.Empty:
            continue
        if l.startswith("# DONE"):
            tgt, meas, err, srv, it, mode, tm = [float(x) for x in l.split()[2].split(",")]
            blk = np.array(stream[m:])
            return dict(target=tgt, meas=meas, err=err, servo=srv, iters=int(it), mode=int(mode),
                        t_s=(blk[-1, 0] - blk[0, 0]) / 1000.0, trace=blk)
    return None


rng = np.random.default_rng(args.seed)
targets = [round(float(rng.uniform(2, args.ymax)), 2) for _ in range(args.n)]
rows = []
try:
    cmd("A0"); time.sleep(3)
    for mode in ((1,) if args.trim_only else (0, 1)):
        for i, y in enumerate(targets):
            r = goto(y, mode == 1)
            if r is None:
                print("timeout", y); continue
            rows.append(dict(test="random", mode=("FF" if mode == 0 else "FF+trim"), i=i, target=y, meas=r["meas"],
                             err=r["err"], servo=r["servo"], iters=r["iters"], t_s=r["t_s"]))
            print(f"[{'FF ' if mode==0 else 'TRM'}] target {y:6.2f} meas {r['meas']:7.3f} err {r['err']:+.3f} servo {r['servo']:6.2f} it {r['iters']} t {r['t_s']:.1f}s")
    # recall: approach each level from above (after going to 33) and from below (after going to 0)
    levels = [8.0, 15.0, 22.0, 28.0]
    for mode in ((1,) if args.trim_only else (0, 1)):
        for lv in levels:
            for rep in range(args.reps):
                for side, pre in (("below", 0.0), ("above", args.ymax)):
                    if pre == 0.0:
                        cmd("A0"); time.sleep(1.2)
                    else:
                        goto(pre, False)
                    r = goto(lv, mode == 1)
                    if r is None:
                        continue
                    rows.append(dict(test="recall", mode=("FF" if mode == 0 else "FF+trim"), i=rep, target=lv, meas=r["meas"],
                                     err=r["err"], servo=r["servo"], iters=r["iters"], t_s=r["t_s"], side=side))
                    print(f"[recall {'FF ' if mode==0 else 'TRM'} {lv:4.0f} {side}] meas {r['meas']:7.3f} err {r['err']:+.3f}")
finally:
    cmd("A0"); time.sleep(1.5)
    run = False; time.sleep(0.3); s.close()

import pandas as pd
df = pd.DataFrame(rows)
df.to_csv(os.path.join(args.out, "eval.csv"), index=False)
summary = {}
for (test, mode), g in df.groupby(["test", "mode"]):
    e = g.err.values
    summary[f"{test}/{mode}"] = dict(n=len(e), mean_abs_err=float(np.abs(e).mean()), rms=float(np.sqrt(np.mean(e**2))),
                                     max_abs=float(np.abs(e).max()), bias=float(e.mean()), mean_settle_s=float(g.t_s.mean()),
                                     frac_within_0p1=float((np.abs(e) < 0.1).mean()))
rc = df[df.test == "recall"]
for (mode, lv, side), g in rc.groupby(["mode", "target", "side"]):
    summary.setdefault("recall_detail", {})[f"{mode}/{lv}/{side}"] = dict(mean_meas=float(g.meas.mean()), std=float(g.meas.std()))
for (mode, lv), g in rc.groupby(["mode", "target"]):
    summary.setdefault("recall_spread", {})[f"{mode}/{lv}"] = dict(all_std=float(g.meas.std()), above_minus_below=float(
        g[g.side == "above"].meas.mean() - g[g.side == "below"].meas.mean()))
json.dump(summary, open(os.path.join(args.out, "summary.json"), "w"), indent=2)
print(json.dumps({k: v for k, v in summary.items() if "/" in k and not k.startswith("recall_")}, indent=1))
print(json.dumps(summary.get("recall_spread", {}), indent=1))

import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1, 2, figsize=(13, 5))
for mode, c in (("FF", "tab:orange"), ("FF+trim", "tab:green")):
    g = df[(df.test == "random") & (df["mode"] == mode)]
    if len(g) == 0:
        continue
    ax[0].plot(g.target, g.err, "o", color=c, label=f"{mode} (rms {np.sqrt(np.mean(g.err**2)):.3f})")
ax[0].axhline(0, color="k", lw=.5); ax[0].set_xlabel("target MPU angle [deg]"); ax[0].set_ylabel("error = target - measured [deg]")
ax[0].set_title("Random target accuracy"); ax[0].legend(); ax[0].grid(alpha=.3)
for (mode, side), g in rc.groupby(["mode", "side"]):
    ax[1].plot(g.target + (0.15 if side == "above" else -0.15) + (0.4 if mode == "FF+trim" else 0), g.err, ".",
               label=f"{mode} from {side}")
ax[1].axhline(0, color="k", lw=.5); ax[1].set_xlabel("target [deg]"); ax[1].set_ylabel("error [deg]"); ax[1].legend(fontsize=7)
ax[1].set_title("Recall: repeat approaches from above / below"); ax[1].grid(alpha=.3)
fig.tight_layout(); fig.savefig(os.path.join(args.out, "eval.png"), dpi=120)
