"""Fit transfer function (backlash + static nonlinearity + first-order lag) and train inverse NN.

Usage: python fit_train.py [--data ../logs/fine] [--hdr ../firmware/ctrl/nn_model.h]
Inverse NN: inputs [target_mpu, current_mpu, last_servo] -> servo command. Exports C header for the ESP32.
"""
import argparse, json, os
import numpy as np, pandas as pd, torch
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares, curve_fit

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="../logs/fine")
ap.add_argument("--hdr", default="../firmware/ctrl/nn_model.h")
ap.add_argument("--nval", type=int, default=30)
ap.add_argument("--seed", type=int, default=0)
args = ap.parse_args()
D = args.data
pts = pd.read_csv(os.path.join(D, "points.csv"))
meta = json.load(open(os.path.join(D, "meta.json")))
pts = pts[pts.quiet == 1].reset_index(drop=True)
pts = pts[pts.cycle >= 0].reset_index(drop=True) if (pts.cycle >= 0).any() else pts
# first up-pass = tendon conditioning (differs from later cycles): exclude from fit/training
pts = pts[~((pts.phase == 'stair') & (pts.cycle == 0) & (pts.dir == 'up'))].reset_index(drop=True)
X = pts.servo.values; Y = pts.mpu_deg.values
print(f"{len(pts)} settled points; phases:", pts.phase.value_counts().to_dict())
print(f"mean point noise (std over avg window): {pts.mpu_std_deg.mean():.3f} deg -> mean err {pts.mpu_std_deg.mean()/np.sqrt(150):.4f} deg")

# ------------------------------------------------------------------ Hammerstein: backlash(play) + monotone f
KN = np.arange(20, 181, 10.0)


def play(x, h, e0=0.0):
    e = np.empty(len(x)); c = e0
    for i, v in enumerate(x):
        c = min(max(c, v - h), v + h); e[i] = c
    return e


def fmap(p):
    dv = np.log1p(np.exp(p[2:]))          # >=0 increments
    vals = p[1] + np.concatenate([[0], np.cumsum(dv)])
    return PchipInterpolator(KN, vals, extrapolate=True), vals


def ham(p, x, e0=0.0):
    f, _ = fmap(p)
    e = play(x, p[0], e0)
    return np.where(e < KN[0], p[1], f(np.clip(e, KN[0], KN[-1]))), e


def res(p):
    return ham(p, X)[0] - Y


p0 = np.r_[3.0, 0.0, np.full(len(KN) - 1, 0.5)]
lb = np.r_[0.0, -5.0, np.full(len(KN) - 1, -30.0)]; ub = np.r_[15.0, 5.0, np.full(len(KN) - 1, 30.0)]
sol = least_squares(res, p0, bounds=(lb, ub))
P = sol.x
yh, _ = ham(P, X)
rms_h = float(np.sqrt(np.mean((yh - Y) ** 2)))
rms_lin = float(np.sqrt(np.mean((np.polyval(np.polyfit(X, Y, 1), X) - Y) ** 2)))
rms_poly = float(np.sqrt(np.mean((np.polyval(np.polyfit(X, Y, 7), X) - Y) ** 2)))
print(f"static fit rms: linear {rms_lin:.3f}  poly7 (no hyst) {rms_poly:.3f}  backlash+PCHIP {rms_h:.3f} deg ; backlash half-width h={P[0]:.2f} deg(servo)")

# ------------------------------------------------------------------ dynamics (FOPDT on dyn events)
rp = os.path.join(D, "raw_log.csv")
raw = pd.read_csv(rp if os.path.exists(rp) else rp + ".gz")
ev = meta["dyn_events"]
dyn = []
for i, e in enumerate(ev):
    for nm in ("dyn_lo", "dyn_hi"):
        s = raw[raw.tag == f"{nm}:{i}"]
        if len(s) > 100:
            t = (s.t_ms.values - s.t_ms.values[0]) / 1000.0; y = s.mpu_acc_deg.values
            tgt = e[2]

            def fn(t, y0, yinf, L, tau):
                return y0 + (yinf - y0) * (1 - np.exp(-np.clip(t - L, 0, None) / tau))
            try:
                po, _ = curve_fit(fn, t, y, p0=[y[0], y[-1], 0.1, 0.3], bounds=([-5, -5, 0, 0.01], [60, 60, 1.5, 5]))
                dyn.append(dict(event=i, target=tgt, y0=po[0], yinf=po[1], L=po[2], tau=po[3],
                                rms=float(np.sqrt(np.mean((fn(t, *po) - y) ** 2))), up=bool(po[1] > po[0])))
            except Exception as ex:
                print("dyn fit fail", i, ex)
dd = pd.DataFrame(dyn)
if len(dd):
    print(dd.groupby("up")[["L", "tau", "rms"]].agg(["mean", "std"]).round(3))
    L_up, tau_up = dd[dd.up].L.median(), dd[dd.up].tau.median()
    L_dn, tau_dn = dd[~dd.up].L.median(), dd[~dd.up].tau.median()
else:
    L_up = tau_up = L_dn = tau_dn = float("nan")

# ------------------------------------------------------------------ NN dataset
seq = pts.copy()
isup = np.r_[0, np.sign(np.diff(X))]
run_id = np.zeros(len(seq), int)
for i in range(1, len(seq)):                     # monotone runs on the staircase
    same = (seq.phase[i] == "stair" and seq.phase[i - 1] == "stair" and seq.cycle[i] == seq.cycle[i - 1]
            and seq.dir[i] == seq.dir[i - 1])
    run_id[i] = run_id[i - 1] if same else run_id[i - 1] + 1
rand_idx = np.where(seq.phase.values == "rand")[0]
val_set = set(rand_idx[-args.nval:]) if len(rand_idx) > args.nval else set()
YMIN = 3.0          # below this the tendon is slack (rest offset 0.5-1.8 deg drifts) -> not controllable
XACT = 55.0         # servo angles below this are dead zone: ambiguous labels, never train on them
YMAX = float(np.mean(Y[X >= 170]))
print(f"target range [{YMIN}, {YMAX:.2f}] deg")


def pairs(consec_only):
    out = []
    for i in range(1, len(seq)):
        if Y[i] < YMIN or X[i] < XACT or i in val_set:
            continue
        out.append((Y[i], Y[i - 1], X[i - 1], X[i], 1.0))
        if not consec_only:
            j = i - 2
            while j >= 0 and run_id[j] == run_id[i] and run_id[j] == run_id[i - 1]:
                out.append((Y[i], Y[j], X[j], X[i], 0.25)); j -= 1
    return np.array(out)


def synth(n, rng):
    """pairs from the fitted model (random walks) - fills state space."""
    f = fmap(P)[0]
    out = []; c = 0.0; prev = (0.0, 0.0)
    for _ in range(n):
        xn = float(rng.uniform(55, 180)) if rng.random() < 0.9 else float(rng.uniform(0, 55))
        c = min(max(c, xn - P[0]), xn + P[0])
        yn = float(f(np.clip(c, KN[0], KN[-1]))) if c >= KN[0] else float(P[1])
        if yn >= YMIN and xn >= XACT:
            out.append((yn, prev[1], prev[0], xn, 0.3))
        prev = (xn, yn)
    return np.array(out)


rng = np.random.default_rng(args.seed)
real = pairs(False)
syn = synth(3000, rng)
print(f"pairs: real {len(real)} (aug incl.), synthetic {len(syn)}")

# validation set = held-out rand points (consecutive pairs)
val = np.array([(Y[i], Y[i - 1], X[i - 1], X[i], 1.0) for i in sorted(val_set) if i > 0 and Y[i] >= YMIN and X[i] >= XACT])
print(f"validation pairs: {len(val)}")


def feat(a):
    return np.c_[a[:, 0] / 35.0, a[:, 1] / 35.0, a[:, 2] / 180.0].astype(np.float32)


class Net(torch.nn.Module):
    def __init__(self, h):
        super().__init__()
        self.l1 = torch.nn.Linear(3, h); self.l2 = torch.nn.Linear(h, h); self.l3 = torch.nn.Linear(h, 1)

    def forward(self, x):
        return self.l3(torch.tanh(self.l2(torch.tanh(self.l1(x))))).squeeze(-1)


def train(h, use_syn, wd, epochs=3000):
    torch.manual_seed(args.seed)
    data = np.vstack([real, syn]) if use_syn else real
    xt = torch.tensor(feat(data)); yt = torch.tensor((data[:, 3] / 180.0).astype(np.float32))
    wt = torch.tensor(data[:, 4].astype(np.float32))
    net = Net(h)
    opt = torch.optim.Adam(net.parameters(), lr=3e-3, weight_decay=wd)
    sch = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    for ep in range(epochs):
        opt.zero_grad()
        loss = (wt * (net(xt) - yt) ** 2).mean()
        loss.backward(); opt.step(); sch.step()
    return net


def eval_val(net):
    """servo-deg error and mpu error ~ local plant gain * servo error, on held-out pairs."""
    if len(val) == 0:
        return float("nan"), float("nan")
    with torch.no_grad():
        xh = net(torch.tensor(feat(val))).numpy() * 180.0
    es = xh - val[:, 3]
    gl = np.clip(np.gradient(fmap(P)[0](np.arange(20, 181.0)), np.arange(20, 181.0)), 0.02, None)
    em = np.interp(val[:, 3], np.arange(20, 181.0), gl) * es
    return float(np.sqrt(np.mean(es ** 2))), float(np.sqrt(np.mean(em ** 2)))


# baselines on validation: direction-agnostic lookup (inverse of mean f) and play-inverse of Hammerstein
def inv_ham(ytgt, xlast_state_e):
    f, vals = fmap(P)
    grid = np.linspace(KN[0], KN[-1], 4000)
    fv = f(grid)
    e_need = np.interp(ytgt, fv, grid)
    # move to e_need: servo must go beyond by h in direction of motion
    return e_need + (P[0] if e_need > xlast_state_e else -P[0])


if len(val):
    vi = sorted(i for i in val_set if i > 0 and Y[i] >= YMIN and X[i] >= XACT)
    base = np.array([inv_ham(Y[i], play(X[:i], P[0])[-1]) for i in vi])
    print(f"baseline inverse(Hammerstein) servo rmse {np.sqrt(np.mean((base - X[vi])**2)):.2f} deg")

best = None
for h in (8, 16, 24):
    for us in (False, True):
        for wd in (0.0, 1e-5):
            net = train(h, us, wd)
            es, em = eval_val(net)
            print(f"  h={h} syn={us} wd={wd}: val servo rmse {es:.2f} deg, model-loop mpu rmse {em:.3f} deg")
            score = em if not np.isnan(em) else es
            if best is None or score < best[0]:
                best = (score, h, us, wd, net)
score, H, US, WD, net = best
print(f"best: hidden {H}, synth {US}, wd {WD}, val mpu rmse {score:.3f}")
# retrain final on everything incl. val points
val_set_backup = val_set
val_set = set()
real = pairs(False)
net = train(H, US, WD, epochs=4000)
val_set = val_set_backup

# ------------------------------------------------------------------ export header
sd = {k: v.detach().numpy() for k, v in net.state_dict().items()}


def carr(name, a):
    a = np.asarray(a, dtype=np.float32).ravel()
    return f"static const float {name}[{len(a)}] = {{" + ", ".join(f"{v:.8e}f" for v in a) + "};\n"


cal = json.load(open(os.path.join(D, "meta.json")))
with open(args.hdr, "w") as f:
    f.write("// generated by src/fit_train.py - do not edit\n#pragma once\n")
    f.write(f"#define NN_H {H}\n")
    f.write(f"static const float NN_Y_MIN = {YMIN}f, NN_Y_MAX = {YMAX:.4f}f;\n")
    f.write(carr("NN_W1", sd["l1.weight"]) + carr("NN_B1", sd["l1.bias"]))
    f.write(carr("NN_W2", sd["l2.weight"]) + carr("NN_B2", sd["l2.bias"]))
    f.write(carr("NN_W3", sd["l3.weight"]) + carr("NN_B3", sd["l3.bias"]))
    f.write("// MPU calibration (accel angle: p=a-(a.n)n; phi=atan2(p.v,p.u); angle=SIGN*(phi-PHI0))\n")
    f.write(carr("CAL_N", cal["axis"]) + carr("CAL_U", cal["plane_u"]) + carr("CAL_V", cal["plane_v"]))
    f.write(f"static const float CAL_SIGN = {cal['sign']:.1f}f, CAL_PHI0 = {cal['phi0_deg']:.5f}f;\n")
    f.write(carr("CAL_GBIAS", cal["gyro_bias_dps"]))
    gloc = float(np.max(np.gradient(fmap(P)[0](np.linspace(60, 160, 200)), np.linspace(60, 160, 200))))
    f.write(f"static const float PLANT_GAIN = {gloc:.4f}f;  // max d(mpu)/d(servo) [deg/deg]\n")
print("wrote", args.hdr)

# ------------------------------------------------------------------ outputs
tf = dict(static=dict(model="backlash(play h) -> monotone PCHIP f(e)", h_servo_deg=float(P[0]), offset=float(P[1]),
                      knots_servo=KN.tolist(), knots_mpu=fmap(P)[1].tolist(), rms_deg=rms_h,
                      rms_linear=rms_lin, rms_poly7_nohyst=rms_poly),
          dynamics=dict(L_up=float(L_up), tau_up=float(tau_up), L_down=float(L_dn), tau_down=float(tau_dn)),
          nn=dict(hidden=H, synth=US, wd=WD, val_mpu_rmse_est=float(score), y_range=[YMIN, YMAX]),
          form="G(s) = e^{-Ls}/(tau s+1) * f(backlash_h(servo))")
json.dump(tf, open(os.path.join(D, "tf.json"), "w"), indent=2)

import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1, 3, figsize=(18, 5))
st = pts[pts.phase == "stair"]
for d, c in (("up", "tab:blue"), ("down", "tab:red")):
    s = st[st.dir == d]; ax[0].plot(s.servo, s.mpu_deg, ".", color=c, ms=4, label=f"stair {d}")
rn = pts[pts.phase == "rand"]; ax[0].plot(rn.servo, rn.mpu_deg, "x", color="g", ms=4, label="random")
xs = np.arange(0, 180.1, 0.5)
ax[0].plot(xs, ham(P, np.r_[xs, xs[::-1]])[0][:len(xs)], "k-", lw=1, label="fit up")
ax[0].plot(xs[::-1], ham(P, np.r_[xs, xs[::-1]])[0][len(xs):], "m-", lw=1, label="fit down")
ax[0].set_xlabel("servo [deg]"); ax[0].set_ylabel("MPU [deg]"); ax[0].legend(); ax[0].grid(alpha=.3)
ax[0].set_title(f"Static map + backlash/PCHIP fit (rms {rms_h:.3f} deg)")
ax[1].plot(X, yh - Y, ".", ms=3); ax[1].set_title("Fit residual (model - data)"); ax[1].set_xlabel("servo [deg]")
ax[1].set_ylabel("deg"); ax[1].grid(alpha=.3)
with torch.no_grad():
    allp = np.vstack([real, val]) if len(val) else real
    pr = net(torch.tensor(feat(allp))).numpy() * 180
ax[2].plot(allp[:, 3], pr, ".", ms=2); ax[2].plot([0, 180], [0, 180], "k--", lw=.8)
ax[2].set_xlabel("measured servo cmd [deg]"); ax[2].set_ylabel("NN predicted servo [deg]"); ax[2].grid(alpha=.3)
ax[2].set_title("Inverse NN (train+val pairs)")
fig.tight_layout(); fig.savefig(os.path.join(D, "tf_nn.png"), dpi=120)
print(json.dumps(tf["static"] | {"knots_servo": None, "knots_mpu": None}), tf["dynamics"])
