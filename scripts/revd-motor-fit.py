#!/usr/bin/env python3
"""Identify the RevD J3/J4 motor model and floor load from the 2026-12-02 trials.

  python3 scripts/revd-motor-fit.py            # fit, print parameters and hold-out errors
  python3 scripts/revd-motor-fit.py --json build/revd-fit.json

Needs numpy, scipy and a C++ compiler. The plant equations are the ones the
simulator uses (sim/fwsim/MotorPlant.h), compiled into a small shared library
so the fit and fwsim cannot drift apart.

Fit / validation split (file names in sim/data/revd-20261202/trials):
  1. Motors, wheels in the air, open-loop replay of the logged duty:
       fit  left-cal-20-a, bench-forward, bench-left-pivot, bench-right-pivot
     closed-loop hold-out (firmware PI replica + x4 encoder quantisation):
       left-cal-20-b, left-cal-22-a, left-cal-25-a, j3-reverse-recheck,
       right-wheel-bench/pid-*.csv
  2. Floor load (rolling + pivot scrub, inertia factor fixed at 1), closed-loop
     replay of the logged wheel targets:
       fit  mounted-straight-a, mounted-left90-a, mounted-right90-a
       hold-out: every other mounted-*, demo-* and straight-heading-retry
  3. Effective track width from gyro yaw vs encoder difference on the same
     three floor runs (wheel radius 32.5 mm from CAD, not measured).
The full firmware is then checked against the hold-out runs with fwsim
(scripts/revd-sim-compare.py).
"""
import argparse, csv, ctypes, glob, json, os, subprocess, sys
import numpy as np
from scipy.optimize import least_squares, minimize, minimize_scalar

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, 'sim', 'data', 'revd-20261202')
TRIALS = os.path.join(DATA, 'trials')
BUILD = os.path.join(ROOT, 'build')
CPR = {'L': 2775.6667, 'R': 2712.2}
GAINS = {'L': (20.0, 150.0), 'R': (25.0, 150.0)}
WHEEL_RADIUS = 0.0325

LIB_SRC = r'''
#include "MotorPlant.h"
#include <cmath>
using namespace fwsim;
static DcMotorParams params(const double* p) { return DcMotorParams{p[0], p[1], p[2], p[3], p[4], p[5], p[6]}; }
// Firmware motors.cpp: physical = invert ? -u : u; physical > 0 -> IN2 LOW,
// IN1 PWM (fast decay); physical < 0 -> IN2 HIGH, IN1 PWM 1-|u| (slow decay);
// |u| < MOTOR_DEADBAND (0.02) -> both LOW (coast).
static Decay mode(double u) { return std::abs(u) < 0.02 ? Decay::Coast : (u > 0 ? Decay::Fast : Decay::Slow); }
static int substeps(double T) { int m = T > 0 ? (int)std::lround(T / 5e-4) : 1; return m < 1 ? 1 : m; }
extern "C" {
// Open loop: duty[k] (firmware sign) acts from t[k] to t[k+1]. out[k] = mean
// wheel speed over (t[k-1], t[k]], as the firmware measures it.
void replay(const double* t, const double* duty, int n, const double* prm, int invert,
            double load, double rho, double* out) {
  DcMotorParams p = params(prm); const double s = invert ? -1.0 : 1.0; double w = 0; out[0] = 0;
  for (int k = 1; k < n; ++k) {
    const double T = t[k] - t[k - 1]; const int m = substeps(T); const double h = T / m;
    const double u = s * duty[k - 1]; double th = 0;
    for (int i = 0; i < m; ++i) { const double w2 = dcMotorStep(p, w, u, mode(u), load, h / rho); th += 0.5 * (w + w2) * h; w = w2; }
    out[k] = s * th / T;
  }
}
// Closed loop: Controller::duty of RevD_DualWheelBench.ino (Kd = 0) tracking
// target[k] with x4 encoder counts.
void closedLoop(const double* t, const double* target, int n, const double* prm, int invert,
                double load, double rho, double kp, double ki, double cpr, double* om, double* du) {
  DcMotorParams p = params(prm); const double s = invert ? -1.0 : 1.0, LIMIT = 0.70 * 255;
  double w = 0, theta = 0, integral = 0, duty = 0; long long prev = 0; om[0] = du[0] = 0;
  for (int k = 1; k < n; ++k) {
    const double T = t[k] - t[k - 1]; const int m = substeps(T); const double h = T / m; const double u = s * duty;
    for (int i = 0; i < m; ++i) { w = dcMotorStep(p, w, u, mode(u), load, h / rho); theta += w * h; }
    const long long count = (long long)std::floor(s * theta * cpr / (2 * M_PI));
    const double meas = (count - prev) * 2 * M_PI / (cpr * T); prev = count; om[k] = meas;
    const double tg = target[k];
    if (tg == 0) { duty = 0; integral = 0; du[k] = 0; continue; }
    const double sign = tg > 0 ? 1 : -1, err = std::abs(tg) - sign * meas, pd = kp * err;
    const double next = std::min(std::max(integral + ki * err * T, -LIMIT), LIMIT);
    if (!((pd + next > LIMIT && err > 0) || (pd + next < 0 && err < 0))) integral = next;
    duty = sign * std::min(std::max(pd + integral, 0.0), LIMIT) / 255; du[k] = duty;
  }
}
}
'''

_lib = None
def lib():
    global _lib
    if _lib is None:
        os.makedirs(BUILD, exist_ok=True)
        src, so = os.path.join(BUILD, 'revd_motor_fit.cpp'), os.path.join(BUILD, 'librevd_motor_fit.so')
        with open(src, 'w') as f: f.write(LIB_SRC)
        subprocess.check_call([os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-shared', '-fPIC',
                               '-I', os.path.join(ROOT, 'sim', 'fwsim'), src, '-o', so])
        _lib = ctypes.CDLL(so)
        D, I, F = ctypes.POINTER(ctypes.c_double), ctypes.c_int, ctypes.c_double
        _lib.replay.argtypes = [D, D, I, D, I, F, F, D]
        _lib.closedLoop.argtypes = [D, D, I, D, I, F, F, F, F, F, D, D]
    return _lib

def _p(a): return np.ascontiguousarray(a, float).ctypes.data_as(ctypes.POINTER(ctypes.c_double))
def prm(p): return np.array([p['w0'], p['tau'], p['beta'], p['f'], p['fs'], p['n'], p['u0']], float)

def replay(t, duty, p, invert, load=0.0, rho=1.0):
    t, duty, pr, out = [np.ascontiguousarray(x, float) for x in (t, duty, prm(p), np.zeros(len(t)))]
    lib().replay(_p(t), _p(duty), len(t), _p(pr), int(invert), load, rho, _p(out))
    return out

def closed_loop(t, target, p, side, load=0.0, rho=1.0, kp=None):
    kp0, ki = GAINS[side]
    t, tg, pr = [np.ascontiguousarray(x, float) for x in (t, target, prm(p))]
    om, du = np.zeros(len(t)), np.zeros(len(t))
    lib().closedLoop(_p(t), _p(tg), len(t), _p(pr), int(side == 'R'), load, rho,
                     kp if kp is not None else kp0, ki, CPR[side], _p(om), _p(du))
    return om, du

def trials():
    with open(os.path.join(TRIALS, 'trials.jsonl'), encoding='utf-8-sig') as f:
        return {d['name']: d for d in (json.loads(l) for l in f if l.strip())}

def load(name):
    """Trial CSV by trial name (trials.jsonl) or file name."""
    fn = name if name.endswith('.csv') else trials()[name]['csv']
    with open(os.path.join(TRIALS, fn)) as f:
        rows = list(csv.DictReader(f))
    d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    d.setdefault('gz_dps', np.full(len(rows), np.nan))
    d['t'] = d['ms'] / 1000.0
    act = np.nonzero((d['targetL'] != 0) | (d['targetR'] != 0))[0]
    d['i0'], d['i1'] = (int(act[0]), int(act[-1])) if len(act) else (None, None)
    return d

BENCH_FIT = {'L': ['left-cal-20-a', 'bench-forward', 'bench-left-pivot', 'bench-right-pivot'],
             'R': ['bench-forward', 'bench-left-pivot', 'bench-right-pivot']}
FLOOR_FIT = ['mounted-straight-a', 'mounted-left90-a', 'mounted-right90-a']
FLOOR_HOLD = ['mounted-straight-trim', 'mounted-straight-repeat', 'demo-forward', 'demo-straight-4s',
              'straight-heading-retry', 'mounted-left90-repeat', 'mounted-right90-repeat', 'demo-left',
              'demo-right', 'mounted-left-short']

def motor(v):
    v = np.abs(v)  # w0 tau beta f u0 n; breakaway friction = kinetic (see doc)
    return dict(w0=v[0], tau=v[1], beta=v[2], f=v[3], fs=v[3], u0=v[4], n=v[5])

def fit_bench():
    out = {}
    for side, names in BENCH_FIT.items():
        data = [load(n) for n in names]
        def resid(v):
            p = motor(v)
            return np.concatenate([(replay(d['t'], d['duty' + side], p, side == 'R') - d['omega' + side])[d['t'] >= d['t'][d['i0']] - 0.05] for d in data])
        best = None
        for u00 in (0.1, 0.4):
            for tau0 in (0.05, 0.15):
                for b0, n0 in ((0.3, 1.0), (1.0, 2.0)):
                    ls = least_squares(resid, [20, tau0, b0, 10, u00, n0], diff_step=1e-3,
                                       bounds=([5, 0.01, 0.01, 0, 0, 0.0], [80, 1.0, 50, 150, 0.7, 6]))
                    nm = minimize(lambda v: np.sum(resid(v) ** 2), ls.x, method='Nelder-Mead',
                                  options=dict(maxiter=3000, xatol=1e-5, fatol=1e-6))
                    if best is None or nm.fun < best.fun: best = nm
        out[side] = motor(best.x)
        out[side]['rms_fit'] = float(np.sqrt(best.fun / len(resid(best.x))))
    return out

def step_metrics(t, om, tg):
    act = np.nonzero(tg != 0)[0]; i0, i1 = act[0], act[-1]; A = abs(tg[i1]); sg = np.sign(tg[i1])
    seg, ts = om[i0:i1 + 1] * sg, t[i0:i1 + 1] - t[i0]
    bad = np.nonzero(np.abs(seg - A) > 0.05 * A)[0]
    settle = ts[bad[-1] + 1] if len(bad) and bad[-1] + 1 < len(ts) else (0.0 if not len(bad) else np.nan)
    return dict(overshoot=100 * (seg.max() - A) / A, settle=settle, tail=seg[ts >= ts[-1] - 0.5].mean())

def bench_holdout(P):
    rows, tr = [], trials()
    for name in ('left-cal-20-b', 'left-cal-22-a', 'left-cal-25-a', 'j3-reverse-recheck'):
        d = load(name); kp = float(tr[name]['leftGains'].split()[0])
        om, _ = closed_loop(d['t'], d['targetL'], P['L'], 'L', kp=kp)
        rows.append(dict(name=name, side='L', real=step_metrics(d['t'], d['omegaL'], d['targetL']),
                         sim=step_metrics(d['t'], om, d['targetL']),
                         rms=float(np.sqrt(np.mean((om - d['omegaL'])[d['targetL'] != 0] ** 2)))))
    for fn in sorted(glob.glob(os.path.join(DATA, 'right-wheel-bench', 'pid-*.csv'))):
        with open(fn) as f: r = list(csv.DictReader(f))
        t = np.array([float(x['t_s']) for x in r]); tg = np.array([float(x['target_rad_s']) for x in r])
        meas = np.array([float(x['omega_rad_s']) for x in r])
        kp, ki, kd = (float(x) for x in os.path.basename(fn).split('-')[1].split('_'))
        if kd != 0 or ki != 150: continue
        om, _ = closed_loop(t, tg, P['R'], 'R', kp=kp)
        rows.append(dict(name=os.path.basename(fn), side='R', real=step_metrics(t, meas, tg), sim=step_metrics(t, om, tg),
                         rms=float(np.sqrt(np.mean((om - meas)[tg != 0] ** 2)))))
    return rows

def is_pivot(d): return bool(np.any(d['targetL'] * d['targetR'] < 0))

def floor_resid(P, v, names):
    rho, roll, scrub = v
    out = []
    for n in names:
        d = load(n); m = (d['t'] >= d['t'][d['i0']]) & (np.arange(len(d['t'])) <= d['i1'])
        for s in 'LR':
            om, du = closed_loop(d['t'], d['target' + s], P[s], s, max(roll + (scrub if is_pivot(d) else 0), 0), rho)
            out += [(om - d['omega' + s])[m], 5.0 * (du - d['duty' + s])[m]]  # duty x5 ~ rad/s scale
    return np.concatenate(out)

def fit_floor(P):
    nm = minimize(lambda v: np.sum(floor_resid(P, [1.0, v[0], v[1]], FLOOR_FIT) ** 2), [3, 5], method='Nelder-Mead')
    v = [1.0, max(nm.x[0], 0), max(nm.x[1], 0)]
    rms = lambda names: float(np.sqrt(np.mean(floor_resid(P, v, names) ** 2)))
    return dict(rho=1.0, roll=v[1], scrub=v[2], rms_fit=rms(FLOOR_FIT),
                rms_holdout={n: rms([n]) for n in FLOOR_HOLD})

def yaw_resid(b, names):
    e = []
    for n in names:
        d = load(n); dt = np.diff(d['t'], prepend=d['t'][0])
        yk = np.rad2deg(np.cumsum((d['omegaR'] - d['omegaL']) * dt) * WHEEL_RADIUS / b)
        ok = np.isfinite(d['yaw_deg']) & (np.arange(len(dt)) >= d['i0'])
        e.append((yk - yk[d['i0']] - (d['yaw_deg'] - d['yaw_deg'][d['i0']]))[ok])
    return np.concatenate(e)

def fit_track():
    r = minimize_scalar(lambda b: np.sum(yaw_resid(b, FLOOR_FIT) ** 2), bounds=(0.08, 0.3), method='bounded')
    return dict(track_width=float(r.x), rms_fit_deg=float(np.sqrt(np.mean(yaw_resid(r.x, FLOOR_FIT) ** 2))),
                rms_holdout_deg=float(np.sqrt(np.mean(yaw_resid(r.x, FLOOR_HOLD) ** 2))))

def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--json', help='write all results to this file')
    a = ap.parse_args()
    P = fit_bench()
    print('Bench motor fit (open loop, logged duty):')
    for s in 'LR':
        print(f"  {s}: " + ' '.join(f"{k}={P[s][k]:.4g}" for k in ('w0', 'tau', 'beta', 'f', 'u0', 'n')) + f"  rms {P[s]['rms_fit']:.3f} rad/s")
    H = bench_holdout(P)
    print('Bench hold-out (closed loop): overshoot % / settle s / tail rad/s, real vs sim')
    for r in H:
        R, S = r['real'], r['sim']
        print(f"  {r['name']:30s} {r['side']}  {R['overshoot']:5.2f} {R['settle']:.2f} {R['tail']:.3f} | {S['overshoot']:5.2f} {S['settle']:.2f} {S['tail']:.3f} | rms {r['rms']:.3f}")
    F = fit_floor(P)
    print(f"Floor load: roll={F['roll']:.3f} scrub={F['scrub']:.3f} rad/s^2 (inertia factor 1), fit rms {F['rms_fit']:.3f}")
    for n, v in F['rms_holdout'].items(): print(f"  hold-out {n:26s} rms {v:.3f}")
    T = fit_track()
    print(f"Effective track width {T['track_width']*1000:.1f} mm (r = 32.5 mm), yaw rms fit {T['rms_fit_deg']:.2f} deg, hold-out {T['rms_holdout_deg']:.2f} deg")
    if a.json:
        with open(a.json, 'w') as f: json.dump(dict(motor=P, bench_holdout=H, floor=F, track=T), f, indent=1, default=float)

if __name__ == '__main__':
    main()
