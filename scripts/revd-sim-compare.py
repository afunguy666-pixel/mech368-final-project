#!/usr/bin/env python3
"""Compare the RevD_DualWheelBench firmware-in-the-loop runs with the car.

  bash scripts/run-fw-sim.sh --seeds 10 revd_dw_...        # or let this script run them:
  python3 scripts/revd-sim-compare.py --run --seeds 10 --plots docs/img/revd-sim

Reads the sketch's own CSV from build/fwsim-seeds/<scenario>-seed<N>.log and
the real logs from sim/data/revd-20261202/trials, and computes both with the
same code. Needs numpy (and matplotlib for --plots).

Lateral positions are dead-reckoned from each log in the same way for the car
and the simulation: wheel radius 32.5 mm (CAD, not measured), mean of the two
encoder speeds, gyro heading, no longitudinal wheel slip. They are not a
measured offset from the floor-tile seam.
"""
import argparse, json, os, re, subprocess, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import importlib.util
_spec = importlib.util.spec_from_file_location('fit', os.path.join(ROOT, 'scripts', 'revd-motor-fit.py'))
fit = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(fit)

R_WHEEL = 0.0325
SCEN = {
    'baseline': ('revd_dw_straight_baseline', ['demo-straight-4s']),
    'heading': ('revd_dw_straight_heading', ['straight-heading-retry']),
    'left': ('revd_dw_turn_left', ['mounted-left90-a', 'mounted-left90-repeat', 'demo-left']),
    'right': ('revd_dw_turn_right', ['mounted-right90-a', 'mounted-right90-repeat', 'demo-right']),
    'dropout': ('revd_dw_encoder_dropout', ['straight-heading-4s']),
    'dropout_motor': ('revd_dw_encoder_motor_dropout', ['straight-heading-4s']),
    'dropout_mid': ('revd_dw_encoder_dropout_midrun', []),
    'bench_left': ('revd_dw_bench_left_step', ['left-cal-20-a', 'left-cal-20-b']),
    'bench_forward': ('revd_dw_bench_forward', ['bench-forward']),
}
COLS = ['ms', 'targetL', 'omegaL', 'targetR', 'omegaR', 'dutyL', 'dutyR', 'yaw_deg', 'gz_dps']

def sim_log(path):
    rows, end, table = [], '', False
    with open(path) as f:
        for line in f:
            m = re.match(r'\[\s*[\d.]+ s\] robot> (.*)$', line.rstrip('\n'))
            if not m: continue
            s = m.group(1)
            if s.startswith('ms,targetL'): table, rows = True, []; continue
            if s.startswith('# end '): end, table = s[6:], False; continue
            if table and re.match(r'^\d', s): rows.append([float(x) for x in s.split(',')])
    a = np.array(rows)
    d = {c: a[:, i] for i, c in enumerate(COLS[:a.shape[1]])}
    d['t'] = d['ms'] / 1000
    act = np.nonzero((d['targetL'] != 0) | (d['targetR'] != 0))[0]
    d['i0'], d['i1'] = (int(act[0]), int(act[-1])) if len(act) else (None, None)
    d['end'] = end
    return d

def real_log(name):
    d = fit.load(name)
    d['end'] = fit.trials()[name]['status'][6:]
    return d

def yaw_at(d, sec):
    t0 = d['t'][d['i0']]
    return float(np.interp(t0 + sec, d['t'], d['yaw_deg']))

def launch(d, side):
    i0 = d['i0']; mv = np.nonzero(np.abs(d['omega' + side][i0:]) > 0.3)[0]
    return float(d['t'][i0 + mv[0]] - d['t'][i0]) if len(mv) else float('nan')

def track(d):
    """Dead-reckoned x (forward) and y (left), metres."""
    dt = np.diff(d['t'], prepend=d['t'][0])
    v = R_WHEEL * (d['omegaL'] + d['omegaR']) / 2
    psi = np.deg2rad(np.nan_to_num(d['yaw_deg']))
    return np.cumsum(v * np.cos(psi) * dt), np.cumsum(v * np.sin(psi) * dt)

def metrics(d):
    m = dict(end=d['end'].split()[0] if d['end'] else '', yaw_max_abs=float(np.nanmax(np.abs(d['yaw_deg']))),
             yaw_final=float(d['yaw_deg'][-1]), stop_s=float(d['t'][-1] - d['t'][d['i0']]))
    if d['i0'] is not None:
        m.update(yaw_0p5=yaw_at(d, 0.5), yaw_drive_end=float(d['yaw_deg'][d['i1']]),
                 launch_L=launch(d, 'L'), launch_R=launch(d, 'R'), drive_s=float(d['t'][d['i1']] - d['t'][d['i0']]))
        x, y = track(d); m.update(x_final=float(x[-1]), y_final=float(y[-1]), y_max_abs=float(np.max(np.abs(y))))
    return m

def run(seeds):
    subprocess.check_call(['bash', 'scripts/run-fw-sim.sh', '--list'], cwd=ROOT, stdout=subprocess.DEVNULL)
    exe = os.path.join(ROOT, 'build', 'fwsim-build', 'fwsim')
    for scen, _ in SCEN.values():
        for s in range(1, seeds + 1):
            subprocess.run([exe, '--quiet', '--seed', str(s), '--out', 'build/fwsim-seeds', scen], cwd=ROOT, stdout=subprocess.DEVNULL)

def summarise(seeds):
    out = {}
    for key, (scen, reals) in SCEN.items():
        sims = [sim_log(os.path.join(ROOT, 'build', 'fwsim-seeds', f'{scen}-seed{s}.log')) for s in range(1, seeds + 1)]
        out[key] = dict(scenario=scen, real={n: metrics(real_log(n)) for n in reals},
                        sim=[metrics(d) for d in sims])
    return out

def fmt(vals, unit=''):
    a = np.array([v for v in vals if np.isfinite(v)])
    if not len(a): return 'n/a'
    return f"{np.median(a):+.2f}{unit} [{a.min():+.2f}, {a.max():+.2f}]"

def report(S):
    print('Simulation: median [min, max] over seeds. Real: each run.\n')
    for key in ('baseline', 'heading'):
        r = S[key]; print(f"== {key} ({r['scenario']})")
        for k in ('yaw_0p5', 'yaw_max_abs', 'yaw_drive_end', 'yaw_final', 'launch_L', 'launch_R', 'x_final', 'y_final', 'y_max_abs'):
            sc = 100 if k.startswith('y_') else 1  # lateral in cm
            print(f"  {k:14s} real " + ', '.join(f"{m[k]*sc:+.2f}" for m in r['real'].values()) + f"   sim {fmt([m[k]*sc for m in r['sim']])}")
    for key, cmd in (('left', 90), ('right', -90)):
        r = S[key]; print(f"== {key} turn ({r['scenario']}): error = final - command")
        print('  real ' + ', '.join(f"{n}: {m['yaw_final']-cmd:+.2f}" for n, m in r['real'].items()))
        print(f"  sim  {fmt([m['yaw_final']-cmd for m in r['sim']])}  ends: {set(m['end'] for m in r['sim'])}")
    for key in ('dropout', 'dropout_motor', 'dropout_mid'):
        r = S[key]; print(f"== {key} ({r['scenario']})")
        for n, m in r['real'].items(): print(f"  real {n}: end {m['end']}, stopped {m['stop_s']:.2f} s after drive start, yaw at stop {m['yaw_final']:+.2f}")
        print(f"  sim ends {set(m['end'] for m in r['sim'])}, stop {fmt([m['stop_s'] for m in r['sim']],' s')}, yaw {fmt([m['yaw_final'] for m in r['sim']])}, max|yaw| {fmt([m['yaw_max_abs'] for m in r['sim']])}")

def plots(S, seeds, outdir):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3})
    os.makedirs(outdir, exist_ok=True)
    simc, realc = '#d1495b', '#222222'
    def sims(scen): return [sim_log(os.path.join(ROOT, 'build', 'fwsim-seeds', f'{scen}-seed{s}.log')) for s in range(1, seeds + 1)]
    def rel(d): return d['t'] - d['t'][d['i0']]
    # 1. straight runs: yaw + wheel speeds
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.4), sharex=True)
    for j, key in enumerate(('baseline', 'heading')):
        scen, reals = SCEN[key]
        title = {'baseline': 'ramp 3 3 4000 (no heading hold)', 'heading': 'straight 3 3 4000 (launch trim + gyro hold)'}[key]
        for i, d in enumerate(sims(scen)):
            ax[0][j].plot(rel(d), d['yaw_deg'], color=simc, alpha=0.35, lw=1, label='sim (10 seeds)' if i == 0 else None)
            if i == 0:
                ax[1][j].plot(rel(d), d['omegaL'], color=simc, lw=1, label='sim left'); ax[1][j].plot(rel(d), d['omegaR'], color=simc, lw=1, ls='--', label='sim right')
        r = real_log(reals[0])
        ax[0][j].plot(rel(r), r['yaw_deg'], color=realc, lw=1.6, label=f'car: {reals[0]}')
        ax[1][j].plot(rel(r), r['omegaL'], color=realc, lw=1.2, label='car left'); ax[1][j].plot(rel(r), r['omegaR'], color=realc, lw=1.2, ls='--', label='car right')
        ax[0][j].axvline(0.5, color='#888', lw=0.8, ls=':'); ax[0][j].set_title(title); ax[0][j].set_ylabel('yaw (deg, + = left)')
        ax[1][j].set_ylabel('wheel speed (rad/s)'); ax[1][j].set_xlabel('time from drive start (s)')
        ax[0][j].legend(loc='lower right' if key == 'heading' else 'upper left', fontsize=8); ax[1][j].legend(loc='lower center', fontsize=7, ncol=2)
    for a in ax.flat: a.set_xlim(-0.2, 4.7)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'straight.png'), dpi=110); plt.close(fig)
    # 2. turns
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
    for j, key in enumerate(('left', 'right')):
        scen, reals = SCEN[key]
        for i, d in enumerate(sims(scen)): ax[j].plot(rel(d), d['yaw_deg'], color=simc, alpha=0.35, lw=1, label='sim (10 seeds)' if i == 0 else None)
        for k, n in enumerate(reals):
            r = real_log(n); ax[j].plot(rel(r), r['yaw_deg'], color=realc, lw=1.2, alpha=[1, .7, .45][k], label=f'car: {n}')
        ax[j].set_title(f"turn {90 if key == 'left' else -90} 3 2"); ax[j].set_xlabel('time from drive start (s)'); ax[j].set_ylabel('yaw (deg)')
        ax[j].legend(fontsize=7, loc='upper left' if key == 'left' else 'lower left')
        inset = ax[j].inset_axes([0.55, 0.12 if key == 'left' else 0.5, 0.4, 0.35])
        for d in sims(scen): inset.plot(rel(d), d['yaw_deg'], color=simc, alpha=0.35, lw=1)
        for k, n in enumerate(reals): r = real_log(n); inset.plot(rel(r), r['yaw_deg'], color=realc, lw=1, alpha=[1, .7, .45][k])
        c = 90 if key == 'left' else -90
        inset.set_ylim(c - 3, c + 3); inset.set_xlim(1.2, 2.6); inset.axhline(c, color='#888', lw=0.6); inset.tick_params(labelsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'turns.png'), dpi=110); plt.close(fig)
    # 3. encoder loss
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    r = real_log('straight-heading-4s')
    for key, col, lab in (('dropout', simc, 'sim: left encoder lost'), ('dropout_motor', '#2e86ab', 'sim: left encoder + left motor lost')):
        for i, d in enumerate(sims(SCEN[key][0])):
            ax[0].plot(rel(d), d['yaw_deg'], color=col, alpha=0.4, lw=1, label=lab if i == 0 else None)
            if i == 0:
                ax[1].plot(rel(d), d['dutyL'], color=col, lw=1, label=lab + ' (left duty)')
    ax[0].plot(rel(r), r['yaw_deg'], color=realc, lw=1.6, label='car: straight-heading-4s')
    ax[1].plot(rel(r), r['dutyL'], color=realc, lw=1.6, label='car (left duty)')
    ax[1].plot(rel(r), r['omegaR'] / 10, color=realc, lw=1, ls='--', label='car right speed / 10')
    for a in ax: a.set_xlabel('time from drive start (s)'); a.legend(fontsize=7)
    ax[0].set_ylabel('yaw (deg)'); ax[1].set_ylabel('logical duty'); ax[0].set_title('straight 3 3 4000, left A/B edges = 0')
    ax[1].axhline(0.15, color='#888', lw=0.6, ls=':'); ax[1].set_title('stall check: |duty| >= 0.15 for 600 ms -> stop')
    fig.tight_layout(); fig.savefig(os.path.join(outdir, 'encoder-loss.png'), dpi=110); plt.close(fig)
    # 4. dead-reckoned lateral offset
    fig, ax = plt.subplots(1, 1, figsize=(8, 3.6))
    for key, col in (('baseline', '#e07a1f'), ('heading', '#2e86ab')):
        scen, reals = SCEN[key]
        for i, d in enumerate(sims(scen)):
            x, y = track(d); ax.plot(x, y * 100, color=col, alpha=0.3, lw=1, label=f'sim {key}' if i == 0 else None)
        x, y = track(real_log(reals[0])); ax.plot(x, y * 100, color=col, lw=2.2, label=f'car {reals[0]}')
    ax.set_xlabel('forward (m)'); ax.set_ylabel('left (cm)')
    ax.set_title('dead-reckoned path: r = 32.5 mm (CAD), encoder mean speed, gyro heading, no wheel slip')
    ax.legend(fontsize=7); fig.tight_layout(); fig.savefig(os.path.join(outdir, 'path.png'), dpi=110); plt.close(fig)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', action='store_true', help='build fwsim and run every scenario for each seed first')
    ap.add_argument('--seeds', type=int, default=10)
    ap.add_argument('--plots', help='write PNG plots to this directory')
    ap.add_argument('--json', help='write the metrics to this file')
    a = ap.parse_args()
    if a.run: run(a.seeds)
    S = summarise(a.seeds)
    report(S)
    if a.json:
        with open(a.json, 'w') as f: json.dump(S, f, indent=1)
    if a.plots: plots(S, a.seeds, a.plots)

if __name__ == '__main__':
    main()
