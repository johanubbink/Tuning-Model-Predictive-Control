"""Run the authors' paper_experiments.py unmodified and check every curve.

Environment:
  OUT_DIR    where to keep curves, figures and report (default: temporary)
  GIFS=1     also write the authors' 20 animations (adds some minutes)
  STATUS=1   build a twin of every controller with error_on_fail=True and count
             the solves in which fatrop reports a failure
  FULL=1     independent check of all runs instead of a subset
"""
import json
import os
import re
import runpy
import shutil
import sys
import tempfile
import time

import matplotlib.animation
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
OUT = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="tuning_mpc_")
WORK = os.path.join(OUT, "work")
T = np.arange(501) * 0.01
MUS, NS = [1e-5, 1e-4, 1e-3, 1e-2], [100, 30, 10, 2]
PLAN = ([("fig2a", mu) for mu in MUS] + [("fig2b", mu) for mu in MUS]
        + [("fig3", n) for n in NS] + [("fig4a", n) for n in NS]
        + [("fig5", n) for n in NS])
SVG = {"fig2a": "objective_a_perfect", "fig2b": "objective_a_with_dynamics",
       "fig3": "objective_b_with_dynamics",
       "fig4a": "objective_c_with_dynamics_no_constraints",
       "fig5": "objective_c_with_dynamics_with_constraints"}
RESULTS = {}
CURVE_DEV = {"README": [], "paper": []}  # largest deviation per curve, in m


def check(name, ok, text):
    RESULTS[name] = bool(ok)
    print(f"[demo] {name} {'PASS' if ok else 'FAIL'}: {text}", flush=True)


def read_svg(path):
    """Curves of an authors' SVG in data units, scaled by its own tick labels."""
    with open(path, encoding="utf-8") as handle:
        text = handle.read()
    groups = re.split(r'<g id="', text)
    lines, ticks_x, ticks_y, last = [], {}, {}, None
    for group in groups:
        name = group.split('"', 1)[0]
        path_match = re.search(r'<path d="([^"]*)" clip-path', group)
        if name.startswith("line2d") and path_match:
            pts = np.array([[float(a), float(b)] for a, b in
                            re.findall(r"[ML] ([-\d.]+) ([-\d.]+)", path_match[1])])
            if len(pts) == 2:
                last = pts
            elif len(pts) > 10:
                lines.append(pts)
        label = re.search(r"<!-- ([\u2212\d.]+) -->", group)
        if name.startswith("text") and label and last is not None:
            value = float(label[1].replace("\u2212", "-"))
            if abs(last[0, 0] - last[1, 0]) < 1e-6:
                ticks_x[value] = last[0, 0]
            else:
                ticks_y[value] = last[0, 1]
            last = None
    fx = np.polyfit(list(ticks_x.values()), list(ticks_x.keys()), 1)
    fy = np.polyfit(list(ticks_y.values()), list(ticks_y.keys()), 1)
    return [np.stack([np.polyval(fx, c[:, 0]), np.polyval(fy, c[:, 1])], 1)
            for c in lines]


def deviation(e, ref):
    ref = np.asarray(ref)
    return np.abs(np.interp(ref[:, 0], T, e) - ref[:, 1]).max()


def t37(e):
    hit = np.nonzero(np.abs(e) <= 0.37 * abs(e[0]))[0]
    return T[hit[0]] if len(hit) else np.inf


def rms(e, lo=0.0, hi=5.0):
    part = e[(T >= lo - 1e-9) & (T <= hi + 1e-9)]
    return float(np.sqrt(np.mean(part**2)))


class Twin:
    """Return the authors' controller output; count failures of a strict twin."""

    def __init__(self, controller, strict):
        self.controller, self.strict = controller, strict
        self.calls, self.failed = 0, []

    def __call__(self, *args):
        try:
            self.strict(*args)
        except RuntimeError:
            self.failed.append(self.calls)
        self.calls += 1
        return self.controller(*args)


def install_status(failures):
    import fatropy.spectool as sp
    from decay_mpc.controllers import decay_based_mpc_2, vanilla_mpc_controller
    original_solver, strict = sp.Ocp.solver, {"on": False}

    def solver(self, name, function_options, solver_options):
        options = {**function_options, "error_on_fail": strict["on"]}
        return original_solver(self, name, options, solver_options)

    sp.Ocp.solver = solver
    for module in (decay_based_mpc_2, vanilla_mpc_controller):
        original = module.generate_controller

        def generate(*args, _original=original, **kwargs):
            strict["on"] = True
            twin = _original(*args, **kwargs)
            strict["on"] = False
            pair = Twin(_original(*args, **kwargs), twin)
            failures.append(pair)
            return pair

        module.generate_controller = generate


def run_authors():
    shutil.copytree(os.path.join(REPO, "decay_mpc"), os.path.join(WORK, "decay_mpc"),
                    dirs_exist_ok=True)
    script = shutil.copy(os.path.join(REPO, "paper_experiments.py"), WORK)
    sys.path.insert(0, WORK)
    from decay_mpc.utils import simulator
    original, logs, twins = simulator.perform_sim, [], []

    def recording(*args, **kwargs):
        data = original(*args, **kwargs)
        logs.append(data)
        return data

    simulator.perform_sim = recording
    if os.environ.get("STATUS") == "1":
        install_status(twins)
    if os.environ.get("GIFS") != "1":
        matplotlib.animation.Animation.save = lambda self, *a, **k: None
    runpy.run_path(script, run_name="__main__")
    simulator.perform_sim = original
    if len(logs) != len(PLAN):
        raise RuntimeError(f"expected {len(PLAN)} simulations, got {len(logs)}")
    curves = {key: np.array(d["e"].to_list()) for key, d in zip(PLAN, logs)}
    inputs = {key: np.array(d["ddq_cmd"].to_list()) for key, d in zip(PLAN, logs)}
    if twins:
        for key, twin in zip(PLAN, twins):
            print(f"[demo] C8 {key}: fatrop failures {len(twin.failed)}/"
                  f"{twin.calls}, at steps {twin.failed[:12]}")
    return original, curves, inputs


def run_fig4b(perform_sim):
    """Not in the authors' scripts: their controller and simulator, N = 40."""
    from decay_mpc.controllers import decay_based_mpc_2
    from decay_mpc.environments.environment_3dof import environment_3dof
    env, out = environment_3dof(), {}
    for mu in (1e-5, 1e-4, 1e-2, 1e-1):
        ctrl = decay_based_mpc_2.generate_controller(
            0.01, 40, env, K=2, mu=mu, with_constraints=False)
        out["fig4b", mu] = np.array(perform_sim(ctrl, env, 100, 5, True)["e"].to_list())
    return out


def check_curves(curves):
    e = {key: val[:, 0] for key, val in curves.items()}
    with open(os.path.join(HERE, "paper_curves.json"), encoding="utf-8") as handle:
        paper = json.load(handle)
    good, worst = True, {}
    for fig, svg in SVG.items():
        refs = read_svg(os.path.join(REPO, "readme_figures", svg + ".svg"))
        for (_, par), ref in zip([k for k in PLAN if k[0] == fig], refs):
            dev = deviation(e[fig, par], ref)
            dev_pdf = deviation(e[fig, par], paper[fig][str(par)])
            CURVE_DEV["README"].append(dev)
            CURVE_DEV["paper"].append(dev_pdf)
            print(f"[demo]   {fig} {par}: T37 {t37(e[fig, par]):.2f} s, RMS[3,5] "
                  f"{rms(e[fig, par], 3) * 1e3:.2f} mm, dev README {dev * 1e3:.5f} mm, "
                  f"dev paper PDF {dev_pdf * 1e3:.2f} mm")
            if (fig, par) == ("fig2b", 1e-5):
                own = np.abs(e[fig, par][T >= 1]).max()
                other = np.abs(ref[ref[:, 0] >= 1, 1]).max()
                good &= abs(own / other - 1) <= 0.2
                print(f"[demo]   unstable curve: max|e1| {own:.3f} m, README {other:.3f} m")
            else:
                good &= dev <= 5e-3
                worst[fig] = max(worst.get(fig, 0), dev)
    check("C0", good, "max deviation from README curves [mm] "
          + ", ".join(f"{k} {v * 1e3:.2f}" for k, v in worst.items()))

    a = [e["fig2a", mu] for mu in MUS]
    times, tails = [t37(x) for x in a], [rms(x, 3) for x in a]
    check("C1", np.all(np.diff(times) > 0) and np.all(np.diff(tails) > 0)
          and tails[0] <= 5e-3, f"T37 {np.round(times, 2)} s, RMSss {np.round(tails, 4)} m")

    def ptp(x, lo, hi):
        return np.ptp(x[(T >= lo) & (T <= hi)])

    b = [e["fig2b", mu] for mu in MUS]
    unstable = [ptp(x, 3, 5) > 0.05 and ptp(x, 3, 5) >= 0.8 * ptp(x, 1, 3) for x in b]
    gap = [np.abs(x - y).max() for x, y in zip(a, b)]
    check("C2", unstable == [True, False, False, False] and max(gap[1:]) < gap[0],
          f"unstable {unstable}, ptp[3,5] {np.round([ptp(x, 3, 5) for x in b], 3)} m, "
          f"max change by the lag {np.round(gap, 3)} m")

    f3 = {n: e["fig3", n] for n in NS}
    check("C3", rms(f3[2], 3) > 0.1 and t37(f3[10]) >= 1.5 * t37(f3[30])
          and rms(f3[30], 3) <= 0.05 and rms(f3[100], 3) <= rms(f3[30], 3) + 5e-3,
          "T37 " + str({n: float(t37(x)) for n, x in f3.items()}) + " s, RMSss "
          + str({n: round(rms(x, 3), 4) for n, x in f3.items()}) + " m")

    ideal = a[0][0] * np.exp(-2 * T)
    c = np.array([e["fig4a", n] for n in NS])
    spread, off = np.ptp(c, axis=0).max(), np.abs(c - ideal).max()
    ratio = c[:, 50] / c[:, 0]
    check("C4", spread <= 0.015 and off <= 0.03 and np.abs(ratio - 0.37).max() <= 0.07,
          f"spread over N {spread * 1e3:.2f} mm, from ideal {off * 1e3:.2f} mm, "
          f"e(0.5)/e0 {np.round(ratio, 3)}")

    d = {mu: e["fig4b", mu] for mu in (1e-5, 1e-4, 1e-2, 1e-1)}
    away = {mu: np.abs(x - d[1e-5]).max() for mu, x in d.items()}
    pdf = {mu: deviation(x, paper["fig4b"][str(mu)]) for mu, x in d.items()}
    CURVE_DEV["paper"] += pdf.values()
    check("C5", away[1e-4] <= 0.03 and away[1e-2] <= 0.03 and away[1e-1] > away[1e-2]
          and max(pdf.values()) <= 0.01,
          "from mu=1e-5 [mm] " + str({k: round(v * 1e3, 1) for k, v in away.items()})
          + ", dev paper PDF [mm] " + str({k: round(v * 1e3, 2) for k, v in pdf.items()}))

    r = {n: rms(e["fig5", n]) for n in NS}
    off2 = np.abs(e["fig5", 2] - ideal).max()
    norm = {n: float(np.sqrt(np.mean((curves["fig5", n]**2).sum(1)))) for n in NS}
    late = {n: float(np.abs(e["fig5", n][T >= 1]).max()) for n in NS}
    peak2 = {n: float(np.abs(curves["fig5", n][:, 1]).max()) for n in NS}
    print(f"[demo]   fig5 extra (not criteria): RMS |e| {norm}; max|e1| for t>=1 s "
          f"{late}; max|e2| {peak2}")
    check("C6", r[2] > r[10] > r[30] >= r[100] - 1e-3 and off2 > 0.03,
          f"RMS e1 [m] {({n: round(v, 4) for n, v in r.items()})}, N=2 from ideal {off2:.3f} m")


def check_independent(curves, inputs):
    import independent as own
    runs = [("fig2a", 1e-5), ("fig2b", 1e-4), ("fig3", 2), ("fig3", 30),
            ("fig4a", 2), ("fig4a", 30), ("fig5", 10)]
    if os.environ.get("FULL") == "1":
        runs = PLAN
    good = True
    for fig, par in runs:
        obj = {"fig2a": "A", "fig2b": "A", "fig3": "B"}.get(fig, "C")
        mu = par if obj == "A" else {"B": 1e-4, "C": 1e-5}[obj]
        ctrl = own.Mpc(40 if obj == "A" else par, mu, own.weights(obj),
                       2.0 if fig == "fig5" else None)
        start = time.time()
        err, cmd = own.closed_loop(ctrl, fig != "fig2a")
        dev = np.abs(err - curves[fig, par]).max()
        du = np.abs(cmd - inputs[fig, par]).max()
        stable = (fig, par) != ("fig2b", 1e-5)
        good &= dev <= (5e-3 if fig == "fig5" else 2e-3) or not stable
        print(f"[demo]   own {obj} {fig} {par}: max|de| {dev * 1e3:.6f} mm, max|du| "
              f"{du:.2e}, not converged {ctrl.not_converged}, infeasible "
              f"{ctrl.infeasible} ({time.time() - start:.0f} s)", flush=True)

    import casadi as ca
    from decay_mpc.controllers import decay_based_mpc, decay_based_mpc_2
    from decay_mpc.environments.environment_3dof import environment_3dof
    env, rng, diff = environment_3dof(), np.random.default_rng(0), 0.0
    pair = [m.generate_controller(0.01, 30, env, K=2.7, mu=1e-5, with_constraints=False)
            for m in (decay_based_mpc, decay_based_mpc_2)]
    for _ in range(20):
        q = own.Q0 + rng.normal(0, 0.1, 3)
        dq = rng.normal(0, 0.1, 3)
        uc, ub = (np.array(ca.DM(f(q, dq, 0.0, 0)[0])).ravel() for f in pair)
        good &= bool(np.isfinite(uc).all() and np.isfinite(ub).all())
        diff = max(diff, np.abs(uc - ub).max() / np.abs(uc).max())
    check("C7", good and diff <= 1e-6, "independent loop agrees; authors' controllers "
          f"C and B-with-structured-Q differ by {diff:.1e} relative")


def main():
    os.makedirs(WORK, exist_ok=True)
    sys.path.insert(0, HERE)
    start = time.time()
    perform_sim, curves, inputs = run_authors()
    curves.update(run_fig4b(perform_sim))
    print(f"[demo] simulations done in {time.time() - start:.0f} s; output in {OUT}")
    np.savez(os.path.join(OUT, "curves.npz"),
             **{f"{f}_{p}": v for (f, p), v in curves.items()})
    check_curves(curves)
    check_independent(curves, inputs)
    ok = all(RESULTS.values())
    print(f"[demo] authors' curves reproduced (C0): {RESULTS['C0']}; "
          f"not met: {[k for k, v in RESULTS.items() if not v]}")
    readme, paper = CURVE_DEV["README"], CURVE_DEV["paper"]
    state = {name: "PASS" if passed else "FAIL" for name, passed in RESULTS.items()}
    print(f"[demo] Reproduction of the published curves (C0 {state['C0']}, independent "
          f"controller C7 {state['C7']}):")
    print(f"[demo]   {len(readme)} curves against readme_figures: largest difference "
          f"{max(readme) * 1e3:.4f} mm")
    print(f"[demo]   {len(paper)} curves against Figs. 2 to 5 of the paper: largest "
          f"difference {max(paper) * 1e3:.2f} mm")
    print("[demo] Our own numeric reading of the text about these curves: "
          + ", ".join(f"{name} {state[name]}" for name in sorted(state)
                      if name not in ("C0", "C7")))
    print("[demo]   The limits of C1 to C6 are ours, the paper does not give them.")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'} "
          f"({sum(RESULTS.values())}/{len(RESULTS)} criteria, {time.time() - start:.0f} s)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
