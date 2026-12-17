#!/usr/bin/env python3
"""Headless demo of the Cury leg Webots simulation (replication helper).

1. Copies worlds/, protos/ and controllers/ of the repository into a work directory
   (DEMO_OUTPUT_DIR, or a fresh tempfile directory) so that the tracked files are never
   overwritten (my_controller.py writes record.npy next to itself).
2. Appends a small supervisor (docker/jump_monitor) to the copied world; it logs the
   robot base height and quits Webots after JUMP_MONITOR_STOP simulated seconds.
3. Runs Webots in batch/fast mode under a virtual X server, with the unmodified upstream
   controller my_controller.py (2 s settling, then the vertical jumping trace until
   t = 10 s, data saved to record.npy).
4. Analyses the new record.npy with the upstream plot.py helpers (torque from screw force,
   screw velocity), saves the four upstream figures as PNG, compares the run with the
   record.npy bundled in the repository and counts jumps from the base height.
Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL" (exit code 0 or 1).

Environment: REPO_DIR [/opt/cury]  DEMO_OUTPUT_DIR [tempfile]  DEMO_TIMEOUT [600]
             JUMP_MONITOR_STOP [10.5]  WEBOTS [webots]
"""
import csv
import importlib.util
import logging
import os
import shutil
import subprocess
import sys
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
REPO = os.environ.get("REPO_DIR", "/opt/cury")
HERE = os.path.dirname(os.path.abspath(__file__))
MONITOR_NODE = '\nRobot {\n  name "jump_monitor"\n  controller "jump_monitor"\n  supervisor TRUE\n}\n'


def log(msg):
    print(f"[demo] {msg}", flush=True)


def prepare(work):
    proj = os.path.join(work, "project")
    for sub in ("worlds", "protos", "controllers"):
        shutil.copytree(os.path.join(REPO, sub), os.path.join(proj, sub))
    shutil.copytree(os.path.join(HERE, "jump_monitor"), os.path.join(proj, "controllers", "jump_monitor"))
    # the bundled record.npy must not be mistaken for the new one
    os.remove(os.path.join(proj, "controllers", "my_controller", "record.npy"))
    world = os.path.join(proj, "worlds", "Cury.wbt")
    with open(world, "a", encoding="utf-8") as handle:
        handle.write(MONITOR_NODE)
    return proj, world


def run_webots(world, work):
    env = dict(os.environ)
    env["JUMP_MONITOR_CSV"] = os.path.join(work, "base_height.csv")
    cmd = ["xvfb-run", "-a", "-s", "-screen 0 1024x768x24",
           os.environ.get("WEBOTS", "webots"), "--batch", "--mode=fast", "--no-rendering",
           "--minimize", "--stdout", "--stderr", world]
    log("running: " + " ".join(cmd))
    out_path = os.path.join(work, "webots.log")
    with open(out_path, "w", encoding="utf-8") as out:
        try:
            proc = subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT, env=env,
                                  timeout=float(os.environ.get("DEMO_TIMEOUT", "600")), check=False)
            code = proc.returncode
        except subprocess.TimeoutExpired:
            code = "timeout"
    with open(out_path, encoding="utf-8", errors="replace") as handle:
        text = handle.read()
    lcp = text.count("LCP internal error")
    for line in text.splitlines():
        if line.strip() and "LCP internal error" not in line and not line.startswith("ODE Message"):
            print("  webots| " + line)
    log(f"webots exit status: {code}; ODE 'LCP internal error' messages: {lcp}")
    return code, text, env["JUMP_MONITOR_CSV"]


def load_plot_module():
    spec = importlib.util.spec_from_file_location(
        "cury_plot", os.path.join(REPO, "controllers", "my_controller", "plot.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_record(path):
    with open(path, "rb") as handle:
        return np.load(handle, allow_pickle=True).item()


def count_jumps(csv_path):
    t, z = [], []
    with open(csv_path, encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            t.append(float(row["time"]))
            z.append(float(row["base_z"]))
    t, z = np.array(t), np.array(z)
    rest = np.median(z[(t > 1.0) & (t < 2.0)])
    active = (t >= 2.0) & (t <= 10.0)
    za, ta = z[active], t[active]
    lift = za - rest
    # a jump = a contiguous excursion more than 5 mm above the standing height
    above = lift > 0.005
    apexes, start = [], None
    for i, flag in enumerate(above):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            seg = slice(start, i)
            apexes.append((ta[seg][np.argmax(lift[seg])], lift[seg].max()))
            start = None
    return rest, z, t, apexes


def main():
    work = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="cury_demo_")
    os.makedirs(work, exist_ok=True)
    log(f"work directory: {work}")
    proj, world = prepare(work)
    code, text, csv_path = run_webots(world, work)
    checks = {}
    checks["controller saved data"] = "Data saved" in text
    rec_path = os.path.join(proj, "controllers", "my_controller", "record.npy")
    checks["record.npy written"] = os.path.exists(rec_path)
    if not all(checks.values()):
        log(f"checks: {checks}")
        log("RESULT: FAIL")
        return 1

    plot = load_plot_module()
    new = load_record(rec_path)
    ref = load_record(os.path.join(REPO, "controllers", "my_controller", "record.npy"))
    n = len(new["hip_joint_angle"])
    log(f"record.npy: {n} samples x {len(new)} channels (bundled reference: {len(ref['hip_joint_angle'])})")
    checks["1999 samples (0-10 s at 5 ms)"] = n == 1999
    finite = all(np.all(np.isfinite(np.asarray(v, dtype=float))) for v in new.values())
    checks["all channels finite"] = finite
    header = ["new min", "new max", "ref min", "ref max", "RMS diff"]
    print(f"  {'channel':26s} " + " ".join(f"{h:>10s}" for h in header) + f" {'corr':>6s}")
    corr_angles = []
    for key in new:
        a = np.asarray(new[key], dtype=float)
        b = np.asarray(ref[key], dtype=float)
        m = min(len(a), len(b))
        rms = float(np.sqrt(np.mean((a[:m] - b[:m]) ** 2)))
        corr = float(np.corrcoef(a[:m], b[:m])[0, 1]) if np.std(a[:m]) > 0 and np.std(b[:m]) > 0 else float("nan")
        if key.endswith("joint_angle"):
            corr_angles.append(corr)
        print(f"  {key:26s} {a.min():10.4f} {a.max():10.4f} {b.min():10.4f} {b.max():10.4f} {rms:10.4f} {corr:6.3f}")
    checks["joint angles correlate with bundled record (r > 0.9)"] = all(c > 0.9 for c in corr_angles)

    # upstream analysis (plot.py): window [603:1019], torque = F*pitch/(2*pi*eta), screw velocity
    sliced = {k: v[603:1019] for k, v in new.items()}
    plot.calc_torque(sliced)
    plot.calc_velocity(sliced)
    log("plot.py window [603:1019] (t = 3.0-5.1 s):")
    for key in ("hip_torque", "shank_torque", "hip_screw_velocity", "shank_screw_velocity"):
        arr = np.asarray(sliced[key])
        print(f"  {key:22s} min {arr.min():9.3f}  max {arr.max():9.3f}")
    plot.plot_data(sliced)
    for i, num in enumerate(plt.get_fignums(), 1):
        fig = plt.figure(num)
        out = os.path.join(work, f"cury_fig{i}.png")
        fig.savefig(out, dpi=120)
    log(f"saved {len(plt.get_fignums())} upstream figures to {work}/cury_fig*.png")
    plt.close("all")

    if os.path.exists(csv_path):
        rest, _, _, apexes = count_jumps(csv_path)
        heights = [h for _, h in apexes]
        log(f"base height at rest: {rest:.4f} m; jumps detected (t = 2-10 s, lift > 5 mm): {len(apexes)}")
        if heights:
            log(f"jump apex lift: mean {1000 * np.mean(heights):.1f} mm, max {1000 * np.max(heights):.1f} mm, "
                f"min {1000 * np.min(heights):.1f} mm")
            log("apex times [s]: " + ", ".join(f"{tt:.2f}" for tt, _ in apexes))
        checks["robot jumps repeatedly (>= 10 jumps)"] = len(apexes) >= 10
    else:
        checks["base height log written"] = False

    for name, ok in checks.items():
        log(f"check {'OK  ' if ok else 'FAIL'} {name}")
    ok = all(checks.values())
    log(f"RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
