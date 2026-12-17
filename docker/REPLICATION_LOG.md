---
venue: IROS
year: 2024
repo: horychen__CuryLegWebotSimulation
url: https://github.com/horychen/CuryLegWebotSimulation
commit: 711f35c
paper: "Preliminary Result of Cury: A Backdrivable Leg Design Using Linear Actuators"
languages: Python, Webots world/PROTO
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.py, docker/jump_monitor/jump_monitor.py
base_image: cyberbotics/webots:R2025a-ubuntu22.04
gpu_required: "no"
data: bundled (world, meshes, reference record.npy)
demo: Headless Webots run of worlds/Cury.wbt with the upstream jumping controller (10 s), analysis with upstream plot.py helpers, comparison with the bundled record.npy, jump count from base height
run_command: docker build -t osrr/horychen__curylegwebotsimulation:demo . && docker run --rm --name osrr_cury -e NVIDIA_VISIBLE_DEVICES=void osrr/horychen__curylegwebotsimulation:demo
result: partial
result_detail: "10 s jumping sim (Webots R2025a, CPU): 1999-sample record.npy, joint angles match the bundled record (r = 1.000, RMS 1.3/2.1 mrad), screw positions identical, motor forces r = 0.94/0.91; 14 vertical jumps (0.52 s period), apex lift 83-112 mm (mean 87 mm); [demo] RESULT: PASS"
fixes: Webots R2024a (world version) has no Docker image or release .deb any more, used R2025a; numpy/matplotlib not in the Webots image; EXTERNPROTOs are URLs, cached at build time by running the demo so it works offline; controller writes record.npy over the tracked file and loops forever, so the demo runs on a temp copy with an added supervisor that logs base height and quits Webots; plot.py calls plt.show(), figures saved with Agg instead
image_size: 2.07 GB
build_minutes: 2
work_minutes: 30
date: "2026-12-17"
---

## Summary

The repository is the Webots simulation companion of the Cury leg paper (IROS 2024): a world
with the leg on a vertical test bench, the robot PROTO/URDF, and a Python controller that makes
the leg jump with a fixed screw-position trace and records joint angles, screw positions and
screw forces to `record.npy`, plus `plot.py` to post-process it. Packaged in a Docker image
based on the official Webots R2025a image; the default `docker run` runs the world headless
(batch, fast mode, Xvfb, software OpenGL, CPU only, ~12 s), analyses the new record with the
upstream `plot.py` functions, compares it with the record bundled by the authors, counts jumps
and prints `[demo] RESULT: PASS`. Result: **partial** (see the reviewer note).

## Repository

- `worlds/Cury.wbt` (Webots R2024a, 5 ms step, robot inlined, closed chains with
  `SolidReference`; EXTERNPROTOs Floor/TexturedBackground/TexturedBackgroundLight pinned to a
  Webots commit on raw.githubusercontent.com), `worlds/meshes/*.STL`.
- `protos/Cury.proto`, `URDF/Cury.urdf` (not used by the world).
- `controllers/my_controller/my_controller.py`: 2 s settling, then a periodic trace of 104 steps
  (100-step sine crouch, 4-step = 20 ms extension of both ball screws), records 0-10 s and saves
  `record.npy` next to itself; the loop never ends (Webots keeps running).
- `controllers/my_controller/plot.py`: window `[603:1019]`, torque = F*pitch/(2*pi*eta)
  (pitch 16 mm, eta 0.9), screw velocity, four figures shown with `plt.show()`.
- `record.npy` == `record-back.npy`: the authors' 1999-sample recording (6 channels).
- No Dockerfile, no tests, no build system. No neural networks.

## Steps

1. Read README, controller, plot script and world header (`#VRML_SIM R2024a`).
2. Base image: Docker Hub has `cyberbotics/webots` tags R2023b and R2025a but **no R2024a**,
   and the GitHub R2024a release has no assets any more (`webots_2024a_amd64.deb` -> 404). Used
   `cyberbotics/webots:R2025a-ubuntu22.04` (1.48 GB).
3. First test with the stock image: world opens, but `ModuleNotFoundError: No module named
   'numpy'` in the controller -> install `python3-numpy`, `python3-matplotlib` from apt.
4. Wrote `docker/run_demo.py` and the supervisor `docker/jump_monitor/jump_monitor.py`. The
   demo copies worlds/protos/controllers into a temp/work dir (the controller would otherwise
   overwrite the tracked `record.npy`; the bundled one is removed from the copy so it cannot
   be mistaken for the new output), appends a supervisor Robot node to the world copy which
   logs the Cury base height every step and calls `simulationQuit` at t = 10.5 s (the upstream
   controller never exits by itself).
5. Tried rewriting the EXTERNPROTO URLs to `webots://` for offline use: the R2025a image does
   not ship local proto files (`Skipped PROTO 'Floor' as it is not available at:
   /usr/local/webots/projects/objects/floors/protos/Floor.proto`), so the floor was missing, the
   leg fell (base z = -8.59 m) and the jump check failed. Reverted: the upstream URLs are kept
   and the Dockerfile runs the demo once at build time (as user `cury`) so Webots caches the
   protos, textures and sounds in `~/.cache`; the final demo run with `--network none` loads
   with no download errors.
6. `plot.py` calls `plt.show()` and uses Times New Roman: imported its functions with
   `importlib` (unmodified), MPLBACKEND=Agg, the four figures saved as PNG, font-manager
   warnings silenced.
7. Output volume: `--user $(id -u)` breaks Webots (HOME=/ not writable, no asset cache);
   documented `chmod 777 out` with the default `cury` user instead (tested: PASS, files written).
8. Lint: flake8/pyflakes clean on `docker/`. Final `USER cury` before `CMD`.

All containers ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only, no GPU used);
the build has no compile step (only apt), so no parallel-jobs setting was needed.

## Result

Final run (`--cpus=3 --network none`, ~12 s wall time):

```
[demo] webots exit status: 0; ODE 'LCP internal error' messages: 36
[demo] record.npy: 1999 samples x 6 channels (bundled reference: 1999)
  channel                       new min    new max    ref min    ref max   RMS diff   corr
  hip_joint_angle               -0.5644     0.0653    -0.5640     0.0652     0.0013  1.000
  shank_joint_angle             -0.9659     0.2161    -0.9610     0.2161     0.0021  1.000
  hip_motor_force            -1530.7973  3046.2843 -1449.0471  3041.2397   157.2949  0.935
  shank_motor_force          -4308.5897    81.1007 -4175.9100    81.2853   206.4841  0.907
  screw_hip_joint_sensor        -0.0006     0.0599    -0.0006     0.0599     0.0000  1.000
  screw_shank_joint_sensor      -0.0200     0.0682    -0.0200     0.0682     0.0000  1.000
[demo] plot.py window [603:1019] (t = 3.0-5.1 s):
  hip_torque             min    -0.568  max     8.581
  shank_torque           min   -10.946  max     0.229
  hip_screw_velocity     min    -0.180  max     0.563
  shank_screw_velocity   min    -0.814  max     0.260
[demo] saved 4 upstream figures to /tmp/cury_demo_h7nla3_n/cury_fig*.png
[demo] base height at rest: 0.8912 m; jumps detected (t = 2-10 s, lift > 5 mm): 14
[demo] jump apex lift: mean 87.1 mm, max 112.1 mm, min 82.7 mm
[demo] apex times [s]: 2.73, 3.23, 3.76, 4.28, 4.79, 5.32, 5.83, 6.36, 6.88, 7.39, 7.92, 8.44, 8.96, 9.47
[demo] check OK   controller saved data
[demo] check OK   record.npy written
[demo] check OK   1999 samples (0-10 s at 5 ms)
[demo] check OK   all channels finite
[demo] check OK   joint angles correlate with bundled record (r > 0.9)
[demo] check OK   robot jumps repeatedly (>= 10 jumps)
[demo] RESULT: PASS
```

The torque figure (upstream `plot.py`, window 3.0-5.1 s) shows four jump cycles with hip torque
peaks of 5.5-8.6 Nm and shank peaks of -7.5 to -11 Nm at each 20 ms extension.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/horychen__CuryLegWebotSimulation.git
cd horychen__CuryLegWebotSimulation
docker build -t osrr/horychen__curylegwebotsimulation:demo .      # needs network (caches EXTERNPROTOs)
docker run --rm --name osrr_cury -e NVIDIA_VISIBLE_DEVICES=void osrr/horychen__curylegwebotsimulation:demo
# keep outputs (record.npy, base_height.csv, webots.log, cury_fig*.png):
mkdir -p out && chmod 777 out
docker run --rm --name osrr_cury -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUTPUT_DIR=/out \
    -v "$PWD/out:/out" osrr/horychen__curylegwebotsimulation:demo
```

## Limitations / notes

- Webots R2025a instead of the R2024a used by the authors (no R2024a image/.deb available).
  Kinematics reproduce the bundled record almost exactly; contact/impact force peaks differ a
  little (hip force max 3046 vs 3041 N, shank min -4309 vs -4176 N; r = 0.94/0.91), as expected
  from a different ODE/Webots version.
- The paper's hardware experiments (real Cury prototype) cannot be replicated; the paper text is
  not openly available (not on arXiv), so the comparison is against the authors' own bundled
  simulation record rather than numbers from the paper. Jump height is measured by the added
  supervisor (the upstream controller only reads the GPS without recording it).
- 36 `ODE Message 3: LCP internal error` messages per run (they also appear with the stock image before the controller is fixed);
  they are counted and filtered from the output, the simulation is unaffected.
- CPU only (Mesa llvmpipe under Xvfb); no GPU needed. Build needs network once for the
  EXTERNPROTO cache; runtime works offline.

## Reviewer note (2026-12-17)

Downgraded from success to partial, because no number from the paper was compared. The paper is not available online here, so the reference is the authors' own bundled `controllers/my_controller/record.npy`, a simulation output and not a published result. The real-hardware experiments cannot be run.

Checked in the source and logs:
- worlds/Cury.wbt starts `#VRML_SIM R2024a` and loads Floor, TexturedBackground and TexturedBackgroundLight as EXTERNPROTOs from raw.githubusercontent.com, at cyberbotics/webots commit db8dbbd, as the agent described.
- my_controller.py:101 saves record.npy with `np.save` (over the tracked file), and plot.py:75 calls `plt.show()`.
- run_final.log shows 1999 samples, 14 jumps with a mean apex lift of 87.1 mm (82.7 to 112.1 mm), joint angles correlated with the bundled record, and `[demo] RESULT: PASS`.

Running under Webots R2025a instead of the R2024a the world declares is a deviation, but the motion matches the bundled record closely.
