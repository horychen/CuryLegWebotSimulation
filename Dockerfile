# Cury leg Webots simulation (IROS 2024, "Preliminary Result of Cury: A Backdrivable Leg
# Design Using Linear Actuators") -- headless, CPU-only replication image.
#
# The world was saved with Webots R2024a, which has no official Docker image nor a release
# .deb any more; the closest official image, Webots R2025a (Ubuntu 22.04), opens it as is.
#
# Build:
#   docker build -t osrr/horychen__curylegwebotsimulation:demo .
# Run the demo (headless; Webots in batch/fast mode under Xvfb, software OpenGL; ~15 s):
#   docker run --rm --name osrr_cury -e NVIDIA_VISIBLE_DEVICES=void \
#       osrr/horychen__curylegwebotsimulation:demo
#   -> runs worlds/Cury.wbt with the upstream controller (2 s settling, vertical jumping
#      until t = 10 s, record.npy saved), analyses the record with the upstream plot.py
#      helpers, compares it with the bundled record.npy, counts the jumps and prints
#      "[demo] RESULT: PASS|FAIL".
# Keep the outputs (project/controllers/my_controller/record.npy, base_height.csv,
# webots.log, cury_fig*.png); the container runs as the image user "cury", whose home holds
# the Webots asset cache, so do not override --user, make the host folder writable instead:
#   mkdir -p out && chmod 777 out
#   docker run --rm --name osrr_cury -e NVIDIA_VISIBLE_DEVICES=void \
#       -e DEMO_OUTPUT_DIR=/out -v "$PWD/out:/out" \
#       osrr/horychen__curylegwebotsimulation:demo
# GUI (optional, X11 host):
#   (my_controller.py saves record.npy next to itself, so copy /opt/cury to a writable place first)
#   xhost +local:; docker run --rm -it -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       osrr/horychen__curylegwebotsimulation:demo webots /opt/cury/worlds/Cury.wbt
FROM cyberbotics/webots:R2025a-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive \
    QTWEBENGINE_DISABLE_SANDBOX=1 \
    MPLBACKEND=Agg \
    REPO_DIR=/opt/cury

# numpy is needed by my_controller.py, matplotlib by plot.py
RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-numpy python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

COPY worlds /opt/cury/worlds
COPY protos /opt/cury/protos
COPY controllers /opt/cury/controllers
COPY URDF /opt/cury/URDF
COPY docker /opt/cury/docker

RUN useradd --create-home --shell /bin/bash cury
USER cury
WORKDIR /home/cury

# The world's EXTERNPROTOs (Floor, TexturedBackground, TexturedBackgroundLight) are URLs on
# raw.githubusercontent.com and this image does not ship local copies: run the demo once at
# build time so that Webots caches them (~/.cache/Cyberbotics) and the demo works offline.
RUN python3 /opt/cury/docker/run_demo.py

CMD ["python3", "/opt/cury/docker/run_demo.py"]
