# TeleDex (IROS 2026): phone-based dexterous teleoperation, headless replication demo.
#
# The real system needs the TeleDex iOS app (or an ARCore Android phone) streaming its pose.
# The demo replaces the phone by a scripted WebSocket client that sends JSON messages in the
# format teledex.Session parses (our reading of teledex/main.py, not an official spec),
# and runs the TeleDex MuJoCo Studio plugin (teledex.studio.TeleDexSim) on demos/scene0.xml
# without a viewer: the gripper picks up the marker, turns it upright and drops it in the mug.
#
#   docker build -t osrr/omarrayyann__teledex:demo .
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_teledex \
#       osrr/omarrayyann__teledex:demo                       # absolute mode (default)
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e TELEDEX_MODE=delta \
#       --name osrr_teledex osrr/omarrayyann__teledex:demo   # delta (relative) mode
#
# Ends with "[demo] RESULT: PASS" (exit code 0) or "[demo] RESULT: FAIL".
# CPU only. Set TELEDEX_DEMO_OUT to keep the trajectory CSV (default: a temporary folder).
FROM python:3.11-slim

ENV PIP_NO_CACHE_DIR=1 PYTHONUNBUFFERED=1 MAKEFLAGS=-j3

# lsof: teledex.Session frees its port with "lsof -t -i:<port>" before listening
RUN apt-get update \
    && apt-get install -y --no-install-recommends lsof \
    && rm -rf /var/lib/apt/lists/*

# mujoco 4.2.0 ships mujoco.studio, needed by teledex.studio (README asks for the nightly)
RUN pip install mujoco==4.2.0 numpy scipy websockets qrcode

COPY . /opt/teledex
WORKDIR /opt/teledex
RUN pip install --no-deps . \
    && useradd --create-home teledex

USER teledex
CMD ["python", "docker/demo/run_demo.py"]
