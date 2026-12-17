---
venue: IROS
year: 2026
repo: omarrayyann__teledex
url: https://github.com/omarrayyann/teledex
commit: a8489b5
paper: "TeleDex: Accessible Dexterous Teleoperation"
languages: Python, JavaScript
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.py
base_image: python:3.11-slim
gpu_required: "no"
data: bundled (demos/scene0.xml with tabletask object meshes)
demo: scripted WebSocket "phone" sends TeleDex app messages; TeleDexSim (MuJoCo Studio plugin) run headless drives the Robotiq gripper in scene0 to put the marker in the mug
run_command: docker build -t osrr/omarrayyann__teledex:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/omarrayyann__teledex:demo
result: partial
result_detail: "scene0 marker-in-mug via the real Session/TeleDexSim code path: 750/750 phone messages received (0.3 ms median), mocap target error 0.000 mm, TCP lag 2.2 mm, vibration reached the client, marker lifted to 0.971 m and dropped upright 8.8 mm from mug centre; PASS in absolute and delta mode. Real phone app/ARKit tracking and robot hardware experiments not reproducible"
fixes: mujoco 4.2.0 stable used instead of README's nightly (it ships mujoco.studio); lsof installed (Session frees its port with lsof); demo calls TeleDexSim handlers with Studio PostModelEvent/PreStepEvent instead of opening the web viewer; scripted WebSocket client replaces the iOS app
image_size: 581 MB
build_minutes: 2
work_minutes: 40
date: "2026-12-16"
---

## Summary

TeleDex is a pip package that receives a phone's AR pose (the iOS app "MuJoCo AR"/TeleDex from the App
Store, which is not part of this repository, or an Android WebXR page) over a WebSocket and maps it onto MuJoCo frames or robot targets. No phone
is available here, so the replication replaces the app by a scripted WebSocket client sending JSON messages
in the format `Session` parses (our reading of `teledex/main.py`, not an official protocol spec), and runs the repo's MuJoCo Studio plugin `teledex.studio.TeleDexSim` headless on the
bundled `demos/scene0.xml` ("put the marker in the mug"). The full software path (Session server,
message parsing, plugin target computation in absolute and delta mode, Toggle → gripper actuator,
vibration back to the phone) works, and the scripted operator completes the task. Result is `partial`
because the paper's actual contribution in use (ARKit phone tracking, 3D-printed finger holder,
real-robot teleoperation studies) needs the iPhone app and hardware.

## Repository

- `teledex/main.py` (`Session`), `teledex/handlers/mujoco.py` (`MujocoHandler`), `teledex/studio.py`
  (`TeleDexSim`, `TeleDexPanel` for MuJoCo Studio), `teledex/remote.py` (UDP hole punching),
  `teledex/web.py` (WebRTC/Android), `signal/` (Cloudflare Worker rendezvous), `printables/` (STL holder),
  `demos/` (viewer demos and scenes 0–2 with assets).
- No tests, no Dockerfile. No neural networks.

## Steps

1. Read README/GUIDE/code. All demos wait for a phone; Studio demos need `mujoco.studio`, which the README
   says comes from the nightly. Checked `pip`: mujoco 4.2.0 (stable) includes `mujoco-studio` and
   `mujoco.studio.app`, so no nightly needed.
2. Studio's `@messages.handler` methods are plain methods taking a typed event; `TeleDexSim` can be driven
   by calling `on_sim_init`, `on_post_model(PostModelEvent(model, data))`, `on_pre_step(PreStepEvent(...))`
   before each `mj_step`, with a stub viewer handle that keeps the last `TeleDexSnapshot`.
3. Wrote `docker/demo/run_demo.py`: WebSocket client (websockets sync API) sends 50 Hz poses (10 physics
   steps each), lock-stepped with the session through `session.on_update`; scale 1.25 as in `studio_demo.py`.
   Trajectory: above marker, descend, Toggle close, lift, pitch the phone -90° (marker upright), over the
   mug, lower, Toggle open, back away.
4. First run: everything ok except marker 47 mm from the mug centre (resting on the rim): the grasped
   marker sits 36 mm from the TCP along the approach axis after the turn. Made the mug waypoints aim the
   marker (offset measured at that time, as an operator would see) → marker in mug, 8.8 mm offset.
5. Target-tracking check showed 0.074 mm: (a) I waited on `messages_received`, which increments before the
   pose is stored (race) → switched to an `on_update` callback; (b) the plugin's reference is the first
   *sent* pose, not waypoint 0 → fixed the reference. Now 0.000 mm.
6. `lsof` installed because `Session._start` runs `lsof -t -i:<port>` (otherwise only a shell error line).
   Non-root `USER teledex`; pyflakes and bandit clean. Containers run with `--cpus=3`
   and `-e NVIDIA_VISIBLE_DEVICES=void`; `MAKEFLAGS=-j3` set (nothing is compiled).

## Result

```
[demo] scene=demos/scene0.xml mode=absolute scale=1.25 out=/tmp/teledex_demo_t7gf0njk
[INFO] Session Started. Connect using: 172.17.0.3:8888
[demo] TeleDexSim drives body 'target', gripper actuators [0]
[INFO] Device connected successfully!
[INFO] Session Stopped
[demo] phone messages sent 750, received by session 750
[demo] message->handler latency ms: median 0.30, p95 0.39
[demo] max |mocap target - commanded| = 0.000 mm
[demo] max |gripper TCP - target| while grasping = 2.2 mm
[demo] marker lifted to z = 0.971 m (table 0.774 m)
[demo] marker centre - TCP just before release: [36.3, 0.5, 1.4] mm
[demo] vibration command received by phone: {'vibrate': True, 'duration': 0.01, 'intensity': 0.4, 'sharpness': 0.8}
[demo] panel snapshot: connected=True body=target mode=absolute toggle=False
[demo] final marker [0.691, -0.316, 0.845], mug [0.699, -0.319, 0.774], horizontal offset 8.8 mm, rim z 0.858, upright |cos| 0.96
[demo] check all messages received: ok
[demo] check target follows phone: ok
[demo] check vibration reached phone: ok
[demo] check marker lifted: ok
[demo] check marker in mug: ok
[demo] RESULT: PASS
```

`TELEDEX_MODE=delta` (get_delta with `max_dpos=0.02`): same final state, `[demo] RESULT: PASS`. Each run takes ~3 s.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/omarrayyann__teledex.git
cd omarrayyann__teledex
docker build -t osrr/omarrayyann__teledex:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/omarrayyann__teledex:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e TELEDEX_MODE=delta osrr/omarrayyann__teledex:demo
```

With a real phone: `pip install . mujoco==4.2.0` on a machine on the phone's Wi-Fi and
`python demos/studio_demo.py` (TeleDex app scans the QR code).

## Limitations / notes

- The phone side (iOS app, ARKit tracking quality, finger tracking with the printed holder, App Clip,
  WebXR Android page) and the paper's real-robot teleoperation tasks/user studies are not reproduced;
  the scripted client only exercises the computer side and its protocol.
- The "operator" uses the simulated marker pose to aim at the mug (what a human sees in the viewer).
- Remote mode (`remote=True`) needs the public rendezvous server and STUN; not exercised.
- `demos/studio_tabletask.py` (needs the `tabletask` package and its task files) was not run.
- The Studio web viewer itself is not launched (headless); the plugin handlers are invoked directly.

## Reviewer note (2026-12-16)

Partial stands. Only the computer side was tested: the WebSocket session, the TeleDexSim MuJoCo plugin and the bundled scene0 task. A scripted client stood in for the iPhone app (which is not part of this repository), and all success criteria are our own. The scripted operator also uses the simulated marker position to aim at the mug. The paper's user studies, ARKit tracking and real-robot experiments were not reproduced.
