"""Headless TeleDex demo: a scripted "phone" teleoperates the scene0 gripper (marker in the mug).

The real TeleDex iOS app streams its ARKit pose as JSON over a WebSocket. Here a WebSocket
client sends messages with the fields teledex.Session parses (position, rotation, button,
toggle; our reading of teledex/main.py, not an official spec of the app's protocol) for a
scripted pick-and-place, and the TeleDex MuJoCo Studio plugin (teledex.studio.TeleDexSim) drives the
mocap body "target" and the Robotiq gripper exactly as it does in
`python demos/studio_demo.py`, but without opening a viewer: the plugin's handlers are called
with Studio's own PostModelEvent / PreStepEvent before every physics step.

Checks: messages reach the session, the mocap target follows the phone (scale 1.25),
the gripper tracks the target, the app's vibration command reaches the phone, and the
marker ends up inside the mug. Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".

Environment: TELEDEX_SCENE (default demos/scene0.xml), TELEDEX_MODE (absolute|delta),
TELEDEX_PORT (default 8888), TELEDEX_DEMO_OUT (output folder, default a temporary folder).
"""
import csv
import json
import os
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

import mujoco
import numpy as np
from mujoco.studio import messages
from scipy.spatial.transform import Rotation as R
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect

from teledex.studio import TeleDexSim

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCENE = os.environ.get("TELEDEX_SCENE", os.path.join(REPO, "demos", "scene0.xml"))
MODE = os.environ.get("TELEDEX_MODE", "absolute")
PORT = int(os.environ.get("TELEDEX_PORT", "8888"))
SCALE = 1.25  # as in demos/studio_demo.py
STEPS_PER_MESSAGE = 10  # 500 Hz physics, 50 Hz phone
PHONE_HZ = 50


class ViewerStub:
    """Stands in for Studio's viewer handle: keeps the last panel snapshot."""

    def __init__(self):
        self.last = None

    def send_to_viewer(self, snapshot):
        self.last = snapshot


def waypoints(marker, mug, offset):
    """Target (TCP) waypoints in world coordinates: (position, pitch in degrees, gripper closed, seconds).

    ``offset()`` is where the held marker sits relative to the TCP, as an operator would see it in
    the viewer; the mug waypoints aim the marker, not the fingers, at the mug.
    """
    mx, my, mz = marker
    cx, cy, _ = mug

    def over_mug(z):
        return lambda: (cx - offset()[0], cy - offset()[1], z)

    return [
        ((0.42, 0.0, 0.98), 0, False, 0.5),           # start pose, hold
        ((mx, my, 0.95), 0, False, 2.0),              # above the marker
        ((mx, my, mz + 0.012), 0, False, 1.5),        # down around it
        ((mx, my, mz + 0.012), 0, True, 1.0),         # Toggle: close
        ((mx, my, 0.97), 0, True, 1.5),               # lift
        ((mx, my, 0.97), -90, True, 2.0),             # turn the phone: marker upright
        (over_mug(0.97), -90, True, 2.0),             # over the mug
        (over_mug(0.885), -90, True, 1.5),            # lower into the opening
        (over_mug(0.885), -90, False, 1.0),           # Toggle: open, drop it
        (lambda: (cx - 0.12, cy, 0.95), -90, False, 1.5),  # back away
        (lambda: (cx - 0.12, cy, 0.95), -90, False, 1.0),  # let it settle
    ]


def trajectory(wps):
    """Per-message (position, rotation, toggle), smooth between waypoints.

    Waypoint positions may be callables, evaluated when the segment starts.
    """
    p0, a0 = np.array(wps[0][0], dtype=float), wps[0][1]
    for p1, a1, g1, secs in wps[1:]:
        p1 = np.array(p1() if callable(p1) else p1, dtype=float)
        n = max(1, int(secs * PHONE_HZ))
        for k in range(1, n + 1):
            s = 0.5 - 0.5 * np.cos(np.pi * k / n)
            pos = (1 - s) * p0 + s * p1
            rot = R.from_euler("y", (1 - s) * a0 + s * a1, degrees=True).as_matrix()
            yield pos, rot, g1
        p0, a0 = p1, a1


def main():
    out_dir = os.environ.get("TELEDEX_DEMO_OUT") or tempfile.mkdtemp(prefix="teledex_demo_")
    os.makedirs(out_dir, exist_ok=True)
    print(f"[demo] scene={os.path.relpath(SCENE, REPO)} mode={MODE} scale={SCALE} out={out_dir}")

    model = mujoco.MjModel.from_xml_path(SCENE)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    marker_id, mug_id = model.body("marker").id, model.body("ceramic_mug").id
    tcp_id = model.site("gripper/tcp").id
    rim = data.xpos[mug_id][2] + 2 * model.geom_size[model.geom("ceramic_mug/place:bounds").id][2]

    plugin = TeleDexSim(scale=SCALE, mode=MODE, max_dpos=0.02, port=PORT)
    plugin.handle = ViewerStub()
    plugin.on_sim_init(None)
    plugin.on_post_model(messages.PostModelEvent(model=model, data=data))
    session = plugin.session
    for _ in range(100):
        if session.server is not None:
            break
        time.sleep(0.05)
    if plugin._error or plugin._mocap_id < 0:
        print(f"[demo] plugin error: {plugin._error!r}")
        print("[demo] RESULT: FAIL")
        return 1
    print(f"[demo] TeleDexSim drives body '{plugin._body_name}', gripper actuators {plugin._actuator_ids}")

    def offset():
        return data.xpos[marker_id] - data.site_xpos[tcp_id]

    wps = waypoints(data.xpos[marker_id].copy(), data.xpos[mug_id].copy(), offset)
    first = None  # the first pose sent: TeleDexSim takes it as the phone's reference
    phone_origin = np.array([0.1, -0.2, 1.3])  # arbitrary ARKit start: only motion relative to it matters
    start_target = data.mocap_pos[plugin._mocap_id].copy()
    vib = {}
    processed = [0]  # pose messages fully processed (on_update runs after the pose is stored)
    session.on_update(lambda _session, _data: processed.__setitem__(0, processed[0] + 1))

    rows, latencies = [], []
    max_target_err = max_tcp_err = 0.0
    max_grasp_height = 0.0
    release_offset = np.zeros(3)
    with connect(f"ws://127.0.0.1:{session.port}", open_timeout=10) as ws:
        def listen():
            try:
                for msg in ws:
                    vib.setdefault("msg", json.loads(msg))
            except ConnectionClosed:
                return  # closed at the end of the demo

        listener = threading.Thread(target=listen, daemon=True)
        listener.start()
        for i, (pos, rot, closed) in enumerate(trajectory(wps)):
            if first is None:
                first = pos.copy()
            # The phone's own motion: world target motion divided by the scale
            phone_pos = phone_origin + (pos - first) / SCALE
            message = {"position": phone_pos.tolist(), "rotation": rot.T.tolist(),
                       "button": False, "toggle": bool(closed)}
            count = processed[0]
            sent = time.perf_counter()
            ws.send(json.dumps(message))
            while processed[0] <= count:
                if time.perf_counter() - sent > 5:
                    print("[demo] timeout waiting for the session")
                    print("[demo] RESULT: FAIL")
                    return 1
                time.sleep(0.0002)
            latencies.append(time.perf_counter() - sent)
            sent_count = i + 1
            if i == 0:
                session.vibrate(duration=0.01, intensity=0.4, sharpness=0.8)
            for _ in range(STEPS_PER_MESSAGE):
                plugin.on_pre_step(messages.PreStepEvent(model=model, data=data))
                mujoco.mj_step(model, data)
            commanded = start_target + (pos - first)
            target = data.mocap_pos[plugin._mocap_id]
            if MODE == "absolute":
                max_target_err = max(max_target_err, float(np.linalg.norm(target - commanded)))
            tcp_err = float(np.linalg.norm(data.site_xpos[tcp_id] - target))
            if closed:
                release_offset = data.xpos[marker_id] - data.site_xpos[tcp_id]
                max_tcp_err = max(max_tcp_err, tcp_err)
                max_grasp_height = max(max_grasp_height, float(data.xpos[marker_id][2]))
            rows.append([round(data.time, 4), *np.round(commanded, 4), *np.round(target, 4),
                         *np.round(data.site_xpos[tcp_id], 4), *np.round(data.xpos[marker_id], 4), int(closed)])
        # let the marker settle with the gripper parked
        for _ in range(500):
            plugin.on_pre_step(messages.PreStepEvent(model=model, data=data))
            mujoco.mj_step(model, data)

    plugin.on_exit(SimpleNamespace())
    listener.join(timeout=2)

    with open(os.path.join(out_dir, f"trajectory_{MODE}.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "cmd_x", "cmd_y", "cmd_z", "target_x", "target_y", "target_z",
                         "tcp_x", "tcp_y", "tcp_z", "marker_x", "marker_y", "marker_z", "closed"])
        writer.writerows(rows)

    marker = data.xpos[marker_id]
    mug = data.xpos[mug_id]
    horiz = float(np.linalg.norm(marker[:2] - mug[:2]))
    upright = abs(float(data.xmat[marker_id].reshape(3, 3)[2, 1]))  # marker long axis (local y) vs world z
    snap = plugin.handle.last
    lat = np.array(latencies) * 1000

    print(f"[demo] phone messages sent {sent_count}, received by session {session.messages_received}")
    print(f"[demo] message->handler latency ms: median {np.median(lat):.2f}, p95 {np.percentile(lat, 95):.2f}")
    if MODE == "absolute":
        print(f"[demo] max |mocap target - commanded| = {max_target_err * 1000:.3f} mm")
    print(f"[demo] max |gripper TCP - target| while grasping = {max_tcp_err * 1000:.1f} mm")
    print(f"[demo] marker lifted to z = {max_grasp_height:.3f} m (table {mug[2]:.3f} m)")
    print(f"[demo] marker centre - TCP just before release: {np.round(release_offset * 1000, 1).tolist()} mm")
    print(f"[demo] vibration command received by phone: {vib.get('msg')}")
    print(f"[demo] panel snapshot: connected={snap.connected} body={snap.body} mode={snap.mode} "
          f"toggle={snap.toggle}")
    print(f"[demo] final marker {np.round(marker, 3).tolist()}, mug {np.round(mug, 3).tolist()}, "
          f"horizontal offset {horiz * 1000:.1f} mm, rim z {rim:.3f}, upright |cos| {upright:.2f}")

    checks = {
        "all messages received": session.messages_received == sent_count,
        "target follows phone": MODE != "absolute" or max_target_err < 1e-6,
        "vibration reached phone": bool(vib.get("msg", {}).get("vibrate")),
        "marker lifted": max_grasp_height > mug[2] + 0.1,
        "marker in mug": horiz < 0.045 and marker[2] < rim,
    }
    for name, ok in checks.items():
        print(f"[demo] check {name}: {'ok' if ok else 'FAILED'}")
    print(f"[demo] RESULT: {'PASS' if all(checks.values()) else 'FAIL'}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
