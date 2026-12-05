"""Dual Kinova Gen3 web console.

Run:  ~/kvenv/bin/python -m uvicorn webui.server:app --host 127.0.0.1 --port 8000
Env:  ARM_A_IP (default 192.168.1.10), ARM_B_IP (default 192.168.1.11)
"""
from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from collections import deque
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse

from .arm import Arm

HERE = Path(__file__).parent
WAYPOINTS_FILE = HERE / "waypoints.json"
RECORD_DIR = HERE / "recordings"
POLL_HZ = 40
BROADCAST_HZ = 15

ARMS: dict[str, Arm] = {
    "A": Arm("Arm A", os.environ.get("ARM_A_IP", "192.168.1.10")),
    "B": Arm("Arm B", os.environ.get("ARM_B_IP", "192.168.1.11")),
}

app = FastAPI(title="Kinova Dual Console")
clients: set[WebSocket] = set()
events: deque = deque(maxlen=60)
stop_threads = threading.Event()


def log(msg: str, level: str = "info") -> None:
    events.appendleft({"t": time.time(), "msg": msg, "level": level})


# ---------------- waypoints ----------------
def load_waypoints() -> list[dict]:
    try:
        return json.loads(WAYPOINTS_FILE.read_text())
    except Exception:
        return []


def save_waypoints(wps: list[dict]) -> None:
    WAYPOINTS_FILE.write_text(json.dumps(wps, indent=2))


waypoints = load_waypoints()


# ---------------- recorder ----------------
class Recorder:
    def __init__(self) -> None:
        self.fh = None
        self.path: Path | None = None
        self.rows = 0
        self.lock = threading.Lock()

    def start(self) -> str:
        with self.lock:
            self.stop()
            RECORD_DIR.mkdir(exist_ok=True)
            self.path = RECORD_DIR / time.strftime("run_%Y%m%d_%H%M%S.jsonl")
            self.fh = self.path.open("w")
            self.rows = 0
            return self.path.name

    def write(self, arm_id: str, fb: dict) -> None:
        if self.fh is None:
            return
        with self.lock:
            if self.fh:
                self.fh.write(json.dumps({"arm": arm_id, "ip": ARMS[arm_id].ip, **fb}) + "\n")
                self.rows += 1

    def stop(self) -> None:
        if self.fh:
            self.fh.close()
            self.fh = None

    def status(self) -> dict:
        return {"active": self.fh is not None, "file": self.path.name if self.path else None,
                "rows": self.rows}


recorder = Recorder()


# ---------------- sequence runner ----------------
class Sequencer:
    def __init__(self) -> None:
        self.thread: threading.Thread | None = None
        self.abort = threading.Event()
        self.status = {"running": False, "step": None, "total": 0, "loop": False}

    def run(self, names: list[str], loop: bool, speed: float) -> None:
        if self.thread and self.thread.is_alive():
            raise RuntimeError("sequence already running")
        self.abort.clear()
        self.thread = threading.Thread(target=self._run, args=(names, loop, speed), daemon=True)
        self.thread.start()

    def _run(self, names: list[str], loop: bool, speed: float) -> None:
        self.status = {"running": True, "step": None, "total": len(names), "loop": loop}
        log(f"Sequence started ({len(names)} steps{', looping' if loop else ''})")
        try:
            while True:
                for i, name in enumerate(names):
                    if self.abort.is_set():
                        return
                    self.status["step"] = i
                    goto_waypoint(name, speed, wait=True, abort=self.abort)
                if not loop:
                    break
            log("Sequence finished")
        except Exception as e:
            log(f"Sequence error: {e}", "error")
        finally:
            self.status = {"running": False, "step": None, "total": 0, "loop": False}

    def stop(self) -> None:
        self.abort.set()


sequencer = Sequencer()


def connected_arms(ids) -> list[tuple[str, Arm]]:
    out = []
    for i in ids:
        arm = ARMS.get(i)
        if arm is None:
            raise ValueError(f"unknown arm {i}")
        if not arm.connected:
            raise RuntimeError(f"{arm.name} is not connected")
        out.append((i, arm))
    return out


def fan_out(fn, ids) -> None:
    """Run fn(arm_id, arm) on every target arm at the same time."""
    targets = connected_arms(ids)
    errs: list[str] = []
    threads = []
    for i, a in targets:
        def work(i=i, a=a):
            try:
                fn(i, a)
            except Exception as e:
                errs.append(f"{a.name}: {e}")
        t = threading.Thread(target=work)
        t.start()
        threads.append(t)
    for t in threads:
        t.join()
    if errs:
        raise RuntimeError("; ".join(errs))


def goto_waypoint(name: str, speed: float, wait: bool, abort: threading.Event | None = None) -> None:
    wp = next((w for w in waypoints if w["name"] == name), None)
    if wp is None:
        raise ValueError(f"no waypoint {name}")
    ids = [i for i in wp["joints"] if i in ARMS]

    def go(i, a):
        a.move_joints(wp["joints"][i], speed)

    fan_out(go, ids)
    if wait:
        for i in ids:
            while not ARMS[i].wait_action(0.2):
                if abort is not None and abort.is_set():
                    return
                if not ARMS[i].action_running:
                    break
    grip = wp.get("gripper") or {}
    gids = [i for i in grip if i in ARMS and grip[i] is not None]
    if gids:
        fan_out(lambda i, a: a.gripper(grip[i]), gids)
        if wait:
            time.sleep(0.8)


# ---------------- arm threads ----------------
def arm_loop(arm_id: str, arm: Arm) -> None:
    period = 1.0 / POLL_HZ
    while not stop_threads.is_set():
        if not arm.connected:
            try:
                arm.connect()
                log(f"{arm.name} connected at {arm.ip} ({arm.n_joints} joints)")
            except Exception as e:
                arm.error = f"connect failed: {e}"
                arm.close()
                stop_threads.wait(2.0)
                continue
        t0 = time.monotonic()
        try:
            fb = arm.poll()
            recorder.write(arm_id, fb)
        except Exception as e:
            log(f"{arm.name} lost: {e}", "error")
            arm.error = str(e)
            arm.close()
            continue
        stop_threads.wait(max(0.0, period - (time.monotonic() - t0)))


@app.on_event("startup")
async def startup() -> None:
    for i, a in ARMS.items():
        threading.Thread(target=arm_loop, args=(i, a), daemon=True).start()
    asyncio.create_task(broadcaster())


@app.on_event("shutdown")
async def shutdown() -> None:
    stop_threads.set()
    recorder.stop()
    for a in ARMS.values():
        try:
            if a.connected:
                a.stop()
        except Exception:
            pass
        a.close()


def snapshot() -> dict:
    return {
        "type": "state",
        "arms": {
            i: {"name": a.name, "ip": a.ip, "connected": a.connected, "error": a.error,
                "n_joints": a.n_joints, "fb": a.last_feedback if a.connected else None}
            for i, a in ARMS.items()
        },
        "events": list(events)[:25],
        "waypoints": waypoints,
        "sequence": sequencer.status,
        "recording": recorder.status(),
    }


async def broadcaster() -> None:
    while True:
        if clients:
            msg = json.dumps(snapshot())
            dead = []
            for ws in list(clients):
                try:
                    await ws.send_text(msg)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                clients.discard(ws)
        await asyncio.sleep(1.0 / BROADCAST_HZ)


# ---------------- commands ----------------
MIRROR = {"lin": (1, -1, 1), "ang": (-1, 1, -1)}  # reflect across the arm's XZ plane


def handle(cmd: dict) -> str | None:
    c = cmd.get("cmd")
    ids = cmd.get("targets") or list(ARMS)

    if c == "stop":
        sequencer.stop()
        fan_out(lambda i, a: a.stop(), [i for i in ids if ARMS[i].connected])
        return None
    if c == "estop":
        sequencer.stop()
        fan_out(lambda i, a: a.estop(), [i for i in ids if ARMS[i].connected])
        log("EMERGENCY STOP applied", "error")
        return None
    if c == "clear_faults":
        fan_out(lambda i, a: a.clear_faults(), ids)
        return "faults cleared"
    if c == "home":
        fan_out(lambda i, a: a.home(), ids)
        return "homing"
    if c == "gripper":
        fan_out(lambda i, a: a.gripper(cmd["value"]), ids)
        return None
    if c == "jog_twist":
        mirror = cmd.get("mirror") and len(ids) > 1
        lin, ang = cmd.get("lin", [0, 0, 0]), cmd.get("ang", [0, 0, 0])

        def jog(i, a):
            if mirror and i == ids[-1]:
                a.jog_twist([v * m for v, m in zip(lin, MIRROR["lin"])],
                            [v * m for v, m in zip(ang, MIRROR["ang"])], cmd.get("frame", "base"))
            else:
                a.jog_twist(lin, ang, cmd.get("frame", "base"))

        fan_out(jog, ids)
        return None
    if c == "jog_joint":
        fan_out(lambda i, a: a.jog_joint(int(cmd["joint"]), float(cmd["speed"])), ids)
        return None
    if c == "move_joints":
        fan_out(lambda i, a: a.move_joints(cmd["angles"], cmd.get("speed", 20)), ids)
        return "moving joints"
    if c == "move_pose":
        fan_out(lambda i, a: a.move_pose(cmd["pose"], cmd.get("lin_speed", 0.1)), ids)
        return "moving to pose"
    if c == "copy_joints":
        src, dst = ARMS[cmd["src"]], cmd["dst"]
        angles = [j["pos"] for j in src.last_feedback["joints"]]
        fan_out(lambda i, a: a.move_joints(angles, cmd.get("speed", 20)), [dst])
        return f"{ARMS[dst].name} copying {src.name}"
    if c == "waypoint_save":
        name = (cmd.get("name") or "").strip() or f"WP{len(waypoints) + 1}"
        wp = {"name": name, "joints": {}, "gripper": {}}
        for i, a in connected_arms(ids):
            wp["joints"][i] = [round(j["pos"], 3) for j in a.last_feedback["joints"]]
            g = a.last_feedback.get("gripper")
            wp["gripper"][i] = None if g is None else round(g / 100.0, 3)
        waypoints[:] = [w for w in waypoints if w["name"] != name] + [wp]
        save_waypoints(waypoints)
        return f"saved {name}"
    if c == "waypoint_delete":
        waypoints[:] = [w for w in waypoints if w["name"] != cmd["name"]]
        save_waypoints(waypoints)
        return None
    if c == "waypoint_move":
        idx = next(k for k, w in enumerate(waypoints) if w["name"] == cmd["name"])
        j = idx + int(cmd["delta"])
        if 0 <= j < len(waypoints):
            waypoints[idx], waypoints[j] = waypoints[j], waypoints[idx]
            save_waypoints(waypoints)
        return None
    if c == "waypoint_goto":
        goto_waypoint(cmd["name"], cmd.get("speed", 20), wait=False)
        return f"going to {cmd['name']}"
    if c == "sequence_run":
        names = cmd.get("names") or [w["name"] for w in waypoints]
        if not names:
            raise ValueError("no waypoints saved")
        sequencer.run(names, bool(cmd.get("loop")), cmd.get("speed", 20))
        return None
    if c == "sequence_stop":
        sequencer.stop()
        fan_out(lambda i, a: a.stop(), [i for i in ARMS if ARMS[i].connected])
        return "sequence stopped"
    if c == "record_start":
        f = recorder.start()
        log(f"Recording to {f}")
        return None
    if c == "record_stop":
        recorder.stop()
        log(f"Recording stopped ({recorder.rows} rows)")
        return None
    raise ValueError(f"unknown command {c}")


QUIET = {"jog_twist", "jog_joint", "gripper", "stop"}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    clients.add(ws)
    await ws.send_text(json.dumps(snapshot()))
    try:
        while True:
            cmd = json.loads(await ws.receive_text())
            try:
                msg = await asyncio.to_thread(handle, cmd)
                if msg and cmd.get("cmd") not in QUIET:
                    log(msg)
            except Exception as e:
                log(f"{cmd.get('cmd')}: {e}", "error")
                await ws.send_text(json.dumps({"type": "error", "msg": str(e)}))
    except WebSocketDisconnect:
        pass
    finally:
        clients.discard(ws)
        # Safety: a client that drops mid-jog stops its arms via the jog watchdog.


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(HERE / "static" / "index.html")
