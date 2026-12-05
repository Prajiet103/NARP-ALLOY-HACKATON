"""Standalone Kinova dual-arm MuJoCo twin. SIMULATED MOTION.

Self-contained - no imports from the rest of the project.
Loads Gen3 lite URDF from ../models/kortex_description/robots/
Streams 3D render as MJPEG to browser. WebSocket pushes decisions.

Run:
    pip install mujoco websockets Pillow pyyaml
    python twin.py
    # Open http://localhost:8080

In a second terminal:
    python bridge.py          # starts both simulated arm bridges

In a third terminal:
    python cli.py             # type targets like: 0.3 0 0.5
"""
from __future__ import annotations

import io, json, math, socket, threading, time
from pathlib import Path
from socketserver import ThreadingMixIn
import http.server

import mujoco
import numpy as np
from PIL import Image

# ---------------------------------------------------------------------------
# Config  (mirrors config/robots.yaml)
# ---------------------------------------------------------------------------
ARM_A = dict(robot_id="arm_a", base_pose=dict(x=0.0, y=0.0, yaw=0.0),
             reach=dict(min_radius=0.15, max_radius=0.90, min_z=0.05, max_z=1.10))
ARM_B = dict(robot_id="arm_b", base_pose=dict(x=0.80, y=0.0, yaw=math.pi),  # ASSUMED
             reach=dict(min_radius=0.15, max_radius=0.90, min_z=0.05, max_z=1.10))

URDF   = Path(__file__).parent / "kortex_description" / "robots" / "gen3_lite_local.urdf"
W, H   = 640, 360
STALE  = 0.5
JOINTS = ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6")

WINNER_RGBA = {
    "arm_a": [0.1, 0.9, 0.2, 0.9],
    "arm_b": [0.1, 0.4, 0.9, 0.9],
    None:    [0.9, 0.1, 0.1, 0.9],
}

# ---------------------------------------------------------------------------
# Kinova TCP protocol server  (alloy-kinova-v1)
# ---------------------------------------------------------------------------
import threading
from collections import deque

MAX_LINE = 4096

class KinovaServer:
    def __init__(self, robot_id: str, port: int):
        self.robot_id = robot_id
        self._sock = socket.socket()
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", port))
        self._sock.listen(1); self._sock.settimeout(0.2)
        self._lock = threading.Lock()
        self.latest = None; self.received_at = 0.0
        self.frames = 0; self.connections = 0
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._serve, daemon=True)

    def __enter__(self): self._t.start(); return self
    def __exit__(self, *_): self._stop.set(); self._t.join(2); self._sock.close()

    def snapshot(self):
        with self._lock:
            return self.latest, self.received_at, self.connections

    def _serve(self):
        while not self._stop.is_set():
            try: conn, _ = self._sock.accept()
            except TimeoutError: continue
            with conn:
                conn.settimeout(0.2)
                with self._lock: self.connections += 1; self.latest = None
                try: self._conn(conn)
                except (OSError, ValueError, KeyError, TypeError): pass
                finally:
                    with self._lock: self.latest = None

    def _conn(self, conn):
        buf = b""; ready = False; last_seq = -1
        while not self._stop.is_set():
            try: chunk = conn.recv(4096)
            except TimeoutError: continue
            if not chunk: return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if len(line) > MAX_LINE: raise ValueError("oversized")
                row = json.loads(line)
                if not ready:
                    if row.get("protocol") != "alloy-kinova-v1" or row.get("robot_id") != self.robot_id:
                        raise ValueError("bad handshake")
                    ready = True; conn.sendall(b'{"ack":true}\n')
                elif "seq" in row:
                    seq = row["seq"]
                    if type(seq) is not int or seq <= last_seq: raise ValueError("seq")
                    vals = {k: float(row[k]) for k in JOINTS}
                    last_seq = seq
                    with self._lock:
                        self.latest = vals; self.received_at = time.monotonic(); self.frames += 1

# ---------------------------------------------------------------------------
# Arbiter  (pure functions)
# ---------------------------------------------------------------------------
def _in_envelope(target, robot):
    pose = robot["base_pose"]; yaw = pose["yaw"]
    dx = target[0] - pose["x"]; dy = target[1] - pose["y"]
    r = math.hypot(dx*math.cos(yaw)+dy*math.sin(yaw), -dx*math.sin(yaw)+dy*math.cos(yaw))
    env = robot["reach"]
    return env["min_radius"] <= r <= env["max_radius"] and env["min_z"] <= target[2] <= env["max_z"]

def _dist(target, robot):
    p = robot["base_pose"]; return math.hypot(target[0]-p["x"], target[1]-p["y"])

def decide(target):
    """Returns (winner, reason, candidates). APPROXIMATE envelope check."""
    ca = _in_envelope(target, ARM_A); cb = _in_envelope(target, ARM_B)
    cands = (["arm_a"] if ca else []) + (["arm_b"] if cb else [])
    if not ca and not cb:
        return None, "Outside both envelopes (APPROXIMATE)", []
    if ca and not cb:
        return "arm_a", "Only arm_a envelope covers target (APPROXIMATE)", ["arm_a"]
    if cb and not ca:
        return "arm_b", "Only arm_b envelope covers target (APPROXIMATE)", ["arm_b"]
    da = _dist(target, ARM_A); db = _dist(target, ARM_B)
    if da <= db:
        return "arm_a", f"Both in envelope; arm_a nearer ({da:.3f}m vs {db:.3f}m) (APPROXIMATE)", cands
    return "arm_b", f"Both in envelope; arm_b nearer ({db:.3f}m vs {da:.3f}m) (APPROXIMATE)", cands

# ---------------------------------------------------------------------------
# MuJoCo scene
# ---------------------------------------------------------------------------
def build_scene():
    import os
    scene = mujoco.MjSpec()
    scene.option.gravity = [0, 0, -9.81]
    for pos in [[0.4, 0.5, 2.0], [0.4, -0.5, 2.0]]:
        lt = scene.worldbody.add_light(); lt.pos = pos; lt.dir = [0, 0, -1]; lt.diffuse = [0.6,0.6,0.6]
    gnd = scene.worldbody.add_geom()
    gnd.type = mujoco.mjtGeom.mjGEOM_PLANE; gnd.size = [5,5,0.1]; gnd.rgba = [0.25,0.25,0.28,1]
    sz = scene.worldbody.add_body(); sz.name = "shared_zone"; sz.pos = [0.40, 0.0, 0.001]
    szg = sz.add_geom(); szg.type = mujoco.mjtGeom.mjGEOM_BOX
    szg.size = [0.30, 0.45, 0.001]; szg.rgba = [1.0,0.7,0.0,0.3]; szg.contype = 0; szg.conaffinity = 0
    orig = os.getcwd(); os.chdir(URDF.parent)
    ra = mujoco.MjSpec.from_file(URDF.name)
    rb = mujoco.MjSpec.from_file(URDF.name)
    fa = scene.worldbody.add_frame(); fa.pos = [0.0, 0.0, 0.0]
    scene.attach(ra, prefix="a_", frame=fa)
    fb = scene.worldbody.add_frame(); fb.pos = [0.80, 0.0, 0.0]; fb.quat = [0,0,0,1]
    scene.attach(rb, prefix="b_", frame=fb)
    tb = scene.worldbody.add_body(); tb.name = "target"; tb.mocap = True; tb.pos = [0,0,-5]
    tg = tb.add_geom(); tg.type = mujoco.mjtGeom.mjGEOM_SPHERE
    tg.size = [0.045,0,0]; tg.rgba = [0.2,1.0,0.3,0.9]; tg.contype = 0; tg.conaffinity = 0
    model = scene.compile(); os.chdir(orig)
    return model

def jnt_indices(model, prefix):
    out = []
    for k in JOINTS:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{prefix}{k}")
        if jid < 0: raise ValueError(f"joint not found: {prefix}{k}")
        out.append(model.jnt_qposadr[jid])
    return out

def jpeg(pixels):
    buf = io.BytesIO(); Image.fromarray(pixels).save(buf, format="JPEG", quality=75)
    return buf.getvalue()

# ---------------------------------------------------------------------------
# HTML UI
# ---------------------------------------------------------------------------
HTML = """
<!DOCTYPE html><html><head><meta charset="utf-8">
<title>Kinova Twin [SIMULATED]</title>
<style>
body{margin:0;background:#0a0a0f;color:#e0e0e0;font-family:monospace;display:flex;height:100vh}
#left{flex:1;display:flex;flex-direction:column}
#bar{padding:5px 10px;background:#100a00;font-size:.78em;display:flex;gap:10px;align-items:center}
.badge{background:#332200;color:#ffaa00;padding:1px 6px;border-radius:2px;font-size:.7em}
#stream{flex:1;object-fit:contain;width:100%;background:#000}
#right{width:280px;background:#111;padding:12px;overflow-y:auto;display:flex;flex-direction:column;gap:10px}
.dec{font-size:1.2em;font-weight:bold;padding:9px;border-radius:3px}
.a{background:#0a2a18;color:#44ff88;border-left:4px solid #44ff88}
.b{background:#0a1428;color:#4488ff;border-left:4px solid #4488ff}
.none{background:#2a0a0a;color:#ff5555;border-left:4px solid #ff5555}
.w{background:#1a1a1a;color:#888;border-left:4px solid #444}
.lbl{font-size:.68em;color:#666;text-transform:uppercase;letter-spacing:1px;margin-bottom:2px}
.ab{padding:7px;border-radius:3px}
.jr{display:flex;justify-content:space-between;font-size:.76em;padding:1px 0;color:#bbb}
.lr{font-size:.7em;padding:3px 0;border-bottom:1px solid #1a1a1a}
#cs{margin-left:auto}
</style></head><body>
<div id="left">
  <div id="bar">
    <b style="color:#ffaa00">KINOVA DUAL-ARM TWIN</b>
    <span class="badge">SIMULATED MOTION</span>
    <span class="badge">ARM B POSE ASSUMED</span>
    <span class="badge">ENVELOPE APPROXIMATE</span>
    <span id="cs" style="color:#666">&#9679; connecting</span>
  </div>
  <img id="stream" src="/stream">
</div>
<div id="right">
  <div><div class="lbl">Decision</div><div id="dec" class="dec w">Waiting&hellip;</div></div>
  <div><div class="lbl">Reason</div><div id="rsn" style="font-size:.78em;color:#aaa">--</div></div>
  <div class="ab" style="border-left:3px solid #44ff88"><div class="lbl">Arm A <span class="badge">SIM</span></div><div id="ja">--</div></div>
  <div class="ab" style="border-left:3px solid #4488ff"><div class="lbl">Arm B <span class="badge">SIM&middot;ASSUMED</span></div><div id="jb">--</div></div>
  <div><div class="lbl">Log</div><div id="log"></div></div>
</div>
<script>
const LOG=[];let S={ja:null,jb:null,winner:null,reason:'--',got:false};
function fmt(j){return j?Object.entries(j).map(([k,v])=>`<div class="jr"><span>${k}</span><span>${(+v).toFixed(1)}&deg;</span></div>`).join(''):'<span style="color:#444">no data</span>';}
function upd(){
  const w=S.winner,d=document.getElementById('dec');
  d.className='dec '+(w==='arm_a'?'a':w==='arm_b'?'b':S.got?'none':'w');
  d.textContent=S.got?(w?'→ '+w.replace('_',' ').toUpperCase():'✕ NEITHER'):'Waiting…';
  document.getElementById('rsn').textContent=S.reason;
  document.getElementById('ja').innerHTML=fmt(S.ja);
  document.getElementById('jb').innerHTML=fmt(S.jb);
}
function conn(){
  const ws=new WebSocket(`ws://${location.hostname}:8765`);
  const cs=document.getElementById('cs');
  ws.onopen=()=>{cs.textContent='● live';cs.style.color='#44ff88';};
  ws.onclose=()=>{cs.textContent='○ off';cs.style.color='#ff5555';setTimeout(conn,2000);};
  ws.onmessage=ev=>{
    const m=JSON.parse(ev.data);
    if(m.type==='state'){S.ja=m.ja;S.jb=m.jb;}
    else if(m.type==='preview'){
      S.winner=m.winner;S.reason=m.reason;S.got=true;
      const col=m.winner==='arm_a'?'#44ff88':m.winner==='arm_b'?'#4488ff':'#ff5555';
      LOG.unshift({t:new Date().toLocaleTimeString(),w:m.winner,tgt:m.target,col});
      if(LOG.length>25)LOG.pop();
      document.getElementById('log').innerHTML=LOG.map(r=>`<div class="lr" style="color:${r.col}">${r.t} ${r.w||'NONE'} (${r.tgt.map(v=>v.toFixed(2)).join(',')})</div>`).join('');
    }
    upd();
  };
}
conn();
</script></body></html>
"""

# ---------------------------------------------------------------------------
# Main twin server
# ---------------------------------------------------------------------------
class Twin:
    def __init__(self):
        self._frame_lock = threading.Lock()
        self._frame: bytes | None = None
        self._ws_clients: set = set()
        self._ws_lock = threading.Lock()
        self._state = {"ja": None, "jb": None}
        self._prev: dict | None = None
        self._prev_lock = threading.Lock()

    # --- HTTP (threaded so MJPEG stream doesn't block HTML requests) ---
    def _http(self):
        twin = self
        class TS(ThreadingMixIn, http.server.HTTPServer):
            daemon_threads = True
        class H(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    try:
                        while True:
                            with twin._frame_lock:
                                f = twin._frame
                            if f is None:
                                time.sleep(0.05); continue
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + f + b"\r\n")
                            self.wfile.flush()
                            time.sleep(1/25)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                else:
                    body = HTML.encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers(); self.wfile.write(body)
            def log_message(self, *_): pass
        TS(("0.0.0.0", 8080), H).serve_forever()

    # --- Preview command server (from CLI) ---
    def _cmd(self):
        srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", 56323)); srv.listen(4); srv.settimeout(0.5)
        while True:
            try: conn, _ = srv.accept()
            except TimeoutError: continue
            try:
                data = b""
                conn.settimeout(0.5)
                while b"\n" not in data:
                    c = conn.recv(1024)
                    if not c: break
                    data += c
                row = json.loads(data.split(b"\n", 1)[0])
                if row.get("cmd") == "preview":
                    with self._prev_lock:
                        self._prev = {**row, "new": True}
            except (OSError, ValueError): pass
            finally:
                try: conn.close()
                except OSError: pass

    # --- WebSocket ---
    def _ws(self):
        import asyncio, websockets
        async def handler(ws):
            with self._ws_lock: self._ws_clients.add(ws)
            try: await ws.wait_closed()
            finally:
                with self._ws_lock: self._ws_clients.discard(ws)
        async def broadcast():
            while True:
                await asyncio.sleep(0.1)
                with self._ws_lock: clients = set(self._ws_clients)
                if not clients: continue
                msgs = [json.dumps({"type": "state", "ja": self._state["ja"], "jb": self._state["jb"]})]
                with self._prev_lock:
                    p = self._prev
                    if p and p.get("new"):
                        msgs.append(json.dumps({"type": "preview", "winner": p.get("winner"),
                                                 "reason": p.get("reason", ""), "target": p.get("target", [])}))
                        p["new"] = False
                dead = set()
                for ws in clients:
                    for m in msgs:
                        try: await ws.send(m)
                        except: dead.add(ws); break
                with self._ws_lock: self._ws_clients -= dead
        async def main():
            async with websockets.serve(handler, "0.0.0.0", 8765): await broadcast()
        asyncio.run(main())

    def run(self):
        print("[SIMULATED] Building MuJoCo scene (real Gen3 lite URDF)...")
        model = build_scene()
        data  = mujoco.MjData(model)
        idx_a = jnt_indices(model, "a_")
        idx_b = jnt_indices(model, "b_")
        target_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "target")
        target_mid = model.body_mocapid[target_bid]
        target_gid = next(i for i in range(model.ngeom) if model.geom_bodyid[i] == target_bid)
        renderer = mujoco.Renderer(model, height=H, width=W)
        cam = mujoco.MjvCamera()
        cam.lookat = np.array([0.4, 0.0, 0.3])
        cam.distance = 2.2; cam.elevation = -22; cam.azimuth = 155
        print(f"[SIMULATED] Scene OK  nq={model.nq}  njnt={model.njnt}")
        print("[SIMULATED] Open: http://localhost:8080")
        print("[SIMULATED] SIMULATED MOTION - ARM B POSE ASSUMED")
        threading.Thread(target=self._http, daemon=True).start()
        threading.Thread(target=self._cmd,  daemon=True).start()
        threading.Thread(target=self._ws,   daemon=True).start()
        with KinovaServer("arm_a", 56321) as sa, KinovaServer("arm_b", 56322) as sb:
            while True:
                tick = time.monotonic()
                now = time.monotonic()
                ja, ra, _ = sa.snapshot()
                jb, rb, _ = sb.snapshot()
                if ja and now - ra <= STALE:
                    for qi, k in zip(idx_a, JOINTS): data.qpos[qi] = math.radians(ja[k])
                    self._state["ja"] = ja
                if jb and now - rb <= STALE:
                    for qi, k in zip(idx_b, JOINTS): data.qpos[qi] = math.radians(jb[k])
                    self._state["jb"] = jb
                with self._prev_lock:
                    p = self._prev
                if p and p.get("new"):
                    tx, ty, tz = p["target"]
                    data.mocap_pos[target_mid] = [tx, ty, tz]
                    model.geom_rgba[target_gid] = WINNER_RGBA.get(p.get("winner"), WINNER_RGBA[None])
                    print(f"[SIMULATED] Preview ({tx:.2f},{ty:.2f},{tz:.2f}) -> {p.get('winner')}")
                    with self._prev_lock: self._prev["new"] = False
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=cam)
                with self._frame_lock:
                    self._frame = jpeg(renderer.render())
                time.sleep(max(0.0, 1/30 - (time.monotonic() - tick)))


if __name__ == "__main__":
    Twin().run()
