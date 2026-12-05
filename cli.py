"""Arbiter CLI. Type a target (x y z) and see the decision.
Run: python cli.py
"""
import json, math, socket

ARM_A = dict(robot_id="arm_a", base_pose=dict(x=0.0, y=0.0, yaw=0.0),
             reach=dict(min_radius=0.15, max_radius=0.90, min_z=0.05, max_z=1.10))
ARM_B = dict(robot_id="arm_b", base_pose=dict(x=0.80, y=0.0, yaw=math.pi),
             reach=dict(min_radius=0.15, max_radius=0.90, min_z=0.05, max_z=1.10))

def _in_envelope(target, robot):
    pose = robot["base_pose"]; yaw = pose["yaw"]
    dx = target[0] - pose["x"]; dy = target[1] - pose["y"]
    r = math.hypot(dx*math.cos(yaw)+dy*math.sin(yaw), -dx*math.sin(yaw)+dy*math.cos(yaw))
    env = robot["reach"]
    return env["min_radius"] <= r <= env["max_radius"] and env["min_z"] <= target[2] <= env["max_z"]

def _dist(t, r): p=r["base_pose"]; return math.hypot(t[0]-p["x"], t[1]-p["y"])

def decide(target):
    ca = _in_envelope(target, ARM_A); cb = _in_envelope(target, ARM_B)
    cands = (["arm_a"] if ca else []) + (["arm_b"] if cb else [])
    if not ca and not cb: return None, "Outside both envelopes (APPROXIMATE)", []
    if ca and not cb:     return "arm_a", "Only arm_a covers target (APPROXIMATE)", ["arm_a"]
    if cb and not ca:     return "arm_b", "Only arm_b covers target (APPROXIMATE)", ["arm_b"]
    da = _dist(target, ARM_A); db = _dist(target, ARM_B)
    if da <= db: return "arm_a", f"Both in envelope; arm_a nearer ({da:.3f}m) (APPROXIMATE)", cands
    return "arm_b", f"Both in envelope; arm_b nearer ({db:.3f}m) (APPROXIMATE)", cands

COL = {"arm_a": "\033[92m", "arm_b": "\033[94m", None: "\033[91m"}
RST = "\033[0m"

def preview(target, winner, reason):
    try:
        s = socket.create_connection(("127.0.0.1", 56323), timeout=1)
        s.sendall(json.dumps({"cmd":"preview","target":list(target),
                               "winner":winner,"reason":reason}).encode()+b"\n")
        s.close()
    except OSError:
        print("  [preview] twin not reachable")

if __name__ == "__main__":
    print("\n=== Kinova Two-Arm Arbiter (SIMULATED) ===")
    print("Arm A: (0.00, 0.00)  Arm B: (0.80, 0.00) [ASSUMED]")
    print("Envelope check: APPROXIMATE cylindrical annulus")
    print("Demo targets:  -0.3 0 0.5  |  1.5 0 0.5  |  0.2 0 0.5  |  0.65 0 0.5  |  0.4 0 1.5")
    print()
    while True:
        try: raw = input("Target x y z (q=quit): ").strip()
        except (EOFError, KeyboardInterrupt): break
        if raw.lower() in {"q","quit"}: break
        parts = raw.split()
        if len(parts) != 3: print("  Need 3 numbers"); continue
        try: target = tuple(float(p) for p in parts)
        except ValueError: print("  Not numbers"); continue
        winner, reason, cands = decide(target)
        c = COL.get(winner, RST)
        print(f"  {c}Winner : {winner}{RST}")
        print(f"  Reason : {reason}")
        if cands: print(f"  Both   : {cands}")
        preview(target, winner, reason)
