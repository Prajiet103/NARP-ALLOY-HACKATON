"""SIMULATED arm bridges. Streams synthetic joint angles to the twin.
Run: python bridge.py
This starts both arm_a and arm_b bridges in the same process.
"""
import json, math, socket, threading, time

JOINTS = ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6")
HOME   = {"joint_1": 0.0, "joint_2": -15.0, "joint_3": 180.0,
           "joint_4": -90.0, "joint_5": 0.0, "joint_6": 90.0}

def connect(host, port, robot_id, timeout=60):
    deadline = time.monotonic() + timeout
    hdr = json.dumps({"protocol": "alloy-kinova-v1", "robot_id": robot_id,
                      "source": "simulated"}).encode() + b"\n"
    while time.monotonic() < deadline:
        s = socket.socket()
        try:
            s.settimeout(2); s.connect((host, port))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.sendall(hdr)
            reply = b""
            while b"\n" not in reply:
                chunk = s.recv(256)
                if not chunk: raise OSError("closed")
                reply += chunk
            if not json.loads(reply.split(b"\n",1)[0]).get("ack"): raise OSError("no ack")
            print(f"[SIMULATED] {robot_id} connected")
            return s
        except (OSError, ValueError): s.close(); time.sleep(0.3)
    raise TimeoutError(f"No ack for {robot_id}")

def run_arm(robot_id, port):
    sock = connect("127.0.0.1", port, robot_id)
    seq  = 0; start = time.monotonic(); phase = 0.0 if robot_id == "arm_a" else math.pi
    try:
        while True:
            t = time.monotonic() - start
            swing = 20.0 * math.sin(0.4 * t + phase)
            vals  = {**HOME, "joint_1": HOME["joint_1"] + swing,
                              "joint_2": HOME["joint_2"] + 10*math.sin(0.3*t+phase)}
            sock.sendall(json.dumps({"seq": seq, **vals}).encode() + b"\n")
            seq += 1; time.sleep(1/30)
    except (KeyboardInterrupt, BrokenPipeError):
        sock.close()

if __name__ == "__main__":
    ta = threading.Thread(target=run_arm, args=("arm_a", 56321), daemon=True)
    tb = threading.Thread(target=run_arm, args=("arm_b", 56322), daemon=True)
    ta.start(); tb.start()
    print("[SIMULATED] Both bridges running. Ctrl-C to stop.")
    try:
        ta.join(); tb.join()
    except KeyboardInterrupt:
        print("stopped")
