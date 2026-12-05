# Kinova Dual-Arm MuJoCo Twin (standalone)

**SIMULATED MOTION** - no real hardware.

## Setup

```bash
pip install mujoco websockets Pillow
```

The URDF and mesh files are in `kortex_description/` (copied from ros2_kortex).

## Run (3 terminals)

```bash
# T1 - twin server + 3D render stream
python twin.py
# Open http://localhost:8080

# T2 - simulated arm joints
python bridge.py

# T3 - arbiter CLI
python cli.py
```

## Demo targets

| Input | Result |
|---|---|
| `-0.3 0 0.5` | Only Arm A |
| `1.5 0 0.5` | Only Arm B |
| `0.2 0 0.5` | Both - A nearer |
| `0.65 0 0.5` | Both - B nearer |
| `0.4 0 1.5` | Neither |

## What you see

- Left: live MuJoCo 3D render of both Gen3 lite arms (real URDF mesh geometry)
- Right: decision panel, joint angles, decision log
- Coloured sphere appears at the target: green=A, blue=B, red=neither

**All motion SIMULATED. Arm B base pose ASSUMED (0.80 m, yaw=pi). Envelope APPROXIMATE.**
