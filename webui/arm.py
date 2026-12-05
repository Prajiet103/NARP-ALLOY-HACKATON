"""One Kinova Gen3 connection: fast UDP feedback + TCP command channel."""
from __future__ import annotations

import os

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import threading
import time
from dataclasses import dataclass, field

from kortex_api.RouterClient import RouterClient
from kortex_api.SessionManager import SessionManager
from kortex_api.TCPTransport import TCPTransport
from kortex_api.UDPTransport import UDPTransport
from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.client_stubs.BaseCyclicClientRpc import BaseCyclicClient
from kortex_api.autogen.messages import Base_pb2, Session_pb2

JOG_WATCHDOG_S = 0.35  # stop a jog if the UI stops refreshing it
MAX_JOINT_SPEED = 40.0  # deg/s cap for any joint motion we command
MAX_LIN_SPEED = 0.15  # m/s cap for Cartesian jog
MAX_ANG_SPEED = 30.0  # deg/s cap for Cartesian rotation jog


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, float(v)))


@dataclass
class Arm:
    name: str
    ip: str
    user: str = "admin"
    password: str = "admin"

    connected: bool = False
    error: str | None = None
    last_feedback: dict = field(default_factory=dict)
    n_joints: int = 0
    action_running: bool = False

    def __post_init__(self) -> None:
        self._lock = threading.RLock()
        self._jog_deadline = 0.0
        self._action_done = threading.Event()
        self._action_ok = True
        self._notif_handle = None
        self._tcp = self._udp = None
        self._sessions: list[SessionManager] = []

    # ---------- connection ----------
    def connect(self) -> None:
        with self._lock:
            self.close()
            info = Session_pb2.CreateSessionInfo(
                username=self.user,
                password=self.password,
                session_inactivity_timeout=60000,
                connection_inactivity_timeout=2000,
            )
            self._tcp = TCPTransport()
            tcp_router = RouterClient(self._tcp, self._on_router_error)
            self._tcp.connect(self.ip, 10000)
            self._udp = UDPTransport()
            udp_router = RouterClient(self._udp, self._on_router_error)
            self._udp.connect(self.ip, 10001)
            for r in (tcp_router, udp_router):
                s = SessionManager(r)
                s.CreateSession(info)
                self._sessions.append(s)
            self.base = BaseClient(tcp_router)
            self.cyclic = BaseCyclicClient(udp_router)
            mode = Base_pb2.ServoingModeInformation(servoing_mode=Base_pb2.SINGLE_LEVEL_SERVOING)
            self.base.SetServoingMode(mode)
            self._notif_handle = self.base.OnNotificationActionTopic(
                self._on_action, Base_pb2.NotificationOptions()
            )
            self.n_joints = self.base.GetActuatorCount().count
            self.connected, self.error = True, None

    def close(self) -> None:
        with self._lock:
            try:
                if self._notif_handle is not None:
                    self.base.Unsubscribe(self._notif_handle)
            except Exception:
                pass
            for s in self._sessions:
                try:
                    s.CloseSession()
                except Exception:
                    pass
            self._sessions = []
            for t in (self._tcp, self._udp):
                try:
                    if t:
                        t.disconnect()
                except Exception:
                    pass
            self._tcp = self._udp = None
            self._notif_handle = None
            self.connected = False

    def _on_router_error(self, e) -> None:
        self.error = f"router: {e}"

    def _on_action(self, n) -> None:
        ev = n.action_event
        if ev == Base_pb2.ACTION_START:
            self.action_running = True
        elif ev in (Base_pb2.ACTION_END, Base_pb2.ACTION_ABORT):
            self.action_running = False
            self._action_ok = ev == Base_pb2.ACTION_END
            self._action_done.set()

    # ---------- feedback ----------
    def poll(self) -> dict:
        fb = self.cyclic.RefreshFeedback()
        b = fb.base
        grip = [m.position for m in fb.interconnect.gripper_feedback.motor]
        self.last_feedback = {
            "t": time.time(),
            "state": Base_pb2.ArmState.Name(b.active_state).replace("ARMSTATE_", ""),
            "voltage": b.arm_voltage,
            "current": b.arm_current,
            "temp_cpu": b.temperature_cpu,
            "faults": b.fault_bank_a | b.fault_bank_b,
            "warnings": b.warning_bank_a | b.warning_bank_b,
            "tool": [b.tool_pose_x, b.tool_pose_y, b.tool_pose_z,
                     b.tool_pose_theta_x, b.tool_pose_theta_y, b.tool_pose_theta_z],
            "twist": [b.tool_twist_linear_x, b.tool_twist_linear_y, b.tool_twist_linear_z],
            "wrench": [b.tool_external_wrench_force_x, b.tool_external_wrench_force_y,
                       b.tool_external_wrench_force_z],
            "joints": [
                {
                    "pos": a.position,
                    "vel": a.velocity,
                    "torque": a.torque,
                    "current": a.current_motor,
                    "temp": a.temperature_motor,
                    "fault": bool(a.fault_bank_a or a.fault_bank_b),
                }
                for a in fb.actuators
            ],
            "gripper": grip[0] if grip else None,
            "action_running": self.action_running,
        }
        if self._jog_deadline and time.monotonic() > self._jog_deadline:
            self._jog_deadline = 0.0
            self.stop()
        return self.last_feedback

    # ---------- commands ----------
    def stop(self) -> None:
        with self._lock:
            self._jog_deadline = 0.0
            self.base.Stop()

    def estop(self) -> None:
        with self._lock:
            self._jog_deadline = 0.0
            self.base.ApplyEmergencyStop()

    def clear_faults(self) -> None:
        with self._lock:
            self.base.ClearFaults()

    def _execute(self, action: Base_pb2.Action) -> None:
        self._jog_deadline = 0.0
        self._action_done.clear()
        self.action_running = True
        self.base.ExecuteAction(action)

    def wait_action(self, timeout: float = 60.0) -> bool:
        done = self._action_done.wait(timeout)
        return done and self._action_ok

    def home(self) -> None:
        with self._lock:
            req = Base_pb2.RequestedActionType(action_type=Base_pb2.REACH_JOINT_ANGLES)
            for a in self.base.ReadAllActions(req).action_list:
                if a.name == "Home":
                    self._action_done.clear()
                    self.action_running = True
                    self.base.ExecuteActionFromReference(a.handle)
                    return
            raise RuntimeError("No 'Home' action on arm")

    def move_joints(self, angles: list[float], speed: float = 20.0) -> None:
        if len(angles) != self.n_joints:
            raise ValueError(f"expected {self.n_joints} angles")
        a = Base_pb2.Action(name="webui_joints")
        for i, v in enumerate(angles):
            ja = a.reach_joint_angles.joint_angles.joint_angles.add()
            ja.joint_identifier, ja.value = i, float(v) % 360.0
        c = a.reach_joint_angles.constraint
        c.type = Base_pb2.JOINT_CONSTRAINT_SPEED
        c.value = min(abs(speed), MAX_JOINT_SPEED)
        with self._lock:
            self._execute(a)

    def move_pose(self, pose: list[float], lin_speed: float = 0.1, ang_speed: float = 20.0) -> None:
        a = Base_pb2.Action(name="webui_pose")
        p = a.reach_pose.target_pose
        p.x, p.y, p.z, p.theta_x, p.theta_y, p.theta_z = map(float, pose)
        s = a.reach_pose.constraint.speed
        s.translation = min(abs(lin_speed), MAX_LIN_SPEED)
        s.orientation = min(abs(ang_speed), MAX_ANG_SPEED)
        with self._lock:
            self._execute(a)

    def jog_twist(self, lin: list[float], ang: list[float], frame: str = "base") -> None:
        cmd = Base_pb2.TwistCommand(
            reference_frame=Base_pb2.CARTESIAN_REFERENCE_FRAME_TOOL
            if frame == "tool" else Base_pb2.CARTESIAN_REFERENCE_FRAME_BASE,
            duration=0,
        )
        t = cmd.twist
        t.linear_x, t.linear_y, t.linear_z = (_clamp(v, MAX_LIN_SPEED) for v in lin)
        t.angular_x, t.angular_y, t.angular_z = (_clamp(v, MAX_ANG_SPEED) for v in ang)
        with self._lock:
            self.base.SendTwistCommand(cmd)
            self._jog_deadline = time.monotonic() + JOG_WATCHDOG_S

    def jog_joint(self, joint: int, speed: float) -> None:
        js = Base_pb2.JointSpeeds()
        for i in range(self.n_joints):
            s = js.joint_speeds.add()
            s.joint_identifier, s.value, s.duration = i, (_clamp(speed, MAX_JOINT_SPEED) if i == joint else 0.0), 0
        with self._lock:
            self.base.SendJointSpeedsCommand(js)
            self._jog_deadline = time.monotonic() + JOG_WATCHDOG_S

    def gripper(self, position: float) -> None:
        """position: 0 = open, 1 = closed."""
        cmd = Base_pb2.GripperCommand(mode=Base_pb2.GRIPPER_POSITION)
        f = cmd.gripper.finger.add()
        f.finger_identifier, f.value = 1, max(0.0, min(1.0, float(position)))
        with self._lock:
            self.base.SendGripperCommand(cmd)
