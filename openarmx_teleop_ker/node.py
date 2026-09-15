"""Configuration-driven KER teleoperation for arbitrary OpenArm robots."""
from __future__ import annotations
import threading, time
from dataclasses import dataclass
from pathlib import Path
from typing import Any
import numpy as np
import rclpy, yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import GripperCommand
from .ker_stream import CMD_STANDBY, CMD_STREAM, KERStream
from .wifi_stream import WiFiKERStream

def map_range(x, src, dst, clamp=True):
    if len(src) != 2 or len(dst) != 2 or src[0] == src[1]: raise ValueError("ranges must contain two different values")
    if clamp: x = max(min(src), min(max(src), x))
    return dst[0] + (x-src[0])*(dst[1]-dst[0])/(src[1]-src[0])

def convert_unit(value, source_unit, target_unit):
    """Convert source samples only when degree/radian units differ."""
    if source_unit == target_unit or source_unit in ("normalized", "custom"):
        return value
    if source_unit == "degree" and target_unit == "rad":
        return float(np.deg2rad(value))
    if source_unit == "rad" and target_unit == "degree":
        return float(np.rad2deg(value))
    raise ValueError(f"cannot convert input unit '{source_unit}' to '{target_unit}'")

@dataclass(frozen=True)
class Output:
    name: str; kind: str; endpoint: str; joints: list[str]; mappings: list[dict[str, Any]]; max_effort: float = 0.0

def _pair(v, name):
    if not isinstance(v, list) or len(v) != 2: raise ValueError(f"{name} must be a two-element list")
    return [float(v[0]), float(v[1])]

def load_mapping_config(path):
    with Path(path).expanduser().open(encoding="utf-8") as f: c = yaml.safe_load(f) or {}
    if c.get("schema_version") != 2: raise ValueError("configuration requires schema_version: 2")
    s = c.get("source", {}); field = str(s.get("packet_field", "angles")); expected = s.get("expected_length")
    channels = c.get("source_channels", {}); channels = {str(k): int(v) for k,v in channels.items()}
    filter_cfg = c.get("filter", {}) or {}
    safety_cfg = c.get("safety", {}) or {}
    defaults = c.get("transform_defaults", {}) or {}
    if not isinstance(defaults, dict): raise ValueError("transform_defaults must be a mapping")
    outputs=[]
    for item in c.get("outputs", []):
        kind=item.get("type"); endpoint=item.get("action") if kind == "gripper_action" else item.get("topic")
        if kind not in ("forward_position", "joint_trajectory", "gripper_action") or not endpoint: raise ValueError("invalid output type or endpoint")
        joints=[]; maps=[]
        for j in item.get("joints", []):
            t={**defaults, **(j.get("transform", {}) or {})}; src=j.get("source")
            if src not in channels: raise ValueError(f"unknown source channel: {src}")
            joints.append(j["name"]); maps.append({"source_index": channels[src], "source_unit": s.get("unit", "degree"), "input_unit": t.get("input_unit", s.get("unit", "degree")), "output_unit": t.get("output_unit", "rad"), "input_range": _pair(t.get("input_range"), "input_range"), "output_range": _pair(t.get("output_range"), "output_range"), "scale": float(t.get("scale", 1.0)), "offset": float(t.get("offset", 0.0)), "clamp_input": bool(t.get("clamp_input", True)), "clamp_output": bool(t.get("clamp_output", True)), "min": t.get("min"), "max": t.get("max")})
        outputs.append(Output(item["name"], kind, endpoint, joints, maps, float(item.get("max_effort",0.0))))
    if not outputs: raise ValueError("outputs must not be empty")
    return field, (int(expected) if expected is not None else None), outputs, c.get("startup", {}) or {}, filter_cfg, safety_cfg

class HampelFilter:
    def __init__(self, window_size=5, n_sigmas=3.0, min_threshold=5.0):
        self.window_size=window_size; self.n_sigmas=n_sigmas; self.min_threshold=min_threshold; self.history=None
    def process(self, values):
        current=np.asarray(values,dtype=float)
        if self.history is None: self.history=np.tile(current,(self.window_size,1)); return current
        median=np.median(self.history,axis=0); mad=np.median(np.abs(self.history-median),axis=0)
        filtered=np.where(np.abs(current-median)>np.maximum(self.n_sigmas*1.4826*mad,self.min_threshold),median,current)
        self.history[:-1]=self.history[1:]; self.history[-1]=filtered; return filtered

class JumpRejectFilter:
    """Reject an isolated source-data spike without smoothing normal data.

    Large changes are held until a following sample confirms the new region.
    The confirmation tolerance defaults to max_delta, so a deliberate fast
    motion is delayed by only one input packet instead of being median-smoothed.
    """
    def __init__(self, max_delta=20.0, confirm_samples=2, confirmation_delta=None):
        self.max_delta = np.asarray(max_delta, dtype=float)
        self.confirm_samples = max(1, int(confirm_samples))
        self.confirmation_delta = np.asarray(
            max_delta if confirmation_delta is None else confirmation_delta, dtype=float)
        self.last = None
        self.candidate = None
        self.candidate_count = None

    def process(self, values):
        current = np.asarray(values, dtype=float)
        if self.last is None:
            self.last = current.copy()
            self.candidate = np.zeros_like(current)
            self.candidate_count = np.zeros(current.shape, dtype=int)
            return current
        limits = self.max_delta
        if limits.ndim == 0:
            limits = np.full(current.shape, float(limits))
        if limits.size != current.size:
            raise ValueError("filter.max_delta must be scalar or match source length")
        large = np.abs(current - self.last) > limits
        confirm_limits = self.confirmation_delta
        if confirm_limits.ndim == 0:
            confirm_limits = np.full(current.shape, float(confirm_limits))
        if confirm_limits.size != current.size:
            raise ValueError("filter.confirmation_delta must be scalar or match source length")
        accepted = self.last.copy()
        accepted[~large] = current[~large]
        self.last[~large] = current[~large]
        self.candidate_count[~large] = 0
        for i in np.flatnonzero(large):
            if self.candidate_count[i] > 0 and abs(current[i] - self.candidate[i]) <= confirm_limits[i]:
                self.candidate_count[i] += 1
            else:
                self.candidate[i] = current[i]
                self.candidate_count[i] = 1
            if self.candidate_count[i] >= self.confirm_samples:
                self.last[i] = current[i]
                accepted[i] = current[i]
                self.candidate_count[i] = 0
        return accepted

class Processor:
    def __init__(self, outputs, filter_cfg=None):
        self.outputs=outputs; filter_cfg=filter_cfg or {}
        ftype = str(filter_cfg.get("type", "none")).lower()
        if filter_cfg.get("enabled",False) and ftype == "hampel":
            self.filter = HampelFilter(int(filter_cfg.get("window_size",5)), float(filter_cfg.get("n_sigmas",3.0)), float(filter_cfg.get("min_threshold",5.0)))
        elif filter_cfg.get("enabled",False) and ftype in ("jump_reject", "spike_reject"):
            self.filter = JumpRejectFilter(filter_cfg.get("max_delta",20.0), filter_cfg.get("confirm_samples",2), filter_cfg.get("confirmation_delta"))
        else:
            self.filter = None
    def process(self, raw):
        raw=self.filter.process(raw) if self.filter else raw
        out={}
        for o in self.outputs:
            vals=[]
            for m in o.mappings:
                source_value=convert_unit(float(raw[m["source_index"]]),m["source_unit"],m["input_unit"])
                x=map_range(source_value,m["input_range"],m["output_range"],m["clamp_input"])
                x = x * m["scale"] + m["offset"]
                if m["clamp_output"] and m["min"] is not None: x=max(x,float(m["min"]))
                if m["clamp_output"] and m["max"] is not None: x=min(x,float(m["max"]))
                vals.append(x)
            out[o.name]=np.asarray(vals,float)
        return out

def default_config_path(robot="openarm_2.0"):
    f=robot if robot.endswith((".yaml",".yml")) else robot+".yaml"
    return str(Path(get_package_share_directory("openarmx_teleop_ker"))/"config"/f)

class OpenArmXTeleopKer(Node):
    def __init__(self):
        super().__init__("openarmx_teleop_ker")
        for n,v in (("publish_rate_hz",500.0),("connection","usb"),("wifi_host","openarm-ker.local"),("wifi_port",19090),("wifi_connect_timeout",3.0),("wifi_socket_timeout",.02),("robot","openarm_2.0"),("config_file",""),("startup_ramp_sec",3.0)): self.declare_parameter(n,v)
        p=str(self.get_parameter("config_file").value).strip() or default_config_path(str(self.get_parameter("robot").value)); self._field,self._expected,self._outputs,start,filter_cfg,self._safety=load_mapping_config(p); self._proc=Processor(self._outputs,filter_cfg)
        self._ramp_sec=float(start.get("ramp_sec",self.get_parameter("startup_ramp_sec").value)); self._start_pos={str(k):float(v) for k,v in (start.get("positions",{}) or {}).items()}; self._latest=None; self._last_valid=None; self._last_command=None; self._ramp=None; self._ramp_t=0.; self._states={}; self._lock=threading.Lock(); self._stop=threading.Event(); self._pub={}; self._act={}; self._goals={}
        self.create_subscription(JointState,"/joint_states",self._state_cb,20)
        for o in self._outputs:
            if o.kind=="forward_position": self._pub[o.name]=self.create_publisher(Float64MultiArray,o.endpoint,10)
            elif o.kind=="joint_trajectory": self._pub[o.name]=self.create_publisher(JointTrajectory,o.endpoint,10)
            else: self._act[o.name]=ActionClient(self,GripperCommand,o.endpoint)
        conn=str(self.get_parameter("connection").value).lower(); self._stream=WiFiKERStream(str(self.get_parameter("wifi_host").value),int(self.get_parameter("wifi_port").value),float(self.get_parameter("wifi_connect_timeout").value),float(self.get_parameter("wifi_socket_timeout").value)) if conn=="wifi" else KERStream(); self._stream.connect(); self._stream.send_command(CMD_STREAM); threading.Thread(target=self._read,daemon=True).start(); self.create_timer(1.0/float(self.get_parameter("publish_rate_hz").value),self._publish)
    def _state_cb(self,msg): self._states.update({n:float(p) for n,p in zip(msg.name,msg.position)})
    def _read(self):
        while not self._stop.is_set():
            try:
                p=self._stream.recv()
                if p is not None and self._field in p and (self._expected is None or len(p[self._field])>=self._expected):
                    converted=self._proc.process(p[self._field])
                    has_nan=any(np.isnan(v).any() for v in converted.values())
                    has_inf=any(np.isinf(v).any() for v in converted.values())
                    invalid=(has_nan and self._safety.get("reject_nan",True)) or (has_inf and self._safety.get("reject_infinite",True))
                    if invalid:
                        if self._safety.get("hold_last_valid",True) and self._last_valid is not None: converted=self._last_valid
                        else: continue
                    else: self._last_valid=converted
                    with self._lock: self._latest=converted
            except Exception as e:
                self.get_logger().error(str(e))
                # If the transport recovers, start a fresh interpolation from
                # the current robot state instead of jumping to the new target.
                self._ramp = None
                self._last_command = None
                time.sleep(.1)
    def _publish(self):
        with self._lock: target=self._latest
        if target is None:return
        if self._ramp is None:
            self._ramp={o.name:np.asarray([self._states.get(j,self._start_pos.get(j,0.0)) for j in o.joints]) for o in self._outputs}; self._ramp_t=time.monotonic()
        a=min(1.0,(time.monotonic()-self._ramp_t)/self._ramp_sec) if self._ramp_sec>0 else 1.0
        for o in self._outputs:
            vals=self._ramp[o.name]+a*(target[o.name]-self._ramp[o.name])
            step_cfg=(self._safety.get("max_step",{}) or {})
            if step_cfg.get("enabled",False) and self._last_command is not None and o.name in self._last_command:
                limits=np.asarray((step_cfg.get("values",{}) or {}).get(o.name, []),float)
                if len(limits)==len(vals): vals=self._last_command[o.name]+np.clip(vals-self._last_command[o.name],-limits,limits)
            if o.kind=="forward_position": m=Float64MultiArray(); m.data=vals.tolist(); self._pub[o.name].publish(m)
            elif o.kind=="joint_trajectory": m=JointTrajectory(); m.joint_names=o.joints; q=JointTrajectoryPoint(); q.positions=vals.tolist(); m.points=[q]; self._pub[o.name].publish(m)
            elif self._act[o.name].server_is_ready() and (o.name not in self._goals or abs(float(vals[0])-self._goals[o.name])>1e-4):
                g=GripperCommand.Goal(); g.command.position=float(vals[0]); g.command.max_effort=o.max_effort; self._act[o.name].send_goal_async(g); self._goals[o.name]=float(vals[0])
            if self._last_command is None: self._last_command={}
            self._last_command[o.name]=vals
    def close(self):
        self._stop.set()
        try:self._stream.send_command(CMD_STANDBY); self._stream.close()
        except Exception:pass

def main(args=None):
    rclpy.init(args=args); n=None
    try:n=OpenArmXTeleopKer(); rclpy.spin(n)
    finally:
        if n:n.close(); n.destroy_node()
        rclpy.shutdown()
