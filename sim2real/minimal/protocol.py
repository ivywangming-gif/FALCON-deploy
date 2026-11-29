"""Pinned HG protocol and fixed loopback isolation, no real adapter."""

from pathlib import Path
import socket
import sys
import tempfile
import numpy as np


def vec(value, name, size=29):
    raw = np.asarray(value)
    if raw.dtype.kind not in "fiu":
        raise ValueError(name + ": real numeric values required")
    a = raw.astype(float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(name)
    return a


_LOOPBACK_READY = False
SIM_DOMAIN = 177
SIM_STATE_TOPIC = "rt/falcon_round2/lowstate"
SIM_COMMAND_TOPIC = "rt/falcon_round2/lowcmd"


def build_hg(config, q, mode_machine, *, dq=None, tau=None):
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    q = vec(q, "command q")
    dq = np.zeros(29) if dq is None else vec(dq, "command dq")
    tau = np.zeros(29) if tau is None else vec(tau, "command tau")
    if type(mode_machine) is not int or not 0 <= mode_machine <= 255:
        raise ValueError("invalid mode_machine")
    msg = unitree_hg_msg_dds__LowCmd_()
    msg.mode_pr = 0
    msg.mode_machine = mode_machine
    # Each packet is new and all 35 slots are explicitly initialized.
    for i, m in enumerate(msg.motor_cmd):
        m.mode = 1 if i < 29 else 0
        m.q = 0.0
        m.dq = 0.0
        m.tau = 0.0
        m.kp = 0.0
        m.kd = 0.0
        m.reserve = 0
    for j, motor in enumerate(config["JOINT2MOTOR"]):
        m = msg.motor_cmd[motor]
        m.q = float(np.float32(q[j]))
        m.dq = float(np.float32(dq[j]))
        m.tau = float(np.float32(tau[j]))
        m.kp = float(np.float32(config["MOTOR_KP"][motor]))
        m.kd = float(np.float32(config["MOTOR_KD"][motor]))
    msg.reserve[:] = [0] * 4
    validate_hg(config, msg, mode_machine)
    msg.crc = CRC().Crc(msg)
    return msg


def validate_hg(config, msg, expected_mode):
    if (
        msg.mode_pr != 0
        or msg.mode_machine != expected_mode
        or len(msg.motor_cmd) != 35
    ):
        raise ValueError("HG header/mode/slots mismatch")
    lo = np.array(config["motor_pos_lower_limit_list"])
    hi = np.array(config["motor_pos_upper_limit_list"])
    vel = np.array(config["motor_vel_limit_list"])
    effort = np.array(config["motor_effort_limit_list"])
    for i, m in enumerate(msg.motor_cmd):
        values = np.array([m.q, m.dq, m.tau, m.kp, m.kd])
        if (
            not np.isfinite(values).all()
            or (np.abs(values) > np.finfo(np.float32).max).any()
            or m.kp < 0
            or m.kd < 0
            or m.reserve != 0
        ):
            raise ValueError("invalid HG motor fields")
        if i < 29:
            if (
                m.mode != 1
                or m.q < float(np.float32(lo[i]))
                or m.q > float(np.float32(hi[i]))
                or abs(m.dq) > vel[i]
                or abs(m.tau) > effort[i]
            ):
                raise ValueError("motor command bounds")
            if np.float32(m.kp) != np.float32(config["MOTOR_KP"][i]) or np.float32(
                m.kd
            ) != np.float32(config["MOTOR_KD"][i]):
                raise ValueError("unapproved gain change")
        elif m.mode != 0 or (values != 0).any():
            raise ValueError("spare HG slot active")
    if any(msg.reserve):
        raise ValueError("nonzero HG reserve")
    return True


class SingleInstance:
    def __init__(self, name="falcon-validation-177"):
        import fcntl

        self.stream = open(Path(tempfile.gettempdir()) / (name + ".lock"), "a+")
        try:
            fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            self.stream.close()
            raise RuntimeError("another FALCON validation instance is active") from None

    def close(self):
        if not self.stream.closed:
            self.stream.close()


def initialize_loopback():
    """Reject a reused SDK singleton; never inherit a prior network participant."""
    from unitree_sdk2py.core.channel import ChannelFactory, ChannelFactoryInitialize

    if getattr(ChannelFactory, "_ChannelFactory__initialized", False):
        raise RuntimeError("DDS already initialized; use a fresh isolated process")
    interface = "lo0" if sys.platform == "darwin" else "lo"
    if interface not in dict(socket.if_nameindex()).values():
        raise RuntimeError("loopback interface unavailable")
    # The SDK creates a Domain with explicit interface XML. Override its default
    # tracing and multicast/peer discovery settings before creating that Domain.
    import unitree_sdk2py.core.channel as channel

    channel.ChannelConfigHasInterface = f'''<CycloneDDS><Domain Id="any"><General>
      <Interfaces><NetworkInterface name="{interface}" multicast="false"/></Interfaces>
      <AllowMulticast>false</AllowMulticast></General><Discovery>
      <Peers><Peer Address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'''
    ChannelFactoryInitialize(SIM_DOMAIN, interface)
    global _LOOPBACK_READY
    _LOOPBACK_READY = True
    return interface
