"""Unified SDK transports with independent laboratory admission for real DDS.

Python uses the pinned SDK's channel, HG types and CRC. Matching waits belong
to startup; the periodic path never retries or queues an application command.
QoS bounds DDS reliable-history waiting, not all native-call wall-clock time.
The native backend uses the official HG SDK with an explicit one-shot binding.
"""

import ctypes as ct
import hashlib
import importlib.metadata
import importlib
import math
from pathlib import Path
import sys
import socket
import time
from types import SimpleNamespace

import numpy as np

from . import protocol
from .state import StateReceiver

CHANNEL_SHA256 = "8a58eea2bc6bb8792e5b5fa76949407bd8c2ef8af07172d1a3a465bcc544e247"
CPP_COMMIT = "b7fec6020eb93d4c059a6edf19905e12a75a8d3d"
WIRELESS_TOPIC = "rt/falcon_round2/wirelesscontroller"
QOS_PROFILE = "reliable0-volatile-keep1-resource1-lifespan20ms"


class BackendUnavailable(RuntimeError):
    pass


def backend_info(name="python_sdk"):
    """Pure selection metadata: self-check/sim never imports either SDK."""
    if name not in ("python_sdk", "cpp_sdk"):
        raise ValueError("unknown SDK backend; no fallback")
    return dict(
        requested=name,
        status="IMPLEMENTED",
        real_motion_authorized=False,
        cpp_native_executed=False,
        reason="pinned Python HG transport"
        if name == "python_sdk"
        else "official SDK one-shot native HG transport; compiled extension required",
        platform=sys.platform,
    )


def _context(mode, communication=None, permit=None):
    """Validate isolation/admission before importing an SDK or creating DDS."""
    if mode == "loopback-dds":
        expected = dict(
            interface="lo0" if sys.platform == "darwin" else "lo",
            domain=protocol.SIM_DOMAIN,
            command_topic=protocol.SIM_COMMAND_TOPIC,
            state_topic=protocol.SIM_STATE_TOPIC,
            wireless_topic=WIRELESS_TOPIC,
        )
        if communication is not None and communication != expected:
            raise PermissionError(
                "isolated communication is fixed to loopback/domain177/test topics"
            )
        if expected["interface"] not in dict(socket.if_nameindex()).values():
            raise RuntimeError("loopback interface unavailable")
        return expected
    if mode not in ("real", "real-readonly"):
        raise PermissionError("unsupported SDK communication mode")
    from sim2real.admission import require_permit

    require_permit(permit, scope="connect")
    if mode == "real-readonly":
        require_permit(permit, scope="readonly")
    else:
        require_permit(permit, scope="motion")
        if permit.conditions.get("writer_qos_profile") != QOS_PROFILE:
            raise PermissionError(
                "transport QoS profile has not been independently reviewed"
            )
    approved = permit.communication
    if communication is None or communication != approved:
        raise PermissionError("communication differs from signed review")
    expected_keys = {
        "interface",
        "domain",
        "command_topic",
        "state_topic",
        "wireless_topic",
    }
    if (
        set(approved) != expected_keys
        or approved["domain"] != 0
        or approved["command_topic"] != "rt/lowcmd"
        or approved["state_topic"] != "rt/lowstate"
        or approved["wireless_topic"] != "rt/wirelesscontroller"
        or approved["interface"] in ("lo", "lo0", "")
    ):
        raise PermissionError("invalid reviewed robot communication")
    if approved["interface"] not in dict(socket.if_nameindex()).values():
        raise RuntimeError("reviewed network interface unavailable")
    return approved


def _require(permit, scope):
    from sim2real.admission import require_permit

    return require_permit(permit, scope=scope)


def _command_deadline(started, snapshot, deadline):
    """Keep the originating cycle deadline through message construction/Write."""
    if deadline is not None and (
        type(deadline) not in (int, float)
        or not math.isfinite(deadline)
        or deadline <= started
    ):
        raise ValueError("expired or invalid complete-cycle deadline")
    return min(
        started + 0.02,
        snapshot.received_at + 0.06,
        math.inf if deadline is None else deadline,
    )


def _python_api():
    from cyclonedds.core import DDSStatus
    from cyclonedds.internal import DDS, InvalidSample, c_call, dds_c_t
    from cyclonedds.qos import Policy, Qos
    from cyclonedds.util import duration
    from unitree_sdk2py.core import channel
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    if (
        importlib.metadata.version("cyclonedds") != "0.10.2"
        or importlib.metadata.version("unitree_sdk2py") != "1.0.1"
    ):
        raise BackendUnavailable("pinned unitree_sdk2py1.0.1/CycloneDDS0.10.2 required")
    if (
        hashlib.sha256(Path(channel.__file__).read_bytes()).hexdigest()
        != CHANNEL_SHA256
    ):
        raise BackendUnavailable(
            "SDK channel source differs from pinned reviewed version"
        )

    class NativeStatus(DDS):
        @c_call("dds_get_publication_matched_status")
        def matched(
            self,
            writer: dds_c_t.entity,
            status: ct.POINTER(dds_c_t.publication_matched_status),
        ) -> dds_c_t.returnv:
            pass

    qos = Qos(
        Policy.Reliability.Reliable(max_blocking_time=0),
        Policy.Durability.Volatile,
        Policy.History.KeepLast(depth=1),
        Policy.ResourceLimits(
            max_samples=1, max_instances=1, max_samples_per_instance=1
        ),
        Policy.Lifespan(lifespan=duration(milliseconds=20)),
    )
    return SimpleNamespace(
        channel=channel,
        LowCmd=LowCmd_,
        LowState=LowState_,
        Wireless=WirelessController_,
        crc=CRC(),
        qos=qos,
        native_status=NativeStatus(0),
        dds=dds_c_t,
        invalid_sample=InvalidSample,
        DDSStatus=DDSStatus,
    )


class BoundedPublisher:
    """Pinned channel with explicit DDS QoS and no SDK matching sleep in Write.

    A successful raw DataWriter.write returns None or raises. True below means
    local DDS acceptance only. A late accepted call must still be accounted for
    by Engine's unchanged deadline/receipt transaction, never retried here.
    """

    def __init__(self, api, topic, message_type, *, context=None, permit=None):
        self.permit = permit
        if context is not None:
            _require(permit, "connect")
            if context != permit.communication or topic != context["command_topic"]:
                raise PermissionError(
                    "only the reviewed robot command publisher is allowed"
                )
        elif not protocol._LOOPBACK_READY or topic not in (
            protocol.SIM_COMMAND_TOPIC,
            protocol.SIM_STATE_TOPIC,
            WIRELESS_TOPIC,
        ):
            raise PermissionError("fixed isolated loopback context/topic required")
        self.api = api
        self.closed = False
        self.revoked = False
        self.ready = False
        self.reason = ""
        self.last_write = None
        self.channel = api.channel.ChannelFactory().CreateChannel(topic, message_type)
        self.raw = None
        try:
            # Public SDK creation path actually passes QoS to DataWriter.
            self.channel.SetWriter(api.qos)
            # SDK has no public one-shot writer or matching getter. This exact
            # private layout is source-hash pinned; incompatible layouts fail.
            self.raw = self.channel._Channel__writer._Writer__writer
            self.raw.set_status_mask(
                self.raw.get_status_mask() | api.DDSStatus.PublicationMatched
            )
            actual = self.raw.get_qos()
            if any(policy not in actual for policy in api.qos):
                raise BackendUnavailable("requested bounded writer QoS not applied")
            self.actual_qos = actual.asdict()
        except BaseException:
            self.close()
            raise

    def matched(self):
        if self.closed:
            return 0
        status = self.api.dds.publication_matched_status()
        rc = self.api.native_status.matched(self.raw._ref, ct.byref(status))
        if rc < 0:
            raise OSError("DDS publication status unavailable: " + str(rc))
        return int(status.current_count)

    def revoke(self, reason):
        self.revoked, self.reason = True, str(reason)
        return False

    def wait_ready(self, timeout=2.0):
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("invalid startup match timeout")
        end = time.monotonic() + timeout
        while not self.closed and not self.revoked:
            if self.matched() > 0:
                self.ready = True
                return True
            if time.monotonic() >= end:
                return self.revoke("startup subscriber match timeout")
            time.sleep(min(0.002, max(0, end - time.monotonic())))
        return False

    def write(self, message, *, deadline, gate=None):
        self.last_write = dict(accepted=False, native_called=False)
        if self.closed or self.revoked or not self.ready:
            return False
        if not math.isfinite(deadline) or time.monotonic() >= deadline:
            return self.revoke("expired command rejected before native Write")
        started = time.perf_counter()
        try:
            if getattr(self, "permit", None) is not None:
                _require(self.permit, "motion")
            if self.matched() == 0:
                return self.revoke("subscriber match lost; no retry or queued command")
            if gate is not None and gate() is not True:
                return self.revoke("final transport authority/state gate rejected")
            if self.closed or self.revoked or not self.ready:
                return self.revoke("publisher closed or revoked in final gate")
            if getattr(self, "permit", None) is not None:
                _require(self.permit, "motion")
            # Recheck after status query; this cannot make match-to-write atomic.
            if time.monotonic() >= deadline:
                return self.revoke("command expired in final SDK gate")
            self.last_write["native_called"] = True
            self.raw.write(message)
            self.last_write["accepted"] = True
            return True
        except Exception as exc:
            return self.revoke(type(exc).__name__ + ": " + str(exc))
        finally:
            self.last_write["elapsed_s"] = time.perf_counter() - started
            self.last_write["completed_after_deadline"] = time.monotonic() >= deadline

    def close(self):
        if self.closed:
            return
        self.closed, self.ready = True, False
        # SDK CloseWriter only deletes its own raw reference. Release ours first.
        self.raw = None
        channel, self.channel = self.channel, None
        channel.CloseWriter()


class _LatestSubscriber:
    """Pinned SDK channel ownership, bounded direct reader callback, no queue.

    The upstream callback indexes samples[0] even after an empty take. Override
    that instance callback before Init, without modifying SDK/site-packages.
    No worker queue may assign a new timestamp to an older delivered frame.
    Private layout is guarded by the exact channel source SHA in _python_api.
    """

    def __init__(self, api, topic, message_type, callback, on_error):
        self.closed = False
        self.channel = api.channel.ChannelFactory().CreateChannel(topic, message_type)
        try:
            reader = getattr(self.channel, "_Channel__reader")
            if not hasattr(reader, "_Reader__OnDataAvailable"):
                raise BackendUnavailable("pinned SDK reader layout changed")

            def available(native_reader):
                if self.closed or native_reader is None:
                    return
                try:
                    for message in native_reader.take(1) or ():
                        if not isinstance(message, api.invalid_sample):
                            callback(message)
                except Exception as exc:
                    on_error("SDK reader callback failed: " + repr(exc))

            setattr(reader, "_Reader__OnDataAvailable", available)
            self.channel.SetReader(handler=callback, queueLen=0)
        except BaseException:
            self.Close()
            raise

    def Close(self):
        if self.closed:
            return
        self.closed = True
        channel, self.channel = self.channel, None
        if channel is not None:
            channel.CloseReader()


class _ControlManagement:
    """Explicit startup RPC; it never releases a controller automatically."""

    def send_before(self, target, snapshot, deadline):
        """Send with the Engine's absolute monotonic deadline, without renewal."""
        if deadline is None:
            return self.revoke("complete-cycle deadline is required")
        return self.send(target, snapshot, deadline=deadline)

    def _get_control_client(self):
        _require(self.permit, "connect")
        if self._control_client is None:
            if self.backend == "cpp_sdk":
                client = self.native_module.MotionSwitcher(
                    self.interface, self.communication["domain"], permit=self.permit
                )
                client.open()
            else:
                from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
                    MotionSwitcherClient,
                )

                # The official Python constructor creates RPC endpoints. Admission
                # above must precede it, just as for the HG transport itself.
                client = MotionSwitcherClient.__new__(MotionSwitcherClient)
                self._control_client = client
                try:
                    MotionSwitcherClient.__init__(client)
                    client.SetTimeout(1.0)
                    client.Init()
                except BaseException:
                    self._close_control()
                    raise
            self._control_client = client
        return self._control_client

    def query_control(self):
        if self.closed:
            raise RuntimeError("transport closed")
        if self.mode == "loopback-dds":
            result = dict(code=0, name="", motion="", conflict=False)
        elif self.backend == "cpp_sdk":
            result = dict(self._get_control_client().query())
        else:
            code, value = self._get_control_client().CheckMode()
            if type(code) is not int or (
                code == 0
                and (
                    not isinstance(value, dict)
                    or type(value.get("name")) is not str
                    or type(value.get("form")) is not str
                )
            ):
                raise RuntimeError("malformed control service response")
            value = value if isinstance(value, dict) else {}
            result = dict(
                code=int(code),
                name=str(value.get("name", "")),
                motion=str(value.get("form", "")),
            )
        if type(result.get("code")) is not int or type(result.get("name")) is not str:
            raise RuntimeError("malformed control service response")
        result.update(
            conflict=bool(result["code"] != 0 or result["name"]),
            received_at=time.monotonic(),
        )
        result["confirmed"] = not result["conflict"]
        self.ownership = result
        if result["conflict"]:
            self.control_confirmed = False
        return dict(result)

    def release_control(self):
        if self.mode == "loopback-dds":
            raise PermissionError("isolated tests cannot release real control services")
        _require(self.permit, "release")
        self.control_confirmed = False
        client = self._get_control_client()
        if self.backend == "cpp_sdk":
            result = client.release_authorized(
                "independently-reviewed-explicit-release"
            )
            code = result["code"]
        else:
            code, _ = client.ReleaseMode()
        if code != 0:
            raise RuntimeError("control release rejected: " + str(code))
        result = self.query_control()
        if result["conflict"]:
            raise RuntimeError("control service remained active after explicit release")
        return result

    def enable_control(self):
        if self.closed or self.revoked or self.mode == "real-readonly":
            raise PermissionError("transport cannot enable sending")
        if self.mode == "real":
            _require(self.permit, "motion")
        snap = self.receiver.snapshot()
        if (
            snap is None
            or not snap.valid
            or not 0 <= time.monotonic() - snap.received_at <= 0.06
        ):
            raise PermissionError(
                "fresh valid feedback is required before enabling sending"
            )
        if self.query_control()["conflict"]:
            raise PermissionError("official control service conflict")
        if self.backend == "cpp_sdk" and not self.native.enable_send():
            raise PermissionError("native sending gate rejected authorization")
        self.control_confirmed = True
        return True

    def _close_control(self):
        client, self._control_client = self._control_client, None
        if client is None:
            return
        if self.backend == "cpp_sdk":
            client.close()
        else:
            # This pinned Python SDK has no Client.Close. Explicitly close both
            # owned channels and join its receive queue without patching the SDK.
            stub = getattr(client, "_ClientBase__stub", None)
            if stub is None:
                return
            try:
                reader = getattr(stub, "_ClientStub__recvChannel", None)
                if reader is not None:
                    reader.CloseReader()
            finally:
                writer = getattr(stub, "_ClientStub__sendChannel", None)
                if writer is not None:
                    writer.CloseWriter()


class PythonSdkTransport(_ControlManagement):
    """Official Python HG transport sharing Engine's send/receipt interface."""

    mode = "loopback-dds"
    backend = "python_sdk"

    def __init__(self, config, *, mode="loopback-dds", communication=None, permit=None):
        self.communication = _context(mode, communication, permit)
        self.mode, self.permit = mode, permit
        self._control_client = None
        self.ownership = None
        self.config = config
        self.closed = False
        self.revoked = False
        self.reason = ""
        self.control_confirmed = False
        self.total_sent = 0
        self.last_accepted_target = None
        self.remote = None
        self.state_received = 0
        self.receiver = StateReceiver(config)
        self.publishers, self.subscribers = [], []
        self.api = _python_api()
        if mode == "loopback-dds":
            self.interface = protocol.initialize_loopback()
        else:
            if getattr(
                self.api.channel.ChannelFactory, "_ChannelFactory__initialized", False
            ):
                raise RuntimeError(
                    "DDS already initialized; use a fresh reviewed process"
                )
            self.interface = self.communication["interface"]
            self.api.channel.ChannelFactoryInitialize(
                self.communication["domain"], self.interface
            )
        try:
            self.command_pub = self.make_publisher("command")
            self.make_subscriber("state", self._on_state)
            self.make_subscriber("wireless", self._on_wireless)
        except BaseException:
            self.close()
            raise

    def _kind(self, kind):
        mapping = {
            "command": (self.communication["command_topic"], self.api.LowCmd),
            "state": (self.communication["state_topic"], self.api.LowState),
            "wireless": (self.communication["wireless_topic"], self.api.Wireless),
        }
        if kind not in mapping:
            raise ValueError("unknown isolated message kind")
        return mapping[kind]

    def make_publisher(self, kind):
        if self.closed:
            raise RuntimeError("transport closed")
        if self.mode != "loopback-dds" and kind != "command":
            raise PermissionError("robot state/remote test publishers are forbidden")
        topic, cls = self._kind(kind)
        publisher = BoundedPublisher(
            self.api,
            topic,
            cls,
            context=self.communication if self.mode != "loopback-dds" else None,
            permit=self.permit,
        )
        self.publishers.append(publisher)
        return publisher

    def make_subscriber(self, kind, callback):
        if self.closed:
            raise RuntimeError("transport closed")
        topic, cls = self._kind(kind)
        subscriber = _LatestSubscriber(self.api, topic, cls, callback, self.revoke)
        self.subscribers.append(subscriber)
        return subscriber

    def _on_state(self, message):
        if self.closed:
            return
        self.state_received += 1
        snapshot = self.receiver.ingest_hg(message, self.api.crc)
        if snapshot is not None and not snapshot.valid and self.control_confirmed:
            self.revoke("invalid HG feedback: " + snapshot.reason)

    def _on_wireless(self, message):
        if self.closed:
            return
        axes = np.asarray([message.lx, message.ly, message.rx, message.ry], dtype=float)
        if (
            not np.isfinite(axes).all()
            or np.max(abs(axes)) > 1
            or not 0 <= message.keys < 65536
        ):
            self.revoked, self.control_confirmed = True, False
            self.reason = "invalid wireless SDK frame"
            return
        # Immutable, receive-time stamped snapshot; callbacks never run Policy.
        self.remote = (int(message.keys), tuple(axes.tolist()), time.monotonic())

    def wait_ready(self, timeout=2.0):
        if self.closed or self.revoked:
            return False
        if not self.command_pub.wait_ready(timeout):
            self.revoked, self.reason = True, self.command_pub.reason
            return False
        self.control_confirmed = self.mode == "loopback-dds"
        return True

    def poll(self):
        return self.receiver.snapshot()

    def revoke(self, reason="authority revoked"):
        self.revoked, self.control_confirmed, self.reason = True, False, str(reason)
        return self.command_pub.revoke(reason)

    def send(self, target, snapshot, *, deadline=None):
        if self.closed or self.revoked or not self.control_confirmed:
            return False
        if self.mode == "real-readonly":
            return False
        if self.mode == "real":
            try:
                _require(self.permit, "motion")
            except PermissionError as exc:
                return self.revoke(exc)
        now = time.monotonic()
        if (
            snapshot is None
            or not snapshot.valid
            or not 0 <= now - snapshot.received_at <= 0.06
        ):
            self.revoked, self.control_confirmed = True, False
            self.reason = "invalid/stale send snapshot; existing 60ms TEST ONLY bound"
            return False
        try:
            deadline = _command_deadline(now, snapshot, deadline)
        except ValueError as exc:
            return self.revoke(exc)
        message = protocol.build_hg(self.config, target, snapshot.mode_machine)

        def final_gate():
            if self.closed or self.revoked or not self.control_confirmed:
                return False
            latest = self.receiver.snapshot()
            check = time.monotonic()
            return (
                latest is not None
                and latest.valid
                and latest.sequence >= snapshot.sequence
                and latest.mode_machine == snapshot.mode_machine
                and 0 <= check - latest.received_at <= 0.06
                and 0 <= check - snapshot.received_at <= 0.06
            )

        accepted = self.command_pub.write(
            message,
            deadline=deadline,
            gate=final_gate,
        )
        if accepted:
            self.total_sent += 1
            self.last_accepted_target = np.array(
                [message.motor_cmd[m].q for m in self.config["JOINT2MOTOR"]]
            )
            if self.command_pub.last_write.get("completed_after_deadline"):
                # Acceptance cannot be recalled. Preserve its ledger/target but
                # revoke so Engine cannot commit a command that finished late.
                self.revoke("SDK locally accepted after command deadline")
        else:
            self.revoked, self.control_confirmed = True, False
            self.reason = self.command_pub.reason
        return accepted

    def close(self):
        if self.closed:
            return
        self.closed, self.control_confirmed = True, False
        errors = []
        try:
            self._close_control()
        except Exception as exc:
            errors.append(repr(exc))
        for publisher in reversed(self.publishers):
            try:
                publisher.close()
            except Exception as exc:
                errors.append(repr(exc))
        for subscriber in reversed(self.subscribers):
            try:
                subscriber.Close()
            except Exception as exc:
                errors.append(repr(exc))
        self.publishers.clear()
        self.subscribers.clear()
        self.receiver.close()
        if errors:
            raise RuntimeError("SDK resource close failed: " + "; ".join(errors))


class _NativeReceiver(StateReceiver):
    def __init__(self, config, read):
        super().__init__(config)
        self._read = read

    def snapshot(self):
        if not self.closed:
            frame = self._read()
            if frame.get("sequence", 0):
                self.ingest_native(frame)
        return super().snapshot()


class CppSdkTransport(_ControlManagement):
    """Real official C++ SDK, one-shot HG sends, shared unchanged Policy interface.

    C++ callbacks copy one complete HG frame under a short lock. Python snapshots
    keep that frame's original sequence/time; polling never makes old data fresh.
    No Python SDK, Python receive thread, cached-motion writer or fallback exists.
    """

    backend = "cpp_sdk"

    def __init__(self, config, *, mode="loopback-dds", communication=None, permit=None):
        self.communication = _context(mode, communication, permit)
        self.mode, self.permit, self.config = mode, permit, config
        self.closed, self.revoked, self.control_confirmed = False, False, False
        self.reason, self.remote, self.ownership = "", None, None
        self._control_client = None
        self.total_sent, self.state_received, self._remote_sequence = 0, 0, 0
        self.last_accepted_target, self.last_write = None, None
        self.native = None
        self.receiver = StateReceiver(config)
        try:
            self.native_module = importlib.import_module("falcon_sdk2_native")
        except (ImportError, OSError) as exc:
            raise BackendUnavailable(
                "cpp_sdk native dependency is unavailable; run scripts/build_sdk.sh with the target Python ABI: "
                + str(exc)
            ) from exc
        if self.native_module.sdk_commit != CPP_COMMIT:
            raise BackendUnavailable("native SDK commit mismatch; no fallback")
        self.interface = self.communication["interface"]
        self._kp = protocol.vec(config["MOTOR_KP"], "MOTOR_KP").astype(np.float32)
        self._kd = protocol.vec(config["MOTOR_KD"], "MOTOR_KD").astype(np.float32)
        self._zero = [0.0] * 29
        try:
            self.native = self.native_module.Transport(
                self.interface,
                self.communication["domain"],
                self.communication["command_topic"],
                self.communication["state_topic"],
                self.communication["wireless_topic"],
                mode == "loopback-dds",
                60.0,
                permit=self.permit,
            )
            self.native.open()
            self.receiver = _NativeReceiver(config, self.native.state_snapshot)
            self.actual_qos = dict(self.native.qos_info())
            expected = dict(
                reliability=1,
                max_blocking_ns=0,
                history_depth=1,
                max_samples=1,
                max_instances=1,
                max_samples_per_instance=1,
                lifespan_ns=20_000_000,
                volatile=True,
            )
            if any(self.actual_qos.get(k) != v for k, v in expected.items()):
                raise BackendUnavailable(
                    "native writer QoS differs from reviewed transport profile"
                )
        except BaseException:
            self.close()
            raise

    def poll(self):
        if self.closed:
            return None
        state = self.receiver.snapshot()
        self.state_received = self.receiver.sequence
        frame = self.native.remote_snapshot()
        sequence = frame.get("sequence", 0)
        if sequence and sequence != self._remote_sequence:
            self._remote_sequence = sequence
            axes = np.asarray(frame.get("axes"))
            if (
                frame.get("valid") is not True
                or axes.shape != (4,)
                or not np.isfinite(axes).all()
                or np.max(abs(axes)) > 1
                or type(frame.get("keys")) is not int
                or not 0 <= frame["keys"] < 65536
            ):
                self.revoke("invalid native wireless frame")
            else:
                self.remote = (
                    frame["keys"],
                    tuple(axes.tolist()),
                    frame["received_at"],
                )
        return state

    def wait_ready(self, timeout=2.0):
        if self.closed or self.revoked or self.mode == "real-readonly":
            return False
        result = self.native.wait_ready(timeout)
        if not result:
            self.revoke("startup command subscriber match timeout")
        return bool(result)

    def revoke(self, reason="authority revoked"):
        self.revoked, self.control_confirmed, self.reason = True, False, str(reason)
        if self.native is not None:
            self.native.revoke(self.reason)
        return False

    def send(self, target, snapshot, *, deadline=None):
        if (
            self.closed
            or self.revoked
            or not self.control_confirmed
            or self.mode == "real-readonly"
        ):
            return False
        started = time.monotonic()
        try:
            if self.mode == "real":
                _require(self.permit, "motion")
            if (
                snapshot is None
                or not snapshot.valid
                or not 0 <= started - snapshot.received_at <= 0.06
            ):
                return self.revoke("invalid/stale native send source")
            deadline = _command_deadline(started, snapshot, deadline)
            q = protocol.vec(target, "command q").astype(np.float32)
            motor = q[np.asarray(self.config["MOTOR2JOINT"], dtype=int)]
            if (
                not np.isfinite(motor).all()
                or np.any(
                    motor
                    < np.asarray(
                        self.config["motor_pos_lower_limit_list"], dtype=np.float32
                    )
                )
                or np.any(
                    motor
                    > np.asarray(
                        self.config["motor_pos_upper_limit_list"], dtype=np.float32
                    )
                )
            ):
                return self.revoke("native target outside preserved motor limits")
            # Native builds HG35 and CRC once; it rechecks actual latest/source
            # frame age, mode, deadline, match and native authority before Write.
            deadline_ns = int(deadline * 1e9)
            receipt = self.native.send(
                motor.tolist(),
                self._zero,
                self._kp.tolist(),
                self._kd.tolist(),
                self._zero,
                snapshot.mode_machine,
                0,
                deadline_ns,
                snapshot.sequence,
            )
            self.last_write = dict(receipt)
            if receipt.get("accepted") is True:
                self.total_sent += 1
                # Keep accepted float32 motor targets in joint order. A late
                # accepted packet remains in this ledger; Engine refuses commit.
                self.last_accepted_target = motor[
                    np.asarray(self.config["JOINT2MOTOR"], dtype=int)
                ].copy()
                if receipt.get("finished_after_deadline") or receipt.get(
                    "permission_revoked"
                ):
                    self.revoked, self.control_confirmed = True, False
                return True
            return self.revoke(receipt.get("reason", "native send rejected"))
        except Exception as exc:
            return self.revoke(type(exc).__name__ + ": " + str(exc))

    def close(self):
        if self.closed:
            return
        self.closed, self.control_confirmed = True, False
        errors = []
        try:
            if self.native is not None:
                self.native.revoke("transport closing")
        except Exception as exc:
            errors.append(repr(exc))
        try:
            self._close_control()
        except Exception as exc:
            errors.append(repr(exc))
        try:
            if self.native is not None:
                self.native.close()
        except Exception as exc:
            errors.append(repr(exc))
        self.receiver.close()
        if errors:
            raise RuntimeError("native resource close failed: " + "; ".join(errors))


def create_transport(
    config,
    backend="python_sdk",
    *,
    mode="loopback-dds",
    communication=None,
    permit=None,
):
    _context(mode, communication, permit)
    backend_info(backend)
    cls = CppSdkTransport if backend == "cpp_sdk" else PythonSdkTransport
    return cls(config, mode=mode, communication=communication, permit=permit)
