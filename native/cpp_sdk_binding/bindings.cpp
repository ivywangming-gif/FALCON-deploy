#include "transport.hpp"
#include <algorithm>
#include <cmath>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
namespace py = pybind11;
using namespace falcon;
namespace {
// Python admission is checked while holding the GIL. Only the native call below
// each gate releases it. DDS callbacks never touch these Python objects.
struct BoundTransport {
  py::object permit;
  Config reviewed;
  Transport native;
  BoundTransport(Config c, py::object p)
      : permit(std::move(p)), reviewed(c), native(c) {}
  void gate(const char *scope) {
    if (reviewed.isolated)
      return;
    if (permit.is_none()) {
      native.revoke("independent review missing");
      PyErr_SetString(PyExc_PermissionError,
                      "verified independent laboratory review is required "
                      "before native real DDS");
      throw py::error_already_set();
    }
    try {
      py::module_::import("sim2real.admission")
          .attr("require_permit")(permit, py::arg("scope") = scope);
      py::dict expected;
      expected["interface"] = reviewed.nic;
      expected["domain"] = reviewed.domain;
      expected["command_topic"] = reviewed.command_topic;
      expected["state_topic"] = reviewed.state_topic;
      expected["wireless_topic"] = reviewed.remote_topic;
      py::dict communication = permit.attr("communication");
      if (!communication.equal(expected)) {
        PyErr_SetString(
            PyExc_PermissionError,
            "native communication differs from independent reviewed permit");
        throw py::error_already_set();
      }
    } catch (...) {
      native.revoke("independent admission denied");
      throw;
    }
  }
};
struct BoundSwitcher {
  py::object permit;
  std::string nic;
  uint32_t domain;
  MotionSwitcher native;
  BoundSwitcher(std::string n, uint32_t d, double timeout, py::object p)
      : permit(std::move(p)), nic(n), domain(d), native(n, d, timeout) {}
  void gate(const char *scope) {
    if (permit.is_none()) {
      PyErr_SetString(PyExc_PermissionError,
                      "verified independent laboratory review is required "
                      "before MotionSwitcher DDS");
      throw py::error_already_set();
    }
    py::module_::import("sim2real.admission")
        .attr("require_permit")(permit, py::arg("scope") = scope);
    auto communication = permit.attr("communication");
    if (communication["interface"].cast<std::string>() != nic ||
        communication["domain"].cast<uint32_t>() != domain) {
      PyErr_SetString(
          PyExc_PermissionError,
          "MotionSwitcher NIC/domain differs from independent reviewed permit");
      throw py::error_already_set();
    }
  }
};
py::dict state_dict(const State &s) {
  py::dict d;
  d["q"] = s.q;
  d["dq"] = s.dq;
  d["tau_est"] = s.tau_est;
  d["voltage"] = s.voltage;
  d["motor_status"] = s.motor_status;
  d["motor_mode"] = s.motor_mode;
  d["temperature"] = s.temperature;
  d["quaternion"] = s.quaternion;
  d["gyroscope"] = s.gyroscope;
  d["accelerometer"] = s.accelerometer;
  d["rpy"] = s.rpy;
  d["sequence"] = s.sequence;
  d["received_at_ns"] = s.received_at_ns;
  d["received_at"] = s.received_at_ns * 1e-9;
  d["source_progress_at_ns"] = s.source_progress_at_ns;
  d["source_progress_at"] = s.source_progress_at_ns * 1e-9;
  d["tick"] = s.tick;
  d["mode_machine"] = s.mode_machine;
  d["mode_pr"] = s.mode_pr;
  d["crc"] = s.crc;
  d["crc_ok"] = s.crc_ok;
  d["valid"] = s.valid;
  d["reason"] = s.reason;
  return d;
}
py::dict remote_dict(const Remote &r) {
  py::dict d;
  d["axes"] = r.axes;
  d["keys"] = r.keys;
  d["sequence"] = r.sequence;
  d["received_at_ns"] = r.received_at_ns;
  d["received_at"] = r.received_at_ns * 1e-9;
  d["valid"] = r.valid;
  d["reason"] = r.reason;
  return d;
}
py::dict receipt_dict(const Receipt &r) {
  py::dict d;
  d["accepted"] = r.accepted;
  d["permission_revoked"] = r.permission_revoked;
  d["native_called"] = r.native_called;
  d["finished_after_deadline"] = r.finished_after_deadline;
  d["sequence"] = r.sequence;
  d["elapsed_ns"] = r.elapsed_ns;
  d["build_ns"] = r.build_ns;
  d["crc_ns"] = r.crc_ns;
  d["write_ns"] = r.write_ns;
  d["crc"] = r.crc;
  d["reason"] = r.reason;
  return d;
}
py::dict command_dict(const Command &c) {
  py::dict d;
  d["q"] = c.q;
  d["dq"] = c.dq;
  d["kp"] = c.kp;
  d["kd"] = c.kd;
  d["tau"] = c.tau;
  d["mode"] = c.mode;
  d["mode_machine"] = c.mode_machine;
  d["mode_pr"] = c.mode_pr;
  d["crc"] = c.crc;
  d["crc_ok"] = c.crc_ok;
  d["sequence"] = c.sequence;
  d["received_at_ns"] = c.received_at_ns;
  d["received_at"] = c.received_at_ns * 1e-9;
  return d;
}
py::dict qos_dict(const QosInfo &q) {
  py::dict d;
  d["reliability"] = q.reliability;
  d["max_blocking_ns"] = q.max_blocking_ns;
  d["history_depth"] = q.history_depth;
  d["max_samples"] = q.max_samples;
  d["max_instances"] = q.max_instances;
  d["max_samples_per_instance"] = q.max_samples_per_instance;
  d["lifespan_ns"] = q.lifespan_ns;
  d["volatile"] = q.volatile_durability;
  return d;
}
py::dict switch_dict(const SwitchResult &r) {
  py::dict d;
  d["code"] = r.code;
  d["form"] = r.form;
  d["motion"] = r.form;
  d["name"] = r.name;
  d["released"] = r.released;
  d["conflict"] = r.conflict;
  return d;
}
template <class T, size_t N>
void optional_array(py::dict d, const char *key, std::array<T, N> &a,
                    bool allow29 = false) {
  if (!d.contains(key))
    return;
  auto v = d[key].cast<std::vector<T>>();
  if (v.size() != N && !(allow29 && v.size() == 29))
    throw py::value_error(std::string(key) + ": invalid dimensions");
  std::copy(v.begin(), v.end(), a.begin());
}
State parse_state(py::dict d) {
  State s;
  s.quaternion = {1, 0, 0, 0};
  s.mode_machine = static_cast<uint8_t>(
      d.contains("mode_machine") ? d["mode_machine"].cast<int>() : 5);
  s.mode_pr = static_cast<uint8_t>(
      d.contains("mode_pr") ? d["mode_pr"].cast<int>() : 0);
  s.tick = d.contains("tick") ? d["tick"].cast<uint32_t>() : 0;
  optional_array(d, "q", s.q, true);
  optional_array(d, "dq", s.dq, true);
  optional_array(d, "tau_est", s.tau_est, true);
  optional_array(d, "voltage", s.voltage, true);
  optional_array(d, "motor_status", s.motor_status, true);
  optional_array(d, "motor_mode", s.motor_mode, true);
  optional_array(d, "quaternion", s.quaternion);
  optional_array(d, "gyroscope", s.gyroscope);
  optional_array(d, "accelerometer", s.accelerometer);
  optional_array(d, "rpy", s.rpy);
  if (d.contains("temperature")) {
    auto t = d["temperature"].cast<std::vector<std::array<int16_t, 2>>>();
    if (t.size() != 29 && t.size() != 35)
      throw py::value_error("temperature: 29 or 35 pairs required");
    std::copy(t.begin(), t.end(), s.temperature.begin());
  }
  return s;
}
Config config(std::string nic, uint32_t domain, std::string cmd,
              std::string state, std::string remote, bool isolated,
              double age) {
  return Config(std::move(nic), domain, std::move(cmd), std::move(state),
                std::move(remote), isolated, age);
}
} // namespace
PYBIND11_MODULE(falcon_sdk2_native, m) {
  m.doc() = "Pinned official SDK2 G1 HG: atomic snapshots and one-shot native "
            "writes. Import and constructors do not open DDS.";
  m.attr("sdk_commit") = "b7fec6020eb93d4c059a6edf19905e12a75a8d3d";
  m.attr("sdk_version") = "2.0.0";
  m.attr("native_lowcmd_size") = sizeof(LowCmd);
  m.attr("native_lowstate_size") = sizeof(LowState);
  m.def("monotonic_ns", &monotonic_ns);
  m.def("build_info", [] {
    py::dict d;
    d["sdk_commit"] = "b7fec6020eb93d4c059a6edf19905e12a75a8d3d";
    d["sdk_version"] = "2.0.0";
    d["backend"] = "official C++ SDK2";
    d["qos_profile"] = "Reliable(max_blocking_time=0),Volatile,KeepLast(1),"
                       "ResourceLimits(1,1,1),Lifespan(20ms)";
    d["background_command_writer"] = false;
    d["lowcmd_size"] = sizeof(LowCmd);
    d["lowstate_size"] = sizeof(LowState);
    return d;
  });
  m.def(
      "command_layout_bytes",
      [](const std::vector<float> &q, const std::vector<float> &dq,
         const std::vector<float> &kp, const std::vector<float> &kd,
         const std::vector<float> &tau, int machine, int pr) {
        for (const auto *v : {&q, &dq, &kp, &kd, &tau})
          if (v->size() != 29 ||
              !std::all_of(v->begin(), v->end(),
                           [](float f) { return std::isfinite(f); }))
            throw py::value_error("29 finite motor values required");
        if (machine < 0 || machine > 255 || pr != 0)
          throw py::value_error("invalid HG modes");
        LowCmd c{};
        c.mode_machine() = machine;
        c.mode_pr() = pr;
        for (size_t i = 0; i < 29; ++i) {
          auto &m = c.motor_cmd()[i];
          m.mode() = 1;
          m.q() = q[i];
          m.dq() = dq[i];
          m.kp() = kp[i];
          m.kd() = kd[i];
          m.tau() = tau[i];
        }
        c.crc() = command_crc(c);
        return py::bytes(reinterpret_cast<const char *>(&c), sizeof(c));
      },
      py::arg("q"), py::arg("dq"), py::arg("kp"), py::arg("kd"), py::arg("tau"),
      py::arg("mode_machine"), py::arg("mode_pr") = 0);

  py::class_<BoundTransport>(m, "Transport")
      .def(py::init([](std::string n, uint32_t d, std::string c, std::string s,
                       std::string r, bool i, double a, py::object permit) {
             return std::make_unique<BoundTransport>(
                 config(n, d, c, s, r, i, a), std::move(permit));
           }),
           py::arg("nic"), py::arg("domain") = 177,
           py::arg("command_topic") = "rt/falcon_round2/lowcmd",
           py::arg("state_topic") = "rt/falcon_round2/lowstate",
           py::arg("remote_topic") = "rt/falcon_round2/wirelesscontroller",
           py::arg("isolated") = true, py::arg("max_state_age_ms") = 60,
           py::arg("permit") = py::none())
      .def("open",
           [](BoundTransport &t) {
             t.gate("connect");
             py::gil_scoped_release release;
             t.native.open();
           })
      .def("close",
           [](BoundTransport &t) {
             py::gil_scoped_release release;
             t.native.close();
           })
      .def(
          "wait_ready",
          [](BoundTransport &t, double timeout) {
            t.gate("connect");
            py::gil_scoped_release release;
            return t.native.wait_ready(timeout);
          },
          py::arg("timeout_s") = 2.)
      .def("enable_send",
           [](BoundTransport &t) {
             t.gate("motion");
             py::gil_scoped_release release;
             return t.native.enable_send();
           })
      .def(
          "revoke",
          [](BoundTransport &t, const std::string &reason) {
            py::gil_scoped_release release;
            t.native.revoke(reason);
          },
          py::arg("reason") = "revoked")
      .def("matched",
           [](BoundTransport &t) {
             py::gil_scoped_release release;
             return t.native.matched();
           })
      .def("state_snapshot",
           [](BoundTransport &t) {
             State s;
             {
               py::gil_scoped_release release;
               s = t.native.state_snapshot();
             }
             return state_dict(s);
           })
      .def("remote_snapshot",
           [](BoundTransport &t) {
             Remote r;
             {
               py::gil_scoped_release release;
               r = t.native.remote_snapshot();
             }
             return remote_dict(r);
           })
      .def("qos_info",
           [](BoundTransport &t) {
             QosInfo q;
             {
               py::gil_scoped_release release;
               q = t.native.qos_info();
             }
             return qos_dict(q);
           })
      .def(
          "send",
          [](BoundTransport &t, const std::vector<float> &q,
             const std::vector<float> &dq, const std::vector<float> &kp,
             const std::vector<float> &kd, const std::vector<float> &tau,
             int machine, int pr, int64_t deadline, uint64_t source) {
            t.gate("motion");
            Receipt r;
            {
              py::gil_scoped_release release;
              r = t.native.send(q, dq, kp, kd, tau, machine, pr, deadline,
                                source);
            }
            return receipt_dict(r);
          },
          py::arg("q"), py::arg("dq"), py::arg("kp"), py::arg("kd"),
          py::arg("tau"), py::arg("mode_machine"), py::arg("mode_pr"),
          py::arg("deadline_ns"), py::arg("source_sequence"));
  py::class_<TestPeer>(m, "TestPeer")
      .def(py::init([](std::string n, uint32_t d, std::string c, std::string s,
                       std::string r, bool i) {
             return std::make_unique<TestPeer>(config(n, d, c, s, r, i, 60));
           }),
           py::arg("nic") = "lo", py::arg("domain") = 177,
           py::arg("command_topic") = "rt/falcon_round2/lowcmd",
           py::arg("state_topic") = "rt/falcon_round2/lowstate",
           py::arg("remote_topic") = "rt/falcon_round2/wirelesscontroller",
           py::arg("isolated") = true)
      .def("open", &TestPeer::open, py::call_guard<py::gil_scoped_release>())
      .def("close", &TestPeer::close, py::call_guard<py::gil_scoped_release>())
      .def("wait_ready", &TestPeer::wait_ready, py::arg("timeout_s") = 2.,
           py::call_guard<py::gil_scoped_release>())
      .def(
          "publish_state",
          [](TestPeer &t, py::dict d, bool corrupt) {
            auto s = parse_state(d);
            py::gil_scoped_release release;
            return t.publish_state(s, corrupt);
          },
          py::arg("state"), py::arg("corrupt_crc") = false)
      .def(
          "publish_remote",
          [](TestPeer &t, py::dict d) {
            Remote r;
            optional_array(d, "axes", r.axes);
            r.keys = d.contains("keys") ? d["keys"].cast<uint16_t>() : 0;
            py::gil_scoped_release release;
            return t.publish_remote(r);
          },
          py::arg("remote"))
      .def("command_snapshot", [](TestPeer &t) {
        Command c;
        {
          py::gil_scoped_release release;
          c = t.command_snapshot();
        }
        return command_dict(c);
      });
  py::class_<BoundSwitcher>(m, "MotionSwitcher")
      .def(py::init<std::string, uint32_t, double, py::object>(),
           py::arg("nic"), py::arg("domain") = 0, py::arg("timeout_s") = 1.,
           py::arg("permit") = py::none())
      .def("open",
           [](BoundSwitcher &s) {
             s.gate("connect");
             py::gil_scoped_release release;
             s.native.open();
           })
      .def("close",
           [](BoundSwitcher &s) {
             py::gil_scoped_release release;
             s.native.close();
           })
      .def("query",
           [](BoundSwitcher &s) {
             s.gate("readonly");
             SwitchResult r;
             {
               py::gil_scoped_release release;
               r = s.native.query();
             }
             return switch_dict(r);
           })
      .def(
          "release_authorized",
          [](BoundSwitcher &s, const std::string &token) {
            s.gate("release");
            SwitchResult r;
            {
              py::gil_scoped_release release;
              r = s.native.release_authorized(token);
            }
            return switch_dict(r);
          },
          py::arg("authorization_token") = "");
}
