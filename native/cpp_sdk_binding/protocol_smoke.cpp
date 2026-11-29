// Real official SDK types and DDS execution, always domain177/loopback/test
// topics. This binary also permits a real ELF x86_64 cross-build/QEMU check
// without a mismatched Python ABI. It cannot construct standard robot
// communication.
#include "transport.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace falcon;
void check(bool condition, const char *why) {
  if (!condition)
    throw std::runtime_error(why);
}
int main() {
  try {
    Config c("lo", 177, "rt/falcon_round2/lowcmd", "rt/falcon_round2/lowstate",
             "rt/falcon_round2/wirelesscontroller", true, 60);
    Transport t(c);
    TestPeer p(c);
    t.open();
    p.open();
    check(t.wait_ready(2), "command match");
    check(p.wait_ready(2), "feedback match");
    State s;
    s.tick = 1;
    s.mode_machine = 5;
    s.quaternion = {1, 0, 0, 0};
    for (size_t i = 0; i < 35; ++i) {
      s.q[i] = i * .01f;
      s.dq[i] = -static_cast<float>(i) * .02f;
      s.tau_est[i] = i * .03f;
    }
    check(p.publish_state(s, false), "native state Write");
    State received;
    auto until = monotonic_ns() + 2000000000;
    do {
      received = t.state_snapshot();
      if (received.sequence)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (monotonic_ns() < until);
    check(received.valid && received.crc_ok && received.tick == 1,
          "HG atomic CRC state");
    for (size_t i = 0; i < 35; ++i)
      check(received.q[i] == s.q[i] && received.dq[i] == s.dq[i] &&
                received.tau_est[i] == s.tau_est[i],
            "35 distinct slot mapping");
    check(t.enable_send(), "enable after current state");
    std::vector<float> q(29), dq(29), kp(29), kd(29), tau(29);
    for (size_t i = 0; i < 29; ++i) {
      q[i] = i * .01f;
      dq[i] = i * .02f;
      kp[i] = 40 + i;
      kd[i] = 1 + i * .01f;
      tau[i] = i * .03f;
    }
    auto receipt = t.send(q, dq, kp, kd, tau, 5, 0, monotonic_ns() + 20000000,
                          received.sequence);
    check(receipt.accepted && receipt.native_called,
          "SDK actual local Write acceptance");
    Command cmd;
    until = monotonic_ns() + 2000000000;
    do {
      cmd = p.command_snapshot();
      if (cmd.sequence)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (monotonic_ns() < until);
    check(cmd.crc_ok && cmd.crc == receipt.crc && cmd.mode_machine == 5 &&
              cmd.mode_pr == 0,
          "received HG command and CRC");
    for (size_t i = 0; i < 29; ++i)
      check(cmd.mode[i] == 1 && cmd.q[i] == q[i] && cmd.kp[i] == kp[i],
            "29 active motor mapping");
    for (size_t i = 29; i < 35; ++i)
      check(cmd.mode[i] == 0 && cmd.q[i] == 0 && cmd.kp[i] == 0 &&
                cmd.kd[i] == 0 && cmd.tau[i] == 0 && cmd.dq[i] == 0,
            "6 inactive spare slots");
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    check(p.command_snapshot().sequence == 1, "no background resend");
    t.revoke("test");
    check(!t.send(q, dq, kp, kd, tau, 5, 0, monotonic_ns() + 20000000,
                  received.sequence)
               .native_called,
          "revoked path no write");
    t.close();
    t.close();
    p.close();
    p.close();
    std::cout << "{\"native_protocol_smoke\":\"PASS\",\"sdk_commit\":"
                 "\"b7fec6020eb93d4c059a6edf19905e12a75a8d3d\",\"lowcmd_size\":"
              << sizeof(LowCmd) << ",\"lowstate_size\":" << sizeof(LowState)
              << ",\"received_command_count\":1,\"isolated_domain\":177}"
              << std::endl;
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "native_protocol_smoke FAIL: " << e.what() << std::endl;
    return 1;
  }
}
