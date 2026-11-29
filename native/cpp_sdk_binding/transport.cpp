#include "transport.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <thread>
#include <time.h>
#include <type_traits>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
namespace falcon {
namespace uc = unitree::common;
template <class T> int current_matches(const uc::DdsTopicChannelPtr<T> &c) {
  auto native = c->GetWriter()->GetNative();
  return native.publication_matched_status().current_count();
}
int64_t monotonic_ns() {
  timespec t{};
  if (clock_gettime(CLOCK_MONOTONIC, &t))
    throw std::runtime_error("CLOCK_MONOTONIC failed");
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
// Official G1 HG example CRC over the native generated HG layout, excluding
// CRC. memcpy avoids strict-aliasing UB. The pinned generated layout is checked
// below.
template <class T> uint32_t crc_of(const T &value) {
  static_assert(sizeof(T) % 4 == 0, "HG alignment");
  std::array<uint32_t, sizeof(T) / 4> words{};
  std::memcpy(words.data(), &value, sizeof(T));
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < words.size() - 1; ++i) {
    uint32_t bit = 0x80000000u;
    for (int j = 0; j < 32; ++j) {
      bool high = (crc & 0x80000000u) != 0;
      crc <<= 1;
      if (high)
        crc ^= 0x04c11db7u;
      if (words[i] & bit)
        crc ^= 0x04c11db7u;
      bit >>= 1;
    }
  }
  return crc;
}
static_assert(sizeof(LowCmd) == 1004, "Pinned HG LowCmd ABI mismatch");
static_assert(sizeof(LowState) == 2092, "Pinned HG LowState ABI mismatch");
uint32_t command_crc(const LowCmd &v) { return crc_of(v); }
uint32_t state_crc(const LowState &v) { return crc_of(v); }
Config::Config(std::string n, uint32_t d, std::string c, std::string s,
               std::string r, bool i, double age)
    : nic(std::move(n)), command_topic(std::move(c)), state_topic(std::move(s)),
      remote_topic(std::move(r)), domain(d), isolated(i) {
  if (!std::isfinite(age) || age <= 0 || age > 60)
    throw std::invalid_argument("max_state_age_ms must be in (0,60]");
  max_age_ns = static_cast<int64_t>(age * 1000000);
  if (nic.empty() ||
      nic.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWX"
                            "YZ0123456789_.:-") != std::string::npos)
    throw std::invalid_argument("invalid NIC");
  if (isolated) {
    if (domain != 177 || nic != "lo" ||
        command_topic != "rt/falcon_round2/lowcmd" ||
        state_topic != "rt/falcon_round2/lowstate" ||
        remote_topic != "rt/falcon_round2/wirelesscontroller")
      throw std::invalid_argument(
          "isolated native transport requires domain177/lo/fixed test topics");
  } else if (domain != 0 || nic == "lo" || nic == "lo0" ||
             command_topic != "rt/lowcmd" || state_topic != "rt/lowstate" ||
             remote_topic != "rt/wirelesscontroller")
    throw std::invalid_argument(
        "real native configuration must use audited domain0/standard "
        "topics/explicit physical NIC");
}
std::string Config::xml() const {
  std::string x = "<CycloneDDS><Domain "
                  "Id=\"any\"><General><Interfaces><NetworkInterface name=\"" +
                  nic + "\" multicast=\"" + (isolated ? "false" : "true") +
                  "\"/></Interfaces><AllowMulticast>" +
                  (isolated ? "false" : "true") + "</AllowMulticast></General>";
  if (isolated)
    x += "<Discovery><Peers><Peer "
         "Address=\"127.0.0.1\"/></Peers><ParticipantIndex>auto</"
         "ParticipantIndex><MaxAutoParticipantIndex>32</"
         "MaxAutoParticipantIndex></Discovery>";
  return x + "</Domain></CycloneDDS>";
}
Endpoints::Endpoints(Config c) : config_(std::move(c)) {}
Endpoints::~Endpoints() { close_base(); }
void Endpoints::open_base() {
  participant_ = std::make_shared<uc::DdsParticipant>(
      config_.domain, uc::DdsParticipantQos(), config_.xml());
  publisher_ =
      std::make_shared<uc::DdsPublisher>(participant_, uc::DdsPublisherQos());
  subscriber_ =
      std::make_shared<uc::DdsSubscriber>(participant_, uc::DdsSubscriberQos());
}
void Endpoints::close_base() {
  subscriber_.reset();
  publisher_.reset();
  participant_.reset();
}
Transport::Transport(Config c) : Endpoints(std::move(c)) {}
Transport::~Transport() {
  try {
    close();
  } catch (...) {
  }
}
void Transport::open() {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (closed_)
    throw std::runtime_error("native object is permanently closed");
  if (opened_)
    return;
  try {
    open_base();
    command_ = writer<LowCmd>(config_.command_topic);
    states_ = reader<LowState>(config_.state_topic, [this](const void *p) {
      on_state(*static_cast<const LowState *>(p));
    });
    remotes_ = reader<Wireless>(config_.remote_topic, [this](const void *p) {
      on_remote(*static_cast<const Wireless *>(p));
    });
    opened_ = true;
  } catch (...) {
    closed_ = true;
    enabled_ = false;
    revoked_ = true;
    remotes_.reset();
    states_.reset();
    command_.reset();
    close_base();
    throw;
  }
}
void Transport::close() {
  revoke("close");
  std::lock_guard<std::mutex> l(lifecycle_);
  if (closed_)
    return;
  closed_ = true;
  enabled_ = false;
  revoked_ = true;
  opened_ = false;
  remotes_.reset();
  states_.reset();
  command_.reset();
  close_base();
  std::lock_guard<std::mutex> s(state_mutex_);
  state_.valid = false;
  state_.reason = "native transport closed";
  remote_.valid = false;
  remote_.reason = "native transport closed";
}
void Transport::on_state(const LowState &m) {
  State s;
  s.received_at_ns = monotonic_ns();
  s.tick = m.tick();
  s.mode_machine = m.mode_machine();
  s.mode_pr = m.mode_pr();
  s.crc = m.crc();
  s.crc_ok = m.crc() == state_crc(m);
  s.valid = s.crc_ok;
  s.reason = s.crc_ok ? "" : "HG CRC mismatch";
  s.quaternion = m.imu_state().quaternion();
  s.gyroscope = m.imu_state().gyroscope();
  s.accelerometer = m.imu_state().accelerometer();
  s.rpy = m.imu_state().rpy();
  auto finite = [&](const auto &a) {
    return std::all_of(a.begin(), a.end(),
                       [](float v) { return std::isfinite(v); });
  };
  for (size_t i = 0; i < 35; ++i) {
    const auto &v = m.motor_state()[i];
    s.q[i] = v.q();
    s.dq[i] = v.dq();
    s.tau_est[i] = v.tau_est();
    s.motor_status[i] = v.motorstate();
    s.temperature[i] = v.temperature();
    s.voltage[i] = v.vol();
    s.motor_mode[i] = v.mode();
  }
  if (!finite(s.q) || !finite(s.dq) || !finite(s.tau_est) ||
      !finite(s.quaternion) || !finite(s.gyroscope) ||
      !finite(s.accelerometer) || !finite(s.rpy)) {
    s.valid = false;
    s.reason = "nonfinite HG state";
  }
  double norm = 0;
  for (auto q : s.quaternion)
    norm += q * q;
  if (std::abs(std::sqrt(norm) - 1.0) > 0.01) {
    s.valid = false;
    s.reason = "invalid HG quaternion";
  }
  if (s.mode_pr != 0) {
    s.valid = false;
    s.reason = "unexpected HG mode_pr";
  }
  for (size_t i = 0; i < 29; ++i)
    if (s.motor_status[i] != 0) {
      s.valid = false;
      s.reason = "HG motor health fault";
    }
  std::lock_guard<std::mutex> l(state_mutex_);
  s.sequence = state_.sequence + 1;
  if (s.valid && has_tick_) {
    uint32_t delta = s.tick - last_tick_;
    if (delta >= 0x80000000u) {
      s.valid = false;
      s.reason = "out-of-order source tick";
    } else if (delta > 0) {
      last_tick_ = s.tick;
      source_progress_ns_ = s.received_at_ns;
    }
  }
  if (s.valid && !has_tick_) {
    last_tick_ = s.tick;
    has_tick_ = true;
    source_progress_ns_ = s.received_at_ns;
  }
  if (s.valid && s.received_at_ns - source_progress_ns_ > config_.max_age_ns) {
    s.valid = false;
    s.reason = "source tick progress stale";
  }
  s.source_progress_at_ns = source_progress_ns_;
  marks_[s.sequence % marks_.size()] = {s.sequence, s.received_at_ns,
                                        s.mode_machine, s.valid};
  state_ = s;
  if (!s.valid && enabled_) {
    enabled_ = false;
    revoked_ = true;
  }
}
void Transport::on_remote(const Wireless &m) {
  Remote r;
  r.received_at_ns = monotonic_ns();
  r.axes = {m.lx(), m.ly(), m.rx(), m.ry()};
  r.keys = m.keys();
  r.valid = std::all_of(r.axes.begin(), r.axes.end(), [](float f) {
    return std::isfinite(f) && std::abs(f) <= 1;
  });
  r.reason = r.valid ? "" : "invalid remote axes";
  std::lock_guard<std::mutex> l(state_mutex_);
  r.sequence = remote_.sequence + 1;
  remote_ = r;
  if (!r.valid && enabled_) {
    enabled_ = false;
    revoked_ = true;
  }
}
State Transport::state_snapshot() const {
  std::lock_guard<std::mutex> l(state_mutex_);
  return state_;
}
Remote Transport::remote_snapshot() const {
  std::lock_guard<std::mutex> l(state_mutex_);
  return remote_;
}
int Transport::matched() const {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (!opened_ || closed_ || !command_)
    return 0;
  return current_matches(command_);
}
bool Transport::wait_ready(double timeout) {
  if (!std::isfinite(timeout) || timeout < 0 || timeout > 30)
    throw std::invalid_argument("invalid wait timeout");
  auto end = monotonic_ns() + static_cast<int64_t>(timeout * 1e9);
  while (true) {
    {
      std::lock_guard<std::mutex> l(lifecycle_);
      if (!opened_ || closed_ || revoked_)
        return false;
      if (current_matches(command_) > 0) {
        ready_ = true;
        return true;
      }
    }
    if (monotonic_ns() >= end) {
      revoke("startup match timeout");
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
bool Transport::enable_send() {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (!opened_ || closed_ || revoked_ || !ready_ ||
      current_matches(command_) == 0)
    return false;
  std::lock_guard<std::mutex> s(state_mutex_);
  auto age = monotonic_ns() - state_.received_at_ns;
  if (!state_.valid || age < 0 || age > config_.max_age_ns)
    return false;
  enabled_ = true;
  return true;
}
void Transport::revoke(const std::string &) {
  // Never wait behind a possibly blocked Write. Already-entered writes cannot
  // be recalled.
  enabled_.store(false, std::memory_order_release);
  revoked_.store(true, std::memory_order_release);
}
Receipt Transport::send(const std::vector<float> &q,
                        const std::vector<float> &dq,
                        const std::vector<float> &kp,
                        const std::vector<float> &kd,
                        const std::vector<float> &tau, int machine, int pr,
                        int64_t deadline, uint64_t source) {
  Receipt r;
  auto start = monotonic_ns();
  std::lock_guard<std::mutex> l(lifecycle_);
  auto fail = [&](const std::string &why) {
    enabled_ = false;
    revoked_ = true;
    r.reason = why;
    r.elapsed_ns = monotonic_ns() - start;
    r.finished_after_deadline = monotonic_ns() > deadline;
    r.permission_revoked = revoked_.load();
    return r;
  };
  if (!opened_ || closed_ || !enabled_ || revoked_)
    return fail("native permission is closed or revoked");
  if (machine < 0 || machine > 255 || pr != 0)
    return fail("invalid command mode");
  for (const auto *v : {&q, &dq, &kp, &kd, &tau})
    if (v->size() != 29 || !std::all_of(v->begin(), v->end(), [](float f) {
          return std::isfinite(f);
        }))
      return fail("29 finite motor-order values required");
  for (size_t i = 0; i < 29; ++i)
    if (kp[i] < 0 || kd[i] < 0 || kp[i] > 1000 || kd[i] > 100 ||
        std::abs(q[i]) > 20 || std::abs(dq[i]) > 100 || std::abs(tau[i]) > 300)
      return fail("native structural command bounds");
  LowCmd msg{};
  msg.mode_machine() = static_cast<uint8_t>(machine);
  msg.mode_pr() = 0;
  for (size_t i = 0; i < 29; ++i) {
    auto &m = msg.motor_cmd()[i];
    m.mode() = 1;
    m.q() = q[i];
    m.dq() = dq[i];
    m.kp() = kp[i];
    m.kd() = kd[i];
    m.tau() = tau[i];
  }
  r.build_ns = monotonic_ns() - start;
  auto cstart = monotonic_ns();
  msg.crc() = command_crc(msg);
  r.crc = msg.crc();
  r.crc_ns = monotonic_ns() - cstart;
  try {
    if (current_matches(command_) == 0)
      return fail(
          "DDS command receiver unmatched; reconnect requires new object");
    {
      std::lock_guard<std::mutex> s(state_mutex_);
      auto now = monotonic_ns();
      const auto &m = marks_[source % marks_.size()];
      if (!state_.valid || m.sequence != source || !m.valid || now < m.time ||
          now - m.time > config_.max_age_ns || now < state_.received_at_ns ||
          now - state_.received_at_ns > config_.max_age_ns)
        return fail("source or latest state invalid/stale");
      if (now < source_progress_ns_ ||
          now - source_progress_ns_ > config_.max_age_ns)
        return fail("source tick progress stale");
      if (m.machine != machine || state_.mode_machine != machine)
        return fail("mode_machine changed");
      if (deadline <= now || deadline - now > 20000000)
        return fail("command deadline expired or exceeds 20ms");
      if (!enabled_ || revoked_)
        return fail("permission revoked before native write");
    }
    // No cached motion target, retry, background writer or WaitReader polling.
    // This bool is the official SDK's local DDS acceptance, never robot
    // execution.
    auto wstart = monotonic_ns();
    r.native_called = true;
    r.accepted = command_->GetWriter()->Write(msg, 0);
    r.write_ns = monotonic_ns() - wstart;
    if (!r.accepted)
      return fail("official SDK Write returned false");
    r.sequence = source;
    r.reason = "SDK locally accepted";
  } catch (const std::exception &e) {
    return fail(std::string("native write exception: ") + e.what());
  } catch (...) {
    return fail("unknown native write exception");
  }
  r.elapsed_ns = monotonic_ns() - start;
  r.finished_after_deadline = monotonic_ns() > deadline;
  // Preserve an accepted-but-late receipt; the Engine rolls back without hiding
  // acceptance.
  if (r.finished_after_deadline) {
    enabled_ = false;
    revoked_ = true;
    r.reason = "SDK accepted after deadline; permission revoked";
  }
  r.permission_revoked = revoked_.load();
  if (r.permission_revoked && !r.finished_after_deadline)
    r.reason = "SDK locally accepted while permission was revoked";
  return r;
}
QosInfo Transport::qos_info() const {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (!command_)
    throw std::runtime_error("transport not open");
  auto q = command_->GetWriter()->GetNative().qos();
  QosInfo i;
  auto rel = q.policy<dds::core::policy::Reliability>();
  i.reliability = static_cast<int>(rel.kind());
  i.max_blocking_ns = rel.max_blocking_time().sec() * 1000000000LL +
                      rel.max_blocking_time().nanosec();
  i.history_depth = q.policy<dds::core::policy::History>().depth();
  auto limits = q.policy<dds::core::policy::ResourceLimits>();
  i.max_samples = limits.max_samples();
  i.max_instances = limits.max_instances();
  i.max_samples_per_instance = limits.max_samples_per_instance();
  auto life = q.policy<dds::core::policy::Lifespan>().duration();
  i.lifespan_ns = life.sec() * 1000000000LL + life.nanosec();
  i.volatile_durability = q.policy<dds::core::policy::Durability>().kind() ==
                          dds::core::policy::DurabilityKind::VOLATILE;
  return i;
}
TestPeer::TestPeer(Config c) : Endpoints(std::move(c)) {
  if (!config_.isolated)
    throw std::invalid_argument("TestPeer cannot use real robot communication");
}
TestPeer::~TestPeer() {
  try {
    close();
  } catch (...) {
  }
}
void TestPeer::open() {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (closed_)
    throw std::runtime_error("peer permanently closed");
  if (opened_)
    return;
  try {
    open_base();
    states_ = writer<LowState>(config_.state_topic);
    remotes_ = writer<Wireless>(config_.remote_topic);
    commands_ = reader<LowCmd>(config_.command_topic, [this](const void *p) {
      const auto &m = *static_cast<const LowCmd *>(p);
      Command c;
      c.mode_machine = m.mode_machine();
      c.mode_pr = m.mode_pr();
      c.crc = m.crc();
      c.crc_ok = c.crc == command_crc(m);
      c.received_at_ns = monotonic_ns();
      for (size_t i = 0; i < 35; ++i) {
        const auto &v = m.motor_cmd()[i];
        c.q[i] = v.q();
        c.dq[i] = v.dq();
        c.kp[i] = v.kp();
        c.kd[i] = v.kd();
        c.tau[i] = v.tau();
        c.mode[i] = v.mode();
      }
      std::lock_guard<std::mutex> s(command_mutex_);
      c.sequence = latest_.sequence + 1;
      latest_ = c;
    });
    opened_ = true;
  } catch (...) {
    closed_ = true;
    commands_.reset();
    remotes_.reset();
    states_.reset();
    close_base();
    throw;
  }
}
void TestPeer::close() {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (closed_)
    return;
  closed_ = true;
  opened_ = false;
  commands_.reset();
  remotes_.reset();
  states_.reset();
  close_base();
}
bool TestPeer::publish_state(const State &s, bool corrupt) {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (!opened_ || closed_)
    return false;
  LowState m{};
  m.mode_pr() = s.mode_pr;
  m.mode_machine() = s.mode_machine;
  m.tick() = s.tick;
  m.imu_state().quaternion() = s.quaternion;
  m.imu_state().gyroscope() = s.gyroscope;
  m.imu_state().accelerometer() = s.accelerometer;
  m.imu_state().rpy() = s.rpy;
  for (size_t i = 0; i < 35; ++i) {
    auto &v = m.motor_state()[i];
    v.q() = s.q[i];
    v.dq() = s.dq[i];
    v.tau_est() = s.tau_est[i];
    v.motorstate() = s.motor_status[i];
    v.temperature() = s.temperature[i];
    v.vol() = s.voltage[i];
    v.mode() = s.motor_mode[i];
  }
  m.crc() = state_crc(m) ^ (corrupt ? 1 : 0);
  return states_->GetWriter()->Write(m, 0);
}
bool TestPeer::publish_remote(const Remote &r) {
  std::lock_guard<std::mutex> l(lifecycle_);
  if (!opened_ || closed_)
    return false;
  Wireless w;
  w.lx() = r.axes[0];
  w.ly() = r.axes[1];
  w.rx() = r.axes[2];
  w.ry() = r.axes[3];
  w.keys() = r.keys;
  return remotes_->GetWriter()->Write(w, 0);
}
Command TestPeer::command_snapshot() const {
  std::lock_guard<std::mutex> l(command_mutex_);
  return latest_;
}
bool TestPeer::wait_ready(double timeout) {
  if (!std::isfinite(timeout) || timeout < 0 || timeout > 30)
    throw std::invalid_argument("invalid wait timeout");
  auto end = monotonic_ns() + static_cast<int64_t>(timeout * 1e9);
  while (true) {
    {
      std::lock_guard<std::mutex> l(lifecycle_);
      if (!opened_ || closed_)
        return false;
      if (current_matches(states_) > 0 && current_matches(remotes_) > 0)
        return true;
    }
    if (monotonic_ns() >= end)
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
struct MotionSwitcher::Impl {
  std::string nic;
  uint32_t domain;
  double timeout;
  std::mutex mutex;
  bool closed = false;
  std::shared_ptr<unitree::robot::b2::MotionSwitcherClient> client;
};
namespace {
std::mutex switch_factory_mutex;
std::string switch_factory_nic;
uint32_t switch_factory_domain = 0;
} // namespace
MotionSwitcher::MotionSwitcher(std::string nic, uint32_t domain, double timeout)
    : impl_(new Impl) {
  if (nic.empty() || nic == "lo" || nic == "lo0" || domain != 0 ||
      !std::isfinite(timeout) || timeout <= 0 || timeout > 10)
    throw std::invalid_argument(
        "MotionSwitcher is only for admitted real domain0 with explicit "
        "physical NIC and bounded timeout");
  impl_->nic = std::move(nic);
  impl_->domain = domain;
  impl_->timeout = timeout;
}
MotionSwitcher::~MotionSwitcher() {
  try {
    close();
  } catch (...) {
  }
}
void MotionSwitcher::open() {
  std::lock_guard<std::mutex> l(impl_->mutex);
  if (impl_->closed)
    throw std::runtime_error("motion switcher permanently closed");
  if (impl_->client)
    return;
  std::lock_guard<std::mutex> global(switch_factory_mutex);
  if (!switch_factory_nic.empty() && (switch_factory_nic != impl_->nic ||
                                      switch_factory_domain != impl_->domain))
    throw std::runtime_error(
        "SDK MotionSwitcher factory already bound to another NIC/domain");
  unitree::robot::ChannelFactory::Instance()->Init(impl_->domain, impl_->nic);
  switch_factory_nic = impl_->nic;
  switch_factory_domain = impl_->domain;
  auto c = std::make_shared<unitree::robot::b2::MotionSwitcherClient>();
  c->SetTimeout(static_cast<float>(impl_->timeout));
  c->Init();
  impl_->client = std::move(c);
}
SwitchResult MotionSwitcher::query() {
  std::lock_guard<std::mutex> l(impl_->mutex);
  if (!impl_->client || impl_->closed)
    throw std::runtime_error("MotionSwitcher not open");
  SwitchResult r;
  r.code = impl_->client->CheckMode(r.form, r.name);
  r.conflict = r.code != 0 || !r.name.empty();
  return r;
}
SwitchResult
MotionSwitcher::release_authorized(const std::string &authorization_token) {
  std::lock_guard<std::mutex> l(impl_->mutex);
  if (authorization_token.empty())
    throw std::runtime_error(
        "explicit reviewed control-release authorization required");
  if (!impl_->client || impl_->closed)
    throw std::runtime_error("MotionSwitcher not open");
  SwitchResult r;
  r.code = impl_->client->ReleaseMode();
  if (r.code != 0)
    return r;
  r.code = impl_->client->CheckMode(r.form, r.name);
  r.conflict = r.code != 0 || !r.name.empty();
  r.released = !r.conflict;
  return r;
}
void MotionSwitcher::close() {
  std::lock_guard<std::mutex> l(impl_->mutex);
  if (impl_->closed)
    return;
  impl_->closed = true;
  impl_->client.reset(); /* SDK's singleton factory remains process scoped;
                            never Release another live client. */
}
} // namespace falcon
