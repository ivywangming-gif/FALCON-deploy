#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unitree/common/dds/dds_topic_channel.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <vector>

namespace falcon {
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using LowState = unitree_hg::msg::dds_::LowState_;
using Wireless = unitree_go::msg::dds_::WirelessController_;
int64_t monotonic_ns();
uint32_t command_crc(const LowCmd &);
uint32_t state_crc(const LowState &);
struct Config {
  std::string nic, command_topic, state_topic, remote_topic;
  uint32_t domain;
  bool isolated;
  int64_t max_age_ns;
  Config(std::string, uint32_t, std::string, std::string, std::string, bool,
         double);
  std::string xml() const;
};
struct State {
  std::array<float, 35> q{}, dq{}, tau_est{}, voltage{};
  std::array<uint32_t, 35> motor_status{};
  std::array<uint8_t, 35> motor_mode{};
  std::array<std::array<int16_t, 2>, 35> temperature{};
  std::array<float, 4> quaternion{};
  std::array<float, 3> gyroscope{}, accelerometer{}, rpy{};
  uint64_t sequence = 0;
  int64_t received_at_ns = 0, source_progress_at_ns = 0;
  uint32_t tick = 0, crc = 0;
  uint8_t mode_machine = 0, mode_pr = 0;
  bool valid = false, crc_ok = false;
  std::string reason = "first frame missing";
};
struct Remote {
  std::array<float, 4> axes{};
  uint16_t keys = 0;
  uint64_t sequence = 0;
  int64_t received_at_ns = 0;
  bool valid = false;
  std::string reason = "first remote missing";
};
struct Receipt {
  bool accepted = false, native_called = false, finished_after_deadline = false,
       permission_revoked = false;
  uint64_t sequence = 0;
  int64_t elapsed_ns = 0, build_ns = 0, crc_ns = 0, write_ns = 0;
  uint32_t crc = 0;
  std::string reason;
};
struct Command {
  std::array<float, 35> q{}, dq{}, kp{}, kd{}, tau{};
  std::array<uint8_t, 35> mode{};
  uint8_t mode_machine = 0, mode_pr = 0;
  uint32_t crc = 0;
  uint64_t sequence = 0;
  int64_t received_at_ns = 0;
  bool crc_ok = false;
};
struct QosInfo {
  int reliability = 0;
  int64_t max_blocking_ns = 0, lifespan_ns = 0;
  int history_depth = 0, max_samples = 0, max_instances = 0,
      max_samples_per_instance = 0;
  bool volatile_durability = false;
};
class Endpoints {
public:
  explicit Endpoints(Config);
  virtual ~Endpoints();

protected:
  Config config_;
  unitree::common::DdsParticipantPtr participant_;
  unitree::common::DdsPublisherPtr publisher_;
  unitree::common::DdsSubscriberPtr subscriber_;
  void open_base();
  void close_base();
  template <class T>
  unitree::common::DdsTopicChannelPtr<T> writer(const std::string &name) {
    auto c = std::make_shared<unitree::common::DdsTopicChannel<T>>();
    c->SetTopic(participant_, name, unitree::common::DdsTopicQos());
    unitree::common::DdsWriterQos q;
    q.SetPolicy(unitree::common::DdsQosReliabilityPolicy(1, 0));
    q.SetPolicy(unitree::common::DdsQosDurabilityPolicy(0));
    q.SetPolicy(unitree::common::DdsQosHistoryPolicy(0, 1));
    q.SetPolicy(unitree::common::DdsQosResourceLimitsPolicy(1, 1, 1));
    q.SetPolicy(unitree::common::DdsQosLifespanPolicy(20000000));
    c->SetWriter(publisher_, q);
    return c;
  }
  template <class T>
  unitree::common::DdsTopicChannelPtr<T>
  reader(const std::string &name, std::function<void(const void *)> callback) {
    auto c = std::make_shared<unitree::common::DdsTopicChannel<T>>();
    c->SetTopic(participant_, name, unitree::common::DdsTopicQos());
    unitree::common::DdsReaderQos q;
    q.SetPolicy(unitree::common::DdsQosReliabilityPolicy(1, 0));
    q.SetPolicy(unitree::common::DdsQosDurabilityPolicy(0));
    q.SetPolicy(unitree::common::DdsQosHistoryPolicy(0, 1));
    q.SetPolicy(unitree::common::DdsQosResourceLimitsPolicy(1, 1, 1));
    c->SetReader(subscriber_, q, unitree::common::DdsReaderCallback(callback),
                 0);
    return c;
  }
};
class Transport : public Endpoints {
public:
  explicit Transport(Config);
  ~Transport();
  void open();
  void close();
  State state_snapshot() const;
  Remote remote_snapshot() const;
  bool wait_ready(double timeout);
  bool enable_send();
  void revoke(const std::string &);
  Receipt send(const std::vector<float> &, const std::vector<float> &,
               const std::vector<float> &, const std::vector<float> &,
               const std::vector<float> &, int, int, int64_t, uint64_t);
  QosInfo qos_info() const;
  int matched() const;

private:
  struct Mark {
    uint64_t sequence = 0;
    int64_t time = 0;
    uint8_t machine = 0;
    bool valid = false;
  };
  mutable std::mutex lifecycle_, state_mutex_;
  std::atomic<bool> opened_{false}, closed_{false}, enabled_{false},
      revoked_{false};
  bool ready_ = false, has_tick_ = false;
  uint32_t last_tick_ = 0;
  int64_t source_progress_ns_ = 0;
  State state_;
  Remote remote_;
  std::array<Mark, 64> marks_{};
  unitree::common::DdsTopicChannelPtr<LowCmd> command_;
  unitree::common::DdsTopicChannelPtr<LowState> states_;
  unitree::common::DdsTopicChannelPtr<Wireless> remotes_;
  void on_state(const LowState &);
  void on_remote(const Wireless &);
};
class TestPeer : public Endpoints {
public:
  explicit TestPeer(Config);
  ~TestPeer();
  void open();
  void close();
  bool publish_state(const State &, bool corrupt_crc);
  bool publish_remote(const Remote &);
  Command command_snapshot() const;
  bool wait_ready(double);

private:
  std::mutex lifecycle_;
  mutable std::mutex command_mutex_;
  bool opened_ = false, closed_ = false;
  Command latest_;
  unitree::common::DdsTopicChannelPtr<LowState> states_;
  unitree::common::DdsTopicChannelPtr<Wireless> remotes_;
  unitree::common::DdsTopicChannelPtr<LowCmd> commands_;
};
struct SwitchResult {
  int code = -1;
  std::string form, name;
  bool released = false, conflict = true;
};
class MotionSwitcher {
public:
  MotionSwitcher(std::string nic, uint32_t domain, double timeout);
  ~MotionSwitcher();
  void open();
  SwitchResult query();
  SwitchResult release_authorized(const std::string &);
  void close();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace falcon
