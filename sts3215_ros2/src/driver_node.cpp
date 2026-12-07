// ROS 2 driver for a chain of STS3215 servos (for example an SO-101 arm).
//
// Topics
//   joint_states   (sensor_msgs/JointState)    out, positions in rad, every cycle
//   ~/state        (std_msgs/String)           out, driver state, latched
//   /diagnostics   (diagnostic_msgs/DiagnosticArray) out, 1 Hz
//   ~/command      (sensor_msgs/JointState)    in,  target positions in rad, used only in ACTIVE
//   ~/heartbeat    (std_msgs/Empty)            in,  must arrive within heartbeat_timeout_s in ACTIVE
// Services (std_srvs/Trigger): ~/start ~/stop ~/reset ~/estop
// With use_fake_bus: ~/fake/disconnect (std_srvs/SetBool) takes every fake servo offline.
//
// All bus access happens on the single-threaded executor, so timer, subscriptions
// and services never use the bus at the same time.
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "sts3215_ros2/conversions.hpp"
#include "sts_servo_sdk/fake_servo_bus.hpp"
#include "sts_servo_sdk/posix_serial.hpp"
#include "sts_servo_sdk/servo_bus.hpp"
#include "sts_servo_sdk/state_machine.hpp"

using namespace std::chrono_literals;
using sts::DriverEvent;
using sts::DriverState;
using sts::TorqueAction;

namespace sts3215_ros2 {

class DriverNode : public rclcpp::Node {
 public:
  DriverNode() : Node("sts3215_driver") {
    port_ = declare_parameter("port", std::string("/dev/ttyACM0"));
    baudrate_ = declare_parameter("baudrate", 1000000);
    const auto ids = declare_parameter("servo_ids", std::vector<int64_t>{1, 2, 3, 4, 5, 6});
    joint_names_ = declare_parameter("joint_names", std::vector<std::string>{});
    const double rate_hz = declare_parameter("rate_hz", 50.0);
    heartbeat_timeout_ = rclcpp::Duration::from_seconds(declare_parameter("heartbeat_timeout_s", 1.0));
    const bool use_fake = declare_parameter("use_fake_bus", false);
    comm_fail_threshold_ = declare_parameter("comm_fail_threshold", 3);
    min_ticks_ = declare_parameter("min_ticks", 0);
    max_ticks_ = declare_parameter("max_ticks", 4095);
    disable_torque_on_shutdown_ = declare_parameter("disable_torque_on_shutdown", true);
    sts::BusOptions bus_opt;
    bus_opt.reply_timeout = std::chrono::milliseconds(declare_parameter("reply_timeout_ms", 20));
    bus_opt.retries = declare_parameter("retries", 2);

    for (auto id : ids) {
      if (id < 0 || id > 253) throw std::invalid_argument("servo_ids must be 0..253");
      ids_.push_back(static_cast<uint8_t>(id));
    }
    if (joint_names_.empty())
      for (auto id : ids_) joint_names_.push_back("joint_" + std::to_string(id));
    if (joint_names_.size() != ids_.size())
      throw std::invalid_argument("joint_names and servo_ids must have the same length");
    for (std::size_t i = 0; i < ids_.size(); ++i) name_to_id_[joint_names_[i]] = ids_[i];

    if (use_fake) {
      auto fake = std::make_unique<sts::FakeServoBus>(std::set<uint8_t>(ids_.begin(), ids_.end()));
      fake_ = fake.get();
      stream_ = std::move(fake);
      RCLCPP_WARN(get_logger(), "use_fake_bus: talking to in-memory servos, not hardware");
    } else {
      stream_ = std::make_unique<sts::PosixSerial>(port_, static_cast<int>(baudrate_));
      RCLCPP_INFO(get_logger(), "opened %s at %ld baud", port_.c_str(), baudrate_);
    }
    bus_ = std::make_unique<sts::ServoBus>(*stream_, bus_opt);

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(1).transient_local());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "~/command", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_command(*m); });
    hb_sub_ = create_subscription<std_msgs::msg::Empty>(
        "~/heartbeat", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) { last_heartbeat_ = now(); });

    add_trigger("~/start", DriverEvent::Start);
    add_trigger("~/stop", DriverEvent::Stop);
    add_trigger("~/reset", DriverEvent::Reset);
    add_trigger("~/estop", DriverEvent::EStop);
    if (fake_) {
      fake_srv_ = create_service<std_srvs::srv::SetBool>(
          "~/fake/disconnect", [this](std_srvs::srv::SetBool::Request::SharedPtr req,
                                      std_srvs::srv::SetBool::Response::SharedPtr res) {
            for (auto id : ids_) fake_->set_offline(id, req->data);
            res->success = true;
            res->message = req->data ? "fake servos offline" : "fake servos online";
          });
    }

    last_heartbeat_ = now();
    publish_state();
    loop_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this] { loop(); });
    diag_timer_ = create_wall_timer(1s, [this] { publish_diagnostics(); });
  }

  ~DriverNode() override {
    if (disable_torque_on_shutdown_)
      for (auto id : ids_) bus_->set_torque(id, false);
  }

 private:
  void add_trigger(const std::string& name, DriverEvent event) {
    trigger_srvs_.push_back(create_service<std_srvs::srv::Trigger>(
        name, [this, event](std_srvs::srv::Trigger::Request::SharedPtr,
                            std_srvs::srv::Trigger::Response::SharedPtr res) {
          const auto r = dispatch(event);
          res->success = r.accepted;
          res->message = r.accepted ? std::string(sts::to_string(r.from)) + " -> " + sts::to_string(r.to)
                                    : std::string("ignored in ") + sts::to_string(r.from);
        }));
  }

  sts::TransitionResult dispatch(DriverEvent event) {
    const auto r = sm_.handle(event);
    if (!r.accepted) return r;
    RCLCPP_INFO(get_logger(), "%s: %s -> %s", sts::to_string(event), sts::to_string(r.from), sts::to_string(r.to));
    apply(r.action);
    pending_goals_.clear();
    if (r.to == DriverState::Active) last_heartbeat_ = now();
    publish_state();
    return r;
  }

  void apply(TorqueAction action) {
    switch (action) {
      case TorqueAction::None:
        break;
      case TorqueAction::Enable:
        // Hold the current pose first so enabling torque does not jump to a stale goal.
        for (auto id : ids_) {
          if (auto p = bus_->read_position(id)) bus_->set_goal_position(id, *p);
          if (!bus_->set_torque(id, true)) RCLCPP_ERROR(get_logger(), "torque on failed for id %d", id);
        }
        break;
      case TorqueAction::HoldPosition:
        // Keep torque as it is and pin the goal to the last position read, so the arm
        // stays where it is instead of falling (torque off) or finishing a stale motion.
        for (auto id : ids_)
          if (last_ticks_.count(id)) bus_->set_goal_position(id, last_ticks_[id]);
        break;
      case TorqueAction::Disable:
        for (auto id : ids_)
          if (!bus_->set_torque(id, false)) RCLCPP_ERROR(get_logger(), "torque off failed for id %d", id);
        break;
    }
  }

  void on_command(const sensor_msgs::msg::JointState& msg) {
    if (!sm_.accepts_commands()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "command ignored in %s", sts::to_string(sm_.state()));
      return;
    }
    const bool by_name = !msg.name.empty();
    if (by_name && msg.name.size() != msg.position.size()) {
      RCLCPP_WARN(get_logger(), "command: name and position lengths differ");
      return;
    }
    if (!by_name && msg.position.size() != ids_.size()) {
      RCLCPP_WARN(get_logger(), "command without names must have %zu positions", ids_.size());
      return;
    }
    for (std::size_t i = 0; i < msg.position.size(); ++i) {
      uint8_t id;
      if (by_name) {
        auto it = name_to_id_.find(msg.name[i]);
        if (it == name_to_id_.end()) {
          RCLCPP_WARN(get_logger(), "command: unknown joint '%s'", msg.name[i].c_str());
          continue;
        }
        id = it->second;
      } else {
        id = ids_[i];
      }
      const auto c = clamp_ticks(rad_to_ticks(msg.position[i]), min_ticks_, max_ticks_);
      if (c.clamped) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "command for id %d clamped to %d", id, c.ticks);
      pending_goals_[id] = c.ticks;
    }
  }

  void loop() {
    // 1. Read every servo. A cycle with any missing reply counts as one failure.
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    bool all_ok = true;
    for (std::size_t i = 0; i < ids_.size(); ++i) {
      const auto pos = bus_->read_position(ids_[i]);
      if (!pos) {
        all_ok = false;
        continue;
      }
      last_ticks_[ids_[i]] = *pos;
      js.name.push_back(joint_names_[i]);
      js.position.push_back(ticks_to_rad(*pos));
    }
    if (!js.name.empty()) joint_pub_->publish(js);

    consecutive_failures_ = all_ok ? 0 : consecutive_failures_ + 1;
    if (consecutive_failures_ >= comm_fail_threshold_) {
      if (consecutive_failures_ == comm_fail_threshold_)
        RCLCPP_ERROR(get_logger(), "%d cycles without a full read", consecutive_failures_);
      dispatch(DriverEvent::CommFailure);
    }

    // 2. Watchdog: a controller that stops sending heartbeats must not leave the arm moving.
    if (sm_.state() == DriverState::Active && now() - last_heartbeat_ > heartbeat_timeout_) {
      RCLCPP_ERROR(get_logger(), "no heartbeat for %.2f s", (now() - last_heartbeat_).seconds());
      dispatch(DriverEvent::HeartbeatTimeout);
    }

    // 3. Forward the newest goals in one SYNC_WRITE.
    if (sm_.accepts_commands() && !pending_goals_.empty()) {
      bus_->sync_goal_positions(pending_goals_);
      pending_goals_.clear();
    }
  }

  void publish_state() {
    std_msgs::msg::String m;
    m.data = sts::to_string(sm_.state());
    state_pub_->publish(m);
  }

  void publish_diagnostics() {
    using diagnostic_msgs::msg::DiagnosticStatus;
    using diagnostic_msgs::msg::KeyValue;
    const auto& s = bus_->stats();
    DiagnosticStatus st;
    st.name = std::string(get_name()) + ": bus";
    st.hardware_id = fake_ ? "fake" : port_;
    switch (sm_.state()) {
      case DriverState::Idle:
      case DriverState::Active:
        st.level = consecutive_failures_ > 0 ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
        break;
      case DriverState::Fault:
      case DriverState::EStop:
        st.level = DiagnosticStatus::ERROR;
        break;
    }
    st.message = sts::to_string(sm_.state());
    auto kv = [](const std::string& k, const std::string& v) {
      KeyValue x;
      x.key = k;
      x.value = v;
      return x;
    };
    st.values = {kv("requests", std::to_string(s.requests)), kv("timeouts", std::to_string(s.timeouts)),
                 kv("checksum_errors", std::to_string(s.checksum_errors)),
                 kv("servo_errors", std::to_string(s.servo_errors)), kv("failures", std::to_string(s.failures)),
                 kv("consecutive_failed_cycles", std::to_string(consecutive_failures_))};
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  std::string port_;
  int64_t baudrate_;
  std::vector<uint8_t> ids_;
  std::vector<std::string> joint_names_;
  std::map<std::string, uint8_t> name_to_id_;
  rclcpp::Duration heartbeat_timeout_{1s};
  int comm_fail_threshold_;
  int min_ticks_, max_ticks_;
  bool disable_torque_on_shutdown_;

  std::unique_ptr<sts::ByteStream> stream_;
  sts::FakeServoBus* fake_ = nullptr;
  std::unique_ptr<sts::ServoBus> bus_;
  sts::DriverStateMachine sm_;

  std::map<uint8_t, int> pending_goals_;
  std::map<uint8_t, int> last_ticks_;
  int consecutive_failures_ = 0;
  rclcpp::Time last_heartbeat_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr hb_sub_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> trigger_srvs_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr fake_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_, diag_timer_;
};

}  // namespace sts3215_ros2

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<sts3215_ros2::DriverNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("sts3215_driver"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
