#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "changle_fsm_cpp/constants.hpp"
#include "changle_fsm_cpp/fsm_builder.hpp"
#include "changle_fsm_cpp/states/safety_states.hpp"
#include "changle_fsm_interfaces/msg/match_state.hpp"
#include "changle_fsm_interfaces/msg/safety_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/logs.hpp"
#include "yasmin_ros/ros_logs.hpp"
#include "yasmin_ros/yasmin_node.hpp"
#include "yasmin_viewer/yasmin_viewer_pub.hpp"

namespace changle_fsm {

class ChangleFsmSupervisorNode : public rclcpp::Node {
public:
  ChangleFsmSupervisorNode() : rclcpp::Node("changle_fsm_cpp_node") {
    this->declare_parameter<std::string>("team_color", "red");
    this->declare_parameter<bool>("retry_mode", false);
    this->declare_parameter<std::vector<int64_t>>("completed_vines", std::vector<int64_t>{0});
    this->declare_parameter<double>("elapsed_before_retry_sec", 0.0);
    this->declare_parameter<int>("max_carry_capacity", 1);

    this->declare_parameter<double>("match_duration_sec", kMatchDurationSec);
    this->declare_parameter<double>("endgame_return_reserve_sec", 28.0);
    this->declare_parameter<double>("min_harvest_cycle_sec", 35.0);
    this->declare_parameter<double>("min_deposit_trip_sec", 20.0);

    this->declare_parameter<double>("max_pull_force_n", 122.0);
    this->declare_parameter<double>("min_detach_force_n", 65.0);
    this->declare_parameter<double>("vine_length_m", kVineLengthM);
    this->declare_parameter<double>("max_winding_torque_nm", 6.5);
    this->declare_parameter<int>("max_detect_retries", 3);
    this->declare_parameter<int>("max_clamp_retries", 2);
    this->declare_parameter<int>("max_ground_recovery_retries", 2);

    this->declare_parameter<double>("normal_speed_mps", 1.20);
    this->declare_parameter<double>("obstacle_speed_mps", 0.35);
    this->declare_parameter<double>("precision_speed_mps", 0.25);
    this->declare_parameter<double>("opponent_yield_distance_m", 0.85);

    this->declare_parameter<int>("action_wait_timeout_sec", 10);
    this->declare_parameter<int>("nav_response_timeout_sec", 45);
    this->declare_parameter<int>("manip_response_timeout_sec", 25);
    this->declare_parameter<int>("service_wait_timeout_sec", 5);
    this->declare_parameter<int>("service_response_timeout_sec", 5);
    this->declare_parameter<int>("start_signal_timeout_sec", -1);

    telemetry_pub_ = this->create_publisher<changle_fsm_interfaces::msg::MatchState>(
        "/match/fsm_state", 10);

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/safety/estop", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg && msg->data) {
            trigger_preemptive_cancel("ESTOP");
          }
        });

    match_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/match/stop", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg && msg->data) {
            trigger_preemptive_cancel("MATCH_TIMEOUT");
          }
        });

    safety_status_sub_ = this->create_subscription<changle_fsm_interfaces::msg::SafetyStatus>(
        "/safety/status", 10,
        [this](const changle_fsm_interfaces::msg::SafetyStatus::SharedPtr msg) {
          if (!msg) {
            return;
          }
          if (msg->estop_pressed) {
            trigger_preemptive_cancel("ESTOP");
          } else if (msg->match_stop_signal) {
            trigger_preemptive_cancel("MATCH_TIMEOUT");
          }
        });

    clock_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() { on_match_clock_tick(); });
  }

  struct LoadResult {
    FieldConfig cfg;
    bool retry_mode{false};
    std::vector<int> completed_vines;
    double elapsed_before_retry_sec{0.0};
  };

  LoadResult load_field_config() {
    LoadResult out;
    const std::string color = this->get_parameter("team_color").as_string();
    out.cfg = FieldConfig::default_for_team(color);

    out.cfg.max_carry_capacity = static_cast<int>(this->get_parameter("max_carry_capacity").as_int());
    out.cfg.match_duration_sec = this->get_parameter("match_duration_sec").as_double();
    out.cfg.endgame_return_reserve_sec = this->get_parameter("endgame_return_reserve_sec").as_double();
    out.cfg.min_harvest_cycle_sec = this->get_parameter("min_harvest_cycle_sec").as_double();
    out.cfg.min_deposit_trip_sec = this->get_parameter("min_deposit_trip_sec").as_double();

    out.cfg.max_pull_force_n = this->get_parameter("max_pull_force_n").as_double();
    out.cfg.min_detach_force_n = this->get_parameter("min_detach_force_n").as_double();
    out.cfg.vine_length_m = this->get_parameter("vine_length_m").as_double();
    out.cfg.max_winding_torque_nm = this->get_parameter("max_winding_torque_nm").as_double();
    out.cfg.max_detect_retries = static_cast<int>(this->get_parameter("max_detect_retries").as_int());
    out.cfg.max_clamp_retries = static_cast<int>(this->get_parameter("max_clamp_retries").as_int());
    out.cfg.max_ground_recovery_retries =
        static_cast<int>(this->get_parameter("max_ground_recovery_retries").as_int());

    out.cfg.normal_speed_mps = this->get_parameter("normal_speed_mps").as_double();
    out.cfg.obstacle_speed_mps = this->get_parameter("obstacle_speed_mps").as_double();
    out.cfg.precision_speed_mps = this->get_parameter("precision_speed_mps").as_double();
    out.cfg.opponent_yield_distance_m = this->get_parameter("opponent_yield_distance_m").as_double();

    out.cfg.action_wait_timeout_sec =
        static_cast<int>(this->get_parameter("action_wait_timeout_sec").as_int());
    out.cfg.nav_response_timeout_sec =
        static_cast<int>(this->get_parameter("nav_response_timeout_sec").as_int());
    out.cfg.manip_response_timeout_sec =
        static_cast<int>(this->get_parameter("manip_response_timeout_sec").as_int());
    out.cfg.service_wait_timeout_sec =
        static_cast<int>(this->get_parameter("service_wait_timeout_sec").as_int());
    out.cfg.service_response_timeout_sec =
        static_cast<int>(this->get_parameter("service_response_timeout_sec").as_int());
    out.cfg.start_signal_timeout_sec =
        static_cast<int>(this->get_parameter("start_signal_timeout_sec").as_int());

    apply_optional_waypoint_overrides(out.cfg);

    out.retry_mode = this->get_parameter("retry_mode").as_bool();
    const auto raw_completed = this->get_parameter("completed_vines").as_integer_array();
    for (int64_t v : raw_completed) {
      if (v >= 1 && v <= kTotalVinesPerTeam) {
        out.completed_vines.push_back(static_cast<int>(v));
      }
    }
    out.elapsed_before_retry_sec = this->get_parameter("elapsed_before_retry_sec").as_double();
    return out;
  }

  void bind_fsm(
      yasmin::StateMachine::SharedPtr root_sm,
      yasmin::Blackboard::SharedPtr blackboard) {
    std::lock_guard<std::mutex> lock(cancel_mutex_);
    root_sm_ = std::move(root_sm);
    blackboard_ = std::move(blackboard);
  }

  void publish_telemetry(
      yasmin::Blackboard::SharedPtr bb,
      const std::string &from_state,
      const std::string &to_state,
      const std::string &outcome) {
    changle_fsm_interfaces::msg::MatchState msg;
    msg.header.stamp = this->get_clock()->now();
    msg.team_color = bb->get<std::string>(bb_keys::kTeamColor);
    msg.current_phase = to_state;
    msg.current_state = from_state + "->" + to_state + "(" + outcome + ")";

    const double duration = bb->get<double>(bb_keys::kMatchDuration);
    const double remaining = compute_remaining_match_sec(bb);
    msg.match_remaining_sec = static_cast<float>(remaining);
    msg.match_elapsed_sec = static_cast<float>(std::max(0.0, duration - remaining));

    msg.left_start_zone = bb->get<bool>(bb_keys::kLeftStartZone);
    msg.detached_count = static_cast<uint8_t>(bb->get<int>(bb_keys::kDetachedCount));
    msg.wound_count = static_cast<uint8_t>(bb->get<int>(bb_keys::kWoundCount));
    msg.deposited_count = static_cast<uint8_t>(bb->get<int>(bb_keys::kDepositedCount));
    msg.carrying_count =
        static_cast<uint8_t>(bb->get<std::vector<int>>(bb_keys::kCarryingVines).size());
    msg.returned_start_zone = bb->get<bool>(bb_keys::kReturnedStartZone);
    msg.estimated_score_a = static_cast<uint16_t>(estimate_score_a(
        msg.left_start_zone,
        msg.detached_count,
        msg.wound_count,
        msg.deposited_count,
        msg.returned_start_zone));
    msg.retry_mode = bb->get<bool>(bb_keys::kRetryMode);

    const auto completed = bb->get<std::vector<int>>(bb_keys::kCompletedVines);
    for (int vid : completed) {
      msg.completed_vine_ids.push_back(static_cast<uint8_t>(vid));
    }
    telemetry_pub_->publish(msg);
  }

private:
  void apply_optional_waypoint_overrides(FieldConfig &cfg) {
    for (auto &kv : cfg.waypoints) {
      const std::string param_name = "red_waypoints." + kv.first;
      if (!this->has_parameter(param_name)) {
        this->declare_parameter<std::vector<double>>(param_name, {0.0, 0.0, 0.0});
      }
      const auto vec = this->get_parameter(param_name).as_double_array();
      if (vec.size() == 3 &&
          (std::abs(vec[0]) > 1e-6 || std::abs(vec[1]) > 1e-6 || std::abs(vec[2]) > 1e-6)) {
        FieldPose pose{vec[0], vec[1], vec[2]};
        kv.second = (cfg.team_color == "blue") ? pose.mirrored_for_blue() : pose;
      }
    }

    for (int vid = 1; vid <= kTotalVinesPerTeam; ++vid) {
      const std::string param_name = "red_vine_slots.vine_" + std::to_string(vid);
      if (!this->has_parameter(param_name)) {
        this->declare_parameter<std::vector<double>>(param_name, {0.0, 0.0, 0.0});
      }
      const auto vec = this->get_parameter(param_name).as_double_array();
      if (vec.size() == 3 &&
          (std::abs(vec[0]) > 1e-6 || std::abs(vec[1]) > 1e-6 || std::abs(vec[2]) > 1e-6)) {
        FieldPose pose{vec[0], vec[1], vec[2]};
        cfg.vine_slots[vid] = (cfg.team_color == "blue") ? pose.mirrored_for_blue() : pose;
      }
    }
  }

  void trigger_preemptive_cancel(const std::string &reason) {
    std::lock_guard<std::mutex> lock(cancel_mutex_);
    if (cancel_triggered_ || !root_sm_ || !blackboard_) {
      return;
    }
    cancel_triggered_ = true;
    blackboard_->set<std::string>(bb_keys::kStopReason, reason);
    if (reason == "ESTOP") {
      blackboard_->set<bool>(bb_keys::kEstopActive, true);
    } else if (reason == "MATCH_TIMEOUT") {
      blackboard_->set<bool>(bb_keys::kMatchStopRequested, true);
    }
    RCLCPP_ERROR(
        this->get_logger(),
        "[SAFETY_SUPERVISOR] Preemptive cancel triggered! reason=%s", reason.c_str());
    root_sm_->cancel_state();
  }

  void on_match_clock_tick() {
    yasmin::Blackboard::SharedPtr bb;
    {
      std::lock_guard<std::mutex> lock(cancel_mutex_);
      if (cancel_triggered_ || !blackboard_) {
        return;
      }
      bb = blackboard_;
    }

    if (!bb->contains(bb_keys::kMatchStartTime)) {
      return;
    }
    const double start_ts = bb->get<double>(bb_keys::kMatchStartTime);
    if (start_ts <= 0.0) {
      return;
    }
    const double duration = bb->get<double>(bb_keys::kMatchDuration);
    const double elapsed_before = bb->get<double>(bb_keys::kElapsedBeforeRetry);
    if ((elapsed_before + (monotonic_now_sec() - start_ts)) >= duration) {
      trigger_preemptive_cancel("MATCH_TIMEOUT");
    }
  }

  rclcpp::Publisher<changle_fsm_interfaces::msg::MatchState>::SharedPtr telemetry_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr match_stop_sub_;
  rclcpp::Subscription<changle_fsm_interfaces::msg::SafetyStatus>::SharedPtr safety_status_sub_;
  rclcpp::TimerBase::SharedPtr clock_timer_;

  std::mutex cancel_mutex_;
  bool cancel_triggered_{false};
  yasmin::StateMachine::SharedPtr root_sm_;
  yasmin::Blackboard::SharedPtr blackboard_;
};

}  // namespace changle_fsm

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  // Bind YASMIN 6.1.4 loggers to ROS 2 logging infrastructure
  yasmin_ros::set_ros_loggers();
  YASMIN_LOG_INFO("Starting ROBOCON 2026 《长乐未秧》 C++17 YASMIN 6.1.4 FSM...");

  auto supervisor = std::make_shared<changle_fsm::ChangleFsmSupervisorNode>();
  auto loaded = supervisor->load_field_config();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(supervisor);
  std::thread spin_thread([&executor]() { executor.spin(); });

  // Initialize Blackboard
  auto bb = std::make_shared<yasmin::Blackboard>();
  bb->set<std::string>(changle_fsm::bb_keys::kTeamColor, loaded.cfg.team_color);
  bb->set<changle_fsm::FieldConfig>(changle_fsm::bb_keys::kFieldConfig, loaded.cfg);
  bb->set<bool>(changle_fsm::bb_keys::kRetryMode, loaded.retry_mode);
  bb->set<int>(changle_fsm::bb_keys::kMaxCarryCapacity, loaded.cfg.max_carry_capacity);
  bb->set<double>(changle_fsm::bb_keys::kMatchStartTime, 0.0);
  bb->set<double>(changle_fsm::bb_keys::kElapsedBeforeRetry, loaded.elapsed_before_retry_sec);
  bb->set<double>(changle_fsm::bb_keys::kMatchDuration, loaded.cfg.match_duration_sec);
  bb->set<std::string>(changle_fsm::bb_keys::kStopReason, "");
  bb->set<bool>(changle_fsm::bb_keys::kEstopActive, false);
  bb->set<bool>(changle_fsm::bb_keys::kMatchStopRequested, false);
  bb->set<bool>(changle_fsm::bb_keys::kLeftStartZone, loaded.retry_mode);
  bb->set<bool>(changle_fsm::bb_keys::kReturnedStartZone, false);
  bb->set<std::vector<int>>(changle_fsm::bb_keys::kCompletedVines, loaded.completed_vines);
  bb->set<std::vector<int>>(changle_fsm::bb_keys::kPendingVines, {});
  bb->set<std::vector<int>>(changle_fsm::bb_keys::kSkippedVines, {});
  bb->set<std::vector<int>>(changle_fsm::bb_keys::kCarryingVines, {});
  const int prev_count = static_cast<int>(loaded.completed_vines.size());
  bb->set<int>(changle_fsm::bb_keys::kDetachedCount, prev_count);
  bb->set<int>(changle_fsm::bb_keys::kWoundCount, prev_count);
  bb->set<int>(changle_fsm::bb_keys::kDepositedCount, prev_count);

  auto root_sm = changle_fsm::build_changle_root_fsm(
      loaded.cfg,
      [supervisor](
          yasmin::Blackboard::SharedPtr telemetry_bb,
          const std::string &from_state,
          const std::string &to_state,
          const std::string &outcome) {
        supervisor->publish_telemetry(telemetry_bb, from_state, to_state, outcome);
      },
      true);
  supervisor->bind_fsm(root_sm, bb);

  // Publish live FSM graph and transitions to YASMIN Viewer (http://localhost:5000)
  yasmin_viewer::YasminViewerPub viewer_pub(root_sm, "ROBOCON_CHANGLE_WEIYANG_CPP");

  try {
    const std::string outcome = (*root_sm)(bb);
    YASMIN_LOG_INFO("ROBOCON 《长乐未秧》 C++ FSM finished with outcome: %s", outcome.c_str());
  } catch (const std::exception &e) {
    YASMIN_LOG_ERROR("Unhandled exception during FSM execution: %s", e.what());
  }

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return 0;
}
