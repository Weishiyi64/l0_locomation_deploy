#include "rl_controller_wbc.h"
#include "policy_action_history.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "base/rl_controller_registrar.h"

namespace {

constexpr std::size_t kJointCount = 21;
constexpr std::size_t kPolicyInputSize = 399;
constexpr std::size_t kCommandInputSize = 240;
constexpr std::size_t kReferenceBodyCount = 23;
const std::array<const char*, 6> kReferenceOutputs =
    {{"joint_pos", "joint_vel", "body_pos_w", "body_quat_w", "body_lin_vel_w", "body_ang_vel_w"}};
const std::array<std::size_t, 6> kReferenceOutputSizes = {{21, 21, 69, 92, 69, 69}};

bool reproTraceEnabled() {
  const char* enabled = std::getenv("L0_STOP_REPRO_TRACE");
  return enabled && std::strcmp(enabled, "1") == 0;
}

bool finiteVector(const std::vector<float>& values) {
  return std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); });
}

std::array<double, 4> normalize(const std::array<double, 4>& q) {
  const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (!std::isfinite(norm) || norm < 1e-9) throw std::runtime_error("invalid robot orientation quaternion");
  return {{q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm}};
}

std::array<double, 4> conjugate(const std::array<double, 4>& q) { return {{q[0], -q[1], -q[2], -q[3]}}; }

std::array<double, 4> multiply(const std::array<double, 4>& a, const std::array<double, 4>& b) {
  return {{a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
           a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
           a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]}};
}

std::array<double, 3> rotateInverse(const std::array<double, 4>& orientation, const std::array<double, 3>& vector) {
  const auto q = normalize(orientation);
  const auto rotated = multiply(multiply(conjugate(q), {{0.0, vector[0], vector[1], vector[2]}}), q);
  return {{rotated[1], rotated[2], rotated[3]}};
}

std::array<double, 4> yawQuaternion(const std::array<double, 4>& orientation) {
  const auto q = normalize(orientation);
  const double yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
  return {{std::cos(yaw * 0.5), 0.0, 0.0, std::sin(yaw * 0.5)}};
}

void appendRotationFirstTwoRows(const std::array<double, 4>& input, std::vector<float>& out) {
  const auto q = normalize(input);
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  out.push_back(static_cast<float>(1.0 - 2.0 * (y * y + z * z)));
  out.push_back(static_cast<float>(2.0 * (x * y - z * w)));
  out.push_back(static_cast<float>(2.0 * (x * z + y * w)));
  out.push_back(static_cast<float>(2.0 * (x * y + z * w)));
  out.push_back(static_cast<float>(1.0 - 2.0 * (x * x + z * z)));
  out.push_back(static_cast<float>(2.0 * (y * z - x * w)));
}

RLControllerRegistrar registrar_wbc("rl_wbc", [](rclcpp::Node::SharedPtr node) {
  return std::unique_ptr<ControllerType>(new RLWbc(std::move(node)));
});

}  // namespace

std::string RLWbc::rlCmdPublishTopic() const { return "control/policy/command/wbc"; }

RLWbc::RLWbc(rclcpp::Node::SharedPtr node) : BaseRLController(node), node_(std::move(node)) {
  const auto preload_started = std::chrono::steady_clock::now();
  std::string policy_root;
  std::string robot_type;
  std::vector<std::string> policies;
  if (!node_->get_parameter("policy_root_path", policy_root) || policy_root.empty() ||
      !node_->get_parameter("robot_type", robot_type) || robot_type.empty() ||
      !node_->get_parameter("available_wbc_policies", policies))
    throw std::runtime_error("WBC requires policy_root_path, robot_type and available_wbc_policies");
  const auto valid_directory = [](const std::string& value) {
    return !value.empty() && std::all_of(value.begin(), value.end(), [](char c) {
      return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_';
    });
  };
  if (!valid_directory(robot_type) || std::set<std::string>(policies.begin(), policies.end()).size() != policies.size())
    throw std::runtime_error("Invalid WBC robot_type or duplicate policy directories");
  std::string manifest;
  if (!node_->get_parameter("wbc_lora_manifest", manifest) || manifest.empty())
    throw std::runtime_error("WBC requires a complete LoRA bundle (wbc_lora_manifest)");
  const auto graph = YAML::LoadFile(manifest);
  if (graph["format"].as<std::string>() == "wbc_base_graph_v1") {
    base_assets_ = std::make_unique<WbcBaseAssets>(manifest, policies);
    shared_policy_ = std::make_unique<InferenceModel>(base_assets_->modelPath());
    if (!base_assets_->ilaPath().empty()) {
      ila_adapter_ = std::make_unique<InferenceModel>(base_assets_->ilaPath());
      if (ila_adapter_->inputCount() != 1 || ila_adapter_->inputIndex("raw_features") != 0 ||
          ila_adapter_->inputElements(0) != 639 || ila_adapter_->outputCount() != 1 ||
          ila_adapter_->outputIndex("arm_window") != 0 || ila_adapter_->outputElements(0) != 30)
        throw std::runtime_error("Expected ILA raw_features[639] -> arm_window[5*6]");
    }
  } else {
    lora_assets_ = std::make_unique<WbcLoraAssets>(manifest, policies);
    shared_policy_ = std::make_unique<InferenceModel>(lora_assets_->modelPath(), InferenceModel::InputMode::ResidentWbc);
    lora_assets_->bindModel(*shared_policy_);
    for (auto& buffer : adapter_buffers_) lora_assets_->allocate(buffer);
    policies = lora_assets_->actionIds();
  }
  RCLCPP_INFO(node_->get_logger(), "WBC shared actor initialized once: %s", shared_policy_->runtimeVersion().c_str());
  for (const auto& policy : policies)
  {
    if (!valid_directory(policy)) throw std::runtime_error("Invalid WBC policy directory: " + policy);
    const auto started = std::chrono::steady_clock::now();
    auto motion = std::make_unique<Motion>();
    motion->robot_cfg_path_ = base_assets_ ? base_assets_->action(policy).config : lora_assets_->action(policy).config;
    try
    {
      loadConfig(*motion, motion->robot_cfg_path_);
      if (motion->motion_id_ != policy) throw std::runtime_error("WBC action/config identity mismatch");
      initializeModel(*motion, false);
      const std::string id = motion->motion_id_;
      if (!motions_.emplace(id, std::move(motion)).second)
        throw std::runtime_error("Duplicate WBC motion_id: " + id);
      RCLCPP_DEBUG(node_->get_logger(), "WBC metadata %s: %.2f ms", id.c_str(),
                  std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
    } catch (const std::exception& exception)
    {
      throw std::runtime_error("WBC preload failed for " + policy + ": " + exception.what());
    }
  }
  if (!readDeployParams(deploy_params_)) throw std::runtime_error("Failed to read WBC deployment parameters");
  initializeJsonReference();
  if (!node_->has_parameter("sensor_timeout")) node_->declare_parameter("sensor_timeout", 0.1);
  node_->get_parameter("sensor_timeout", sensor_timeout_sec_);
  if (!std::isfinite(sensor_timeout_sec_) || sensor_timeout_sec_ <= 0.0)
    throw std::runtime_error("sensor_timeout must be finite and positive");
  initBaseTopic(node_);
  posCmd_.source_id.clear();  // Bound to a unique execution ID during prepare.
  posCmd_.target_positions.resize(kJointCount);
  posCmd_.joint_names.assign(joint_names_.begin(), joint_names_.end());

  actor_sample_pub_ = node_->create_publisher<luvbot_control_interfaces::msg::WbcActorSample>(
      "control/policy/wbc/actor_sample", rclcpp::QoS(32).best_effort());
  done_pub_ = node_->create_publisher<std_msgs::msg::String>("control/policy/wbc/done", rclcpp::QoS(10));
  active_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "control/policy/wbc/execution_active", rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&RLWbc::activeCallback, this, std::placeholders::_1));
  prepare_callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  prepare_service_ = node_->create_service<robot_interfaces::srv::ControlWbcMotion>(
      "control/policy/wbc/prepare",
      std::bind(&RLWbc::prepareCallback, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, prepare_callback_group_);

#ifdef USE_RKNN
  initializeSoftStop();
#endif
  loop_thread_ = std::thread(&RLWbc::runLoop, this);
  configureThreadScheduler(loop_thread_.native_handle(), deploy_params_, "WBC");
  RCLCPP_INFO(node_->get_logger(), "WBC worker ready: 50 Hz, %zu motion profiles loaded in %.2f ms; fixed references lazy; idle inference disabled",
              motions_.size(),
              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - preload_started).count());
}

RLWbc::~RLWbc() {
  loop_running_.store(false);
  if (loop_thread_.joinable()) loop_thread_.join();
  // The owning executor is stopped before controller destruction. Also retire
  // any loader already holding the spare slot before model memory is released.
  std::lock_guard<std::mutex> loading_lock(loading_mutex_);
  std::lock_guard<std::mutex> lock(mutex_);
  ++prepare_generation_;
  preparing_ = prepared_ = active_ = false;
}

void RLWbc::loadConfig(Motion& motion, const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node robot = root["RobotCfg"];
  const YAML::Node wbc = root["WbcCfg"];
  requireNode(robot, "RobotCfg");
  requireNode(wbc, "WbcCfg");
  const auto joints = asStringList(robot["joint_order_mj"], "RobotCfg.joint_order_mj");
  if (!joint_names_.empty() && joints != joint_names_)
    throw std::runtime_error("All WBC motions must have identical observation joint names/order");
  if (joint_names_.empty()) joint_names_ = joints;
  const auto load_gains = [&](const char* key) {
    auto gains = asDoubleList(robot[key], std::string("RobotCfg.") + key);
    if (gains.size() != kJointCount || !std::all_of(gains.begin(), gains.end(), [](double value) {
          return std::isfinite(value) && value >= 0.0;
        }))
      throw std::runtime_error(std::string("Invalid WBC gains: ") + key);
    return gains;
  };
  motion.kps_ = load_gains("kps");
  motion.kds_ = load_gains("kds");
  const auto defaults = asDoubleList(robot["default_joint_angles"], "RobotCfg.default_joint_angles");
  const auto scales = asDoubleList(robot["action_scale"], "RobotCfg.action_scale");
  if (joint_names_.size() != kJointCount || defaults.size() != kJointCount || scales.size() != kJointCount)
    throw std::runtime_error("WBC joint/default/action_scale arrays must each contain 21 values");
  if (std::set<std::string>(joint_names_.begin(), joint_names_.end()).size() != joint_names_.size())
    throw std::runtime_error("WBC policy joint names must be unique");
  motion.default_joint_positions_.assign(defaults.begin(), defaults.end());
  motion.action_scale_.assign(scales.begin(), scales.end());
  if (!finiteVector(motion.default_joint_positions_) || !finiteVector(motion.action_scale_) ||
      std::any_of(motion.action_scale_.begin(), motion.action_scale_.end(), [](float value) { return value < 0.0f; }))
    throw std::runtime_error("WBC defaults must be finite and action scales finite and non-negative");

  motion.control_dt_ = wbc["control_dt"].as<double>();
  motion.history_steps_ = wbc["history_steps"].as<std::vector<int>>();
  motion.future_steps_ = wbc["future_steps"].as<std::vector<int>>();
  motion.previous_action_steps_ = wbc["previous_action_steps"].as<int>();
  motion.policy_input_name_ = wbc["policy_input_name"].as<std::string>();
  motion.command_input_name_ = wbc["command_input_name"].as<std::string>();
  motion.output_name_ = wbc["output_name"].as<std::string>();
  if (!std::isfinite(motion.control_dt_) || std::abs(motion.control_dt_ - 0.02) > 1e-9 ||
      robot["policy_frequency"].as<int>() != 50 || robot["num_actions"].as<int>() != 21 ||
      motion.policy_input_name_ != "policy" ||
      (motion.command_input_name_ != "command_short" && motion.command_input_name_ != "command") ||
      motion.output_name_ != "action" ||
      motion.history_steps_ != std::vector<int>({0, 1, 2, 3, 4, 8, 16}) ||
      motion.future_steps_ != std::vector<int>({-8, -4, -2, 0, 1, 2, 3, 4}) || motion.previous_action_steps_ != 3)
    throw std::runtime_error("WBC config does not match the exported 399/240 model ABI");

  motion.motion_id_ = wbc["motion_id"].as<std::string>();
  if (motion.motion_id_.empty() || motion.motion_id_.size() > 32 ||
      !std::all_of(motion.motion_id_.begin(), motion.motion_id_.end(), [](char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_';
      }))
    throw std::runtime_error("Invalid WBC motion id");
  motion.reference_num_frames_ = wbc["reference_num_frames"].as<int>();
  if (base_assets_) {
    motion.first_reference_frame_ = wbc["first_reference_frame"].as<int>(0);
    motion.start_hold_sec_ = wbc["start_hold_sec"].as<double>(0.0);
    if (!std::isfinite(motion.start_hold_sec_) || motion.start_hold_sec_ < 0 ||
        motion.first_reference_frame_ < 0 || motion.first_reference_frame_ >= motion.reference_num_frames_)
      throw std::runtime_error("Invalid fixed WBC reference start/hold");
  }
  motion.adapter_id_ = motion.motion_id_;
  motion.reference_root_body_index_ = wbc["reference_root_body_index"].as<int>();
  if (motion.reference_num_frames_ <= 0 || motion.reference_num_frames_ > 100000 || motion.reference_root_body_index_ < 0 ||
      motion.reference_root_body_index_ >= static_cast<int>(kReferenceBodyCount))
    throw std::runtime_error("Invalid WBC reference frame count or root body index");
}

void RLWbc::initializeModel(Motion& motion, bool load_reference) {
  if (base_assets_ && !motion.model_) {
    const auto& override_path = base_assets_->action(motion.motion_id_).model;
    if (!override_path.empty()) motion.model_ = std::make_unique<InferenceModel>(override_path);
  }
  bindActor(motion, motion.model_ ? *motion.model_ : *shared_policy_, static_cast<bool>(base_assets_));
  if (motion.json_reference_ || !load_reference || motion.reference_model_) return;
  auto reference_model = std::make_unique<InferenceModel>(base_assets_ ? base_assets_->action(motion.motion_id_).reference :
      lora_assets_->referencePath(lora_assets_->action(motion.adapter_id_)));
  if (reference_model->inputCount() != 1 || reference_model->inputIndex("time_step") != 0 ||
      reference_model->inputElements() != 1 || reference_model->outputCount() != kReferenceOutputs.size())
    throw std::runtime_error("WBC reference inference must have time_step[1,1] and six reference outputs");
  for (std::size_t i = 0; i < kReferenceOutputs.size(); ++i)
  {
    const int index = reference_model->outputIndex(kReferenceOutputs[i]);
    if (index < 0 || reference_model->outputElements(index) != kReferenceOutputSizes[i])
      throw std::runtime_error(std::string("WBC reference inference output size/name mismatch: ") + kReferenceOutputs[i]);
    motion.reference_output_indices_[i] = index;
  }
  motion.reference_model_ = std::move(reference_model);
}

void RLWbc::bindActor(Motion& motion, InferenceModel& policy, bool fixed_actor) {
  motion.policy_ = &policy;
  if (policy.inputCount() != (fixed_actor ? 2U : 33U) || policy.outputCount() != 1)
    throw std::runtime_error("WBC actor input/output count differs from its manifest format");
  motion.policy_input_index_ = motion.policy_->inputIndex(motion.policy_input_name_);
  motion.command_input_index_ = motion.policy_->inputIndex(motion.command_input_name_);
  if (motion.command_input_index_ < 0)
    motion.command_input_index_ =
        motion.policy_->inputIndex(motion.command_input_name_ == "command_short" ? "command" : "command_short");
  motion.output_index_ = motion.policy_->outputIndex(motion.output_name_);
  if (motion.policy_input_index_ < 0 || motion.command_input_index_ < 0 ||
      motion.policy_input_index_ == motion.command_input_index_ || motion.output_index_ < 0)
    throw std::runtime_error("WBC inference input/output names do not match policy, command_short, action");
  if (motion.policy_->inputElements(motion.policy_input_index_) != kPolicyInputSize ||
      motion.policy_->inputElements(motion.command_input_index_) != kCommandInputSize ||
      motion.policy_->outputElements(motion.output_index_) != kJointCount)
    throw std::runtime_error("WBC inference tensor sizes do not match policy[399], command_short[240], action[21]");

  if (fixed_actor) {
    for (int i : {motion.policy_input_index_, motion.command_input_index_}) {
      const auto dims = motion.policy_->inputShape(i);
      const auto width = motion.policy_->inputElements(i);
      if (!isFloatingInput(*motion.policy_, i) ||
          (dims != std::vector<std::size_t>{width} && dims != std::vector<std::size_t>{1, width}))
        throw std::runtime_error("Fixed WBC actor requires single-batch floating point inputs");
    }
    if (!isFloatingTensor(*motion.policy_, motion.output_index_, false))
      throw std::runtime_error("Fixed WBC actor requires floating point action output");
  }
}

bool RLWbc::captureFrame(RobotFrame& frame, std::array<double, 4>* orientation_wxyz, std::string& error,
                         int64_t* observation_stamp, std::vector<float>* initial_actions) {
  robot_interfaces::msg::PolicyObservation sensor;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    const double age =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - observation_received_at_).count();
    const double stamp_age = (node_->now().nanoseconds() - observation_stamp_ns_) * 1e-9;
    if (!observation_received_ || age > sensor_timeout_sec_ || stamp_age < 0.0 || stamp_age > sensor_timeout_sec_ ||
        !policy_observation_.inference_enabled)
    {
      error = "fresh, inference-enabled PolicyObservation is required";
      return false;
    }
    sensor = policy_observation_;
    if (observation_stamp) *observation_stamp = observation_stamp_ns_;
  }
  try
  {
    if (initial_actions)
    {
      std::vector<double> actions;
      if (sensor.source_policy != robot_interfaces::msg::PolicyObservation::SOURCE_AMP)
      {
        error = "WBC history initialization requires a current AMP command";
        return false;
      }
      if (!actionHistoryFromCommand(sensor.source_command, joint_names_, current_->default_joint_positions_,
                                    current_->action_scale_, node_->now(), actions, error)) return false;
      if (std::any_of(actions.begin(), actions.end(), [](double action) {
            return std::abs(action) > std::numeric_limits<float>::max();
          }))
      {
        error = "WBC history seed exceeds the actor float range";
        return false;
      }
      initial_actions->assign(actions.begin(), actions.end());
    }
    const std::array<double, 4> orientation = normalize(
        {{sensor.imu.orientation.w, sensor.imu.orientation.x, sensor.imu.orientation.y, sensor.imu.orientation.z}});
    const auto gravity = rotateInverse(orientation, {{0.0, 0.0, -1.0}});
    const double angular_velocity[] = {sensor.imu.angular_velocity.x, sensor.imu.angular_velocity.y,
                                       sensor.imu.angular_velocity.z};
    for (std::size_t i = 0; i < 3; ++i)
    {
      frame.angular_velocity[i] = static_cast<float>(angular_velocity[i]);
      frame.projected_gravity[i] = static_cast<float>(gravity[i]);
    }
    frame.joint_position.resize(kJointCount);
    frame.joint_velocity.resize(kJointCount);
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
      frame.joint_position[i] = static_cast<float>(sensor.joints.position[i]) - current_->default_joint_positions_[i];
      frame.joint_velocity[i] = static_cast<float>(sensor.joints.velocity[i]);
    }
    if (orientation_wxyz) *orientation_wxyz = orientation;
  } catch (const std::exception& exception)
  {
    error = exception.what();
    return false;
  }
  if (!finiteVector(frame.joint_position) || !finiteVector(frame.joint_velocity))
  {
    error = "non-finite WBC sensor input";
    return false;
  }
  return true;
}

RLWbc::ReferenceFrame RLWbc::inferReferenceFrame(int index) {
  return inferReferenceFrame(*current_, index);
}

RLWbc::ReferenceFrame RLWbc::inferReferenceFrame(const Motion& motion, int index) {
  if (motion.json_reference_) {
    const auto started = std::chrono::steady_clock::now();
    const auto& reference = *motion.json_reference_;
    ReferenceFrame frame;
    const auto& joints = reference.frame(index);
    frame.joint_position.assign(joints.begin(), joints.end());
    frame.root_position = reference.rootPosition();
    frame.root_orientation = reference.rootOrientation();
    ++reference_queries_;
    reference_sec_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return frame;
  }
  const float time_step = static_cast<float>(std::max(0, std::min(index, motion.reference_num_frames_ - 1)));
  const auto started = std::chrono::steady_clock::now();
  ++reference_queries_;
  const bool inferred = motion.reference_model_->run(&time_step, 1);
  reference_sec_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  if (!inferred)
    throw std::runtime_error("WBC reference inference inference failed: " + motion.reference_model_->lastError());
  ReferenceFrame frame;
  frame.joint_position = motion.reference_model_->output(motion.reference_output_indices_[0]);
  const auto& positions = motion.reference_model_->output(motion.reference_output_indices_[2]);
  const auto& orientations = motion.reference_model_->output(motion.reference_output_indices_[3]);
  for (std::size_t i = 0; i < 3; ++i) frame.root_position[i] = positions[motion.reference_root_body_index_ * 3 + i];
  double norm_squared = 0.0;
  for (std::size_t i = 0; i < 4; ++i)
  {
    frame.root_orientation[i] = orientations[motion.reference_root_body_index_ * 4 + i];
    norm_squared += frame.root_orientation[i] * frame.root_orientation[i];
  }
  if (!std::isfinite(norm_squared) || std::abs(norm_squared - 1.0) > 0.1)
    throw std::runtime_error("WBC reference inference returned an invalid root quaternion");
  frame.root_orientation = normalize(frame.root_orientation);
  return frame;
}

std::vector<float> RLWbc::makePolicyInput() const {
  std::vector<float> input;
  input.reserve(kPolicyInputSize);
  for (int field = 0; field < 4; ++field)
  {
    for (int offset : current_->history_steps_)
    {
      const RobotFrame& frame = state_history_.at(static_cast<std::size_t>(offset));
      if (field == 0)
        input.insert(input.end(), frame.angular_velocity.begin(), frame.angular_velocity.end());
      else if (field == 1)
        input.insert(input.end(), frame.projected_gravity.begin(), frame.projected_gravity.end());
      else if (field == 2)
        input.insert(input.end(), frame.joint_position.begin(), frame.joint_position.end());
      else
        input.insert(input.end(), frame.joint_velocity.begin(), frame.joint_velocity.end());
    }
  }
  for (const auto& action : action_history_) input.insert(input.end(), action.begin(), action.end());
  if (input.size() != kPolicyInputSize) throw std::runtime_error("constructed WBC policy input is not 399 elements");
  return input;
}

std::vector<float> RLWbc::makeCommandInput(const std::array<double, 4>& robot_orientation, int reference_index,
                                         bool reset_anchor, ReferenceFrame* trace_reference) {
  std::vector<int> indices;
  std::vector<ReferenceFrame> references;
  indices.reserve(current_->future_steps_.size());
  references.reserve(current_->future_steps_.size());
  for (int offset : current_->future_steps_)
  {
    int index;
#ifdef USE_RKNN
    if (!reset_anchor && stop_speed15_ && !stop_rows_.empty() && offset<0 &&
        static_cast<std::size_t>(-offset) <= stop_history_.size()) {
      const auto& row=stop_history_[stop_history_.size()-static_cast<std::size_t>(-offset)];
      ReferenceFrame frame;
      std::copy_n(row.begin(),3,frame.root_position.begin());
      std::copy_n(row.begin()+3,4,frame.root_orientation.begin());
      frame.joint_position.assign(row.begin()+7,row.end());
      references.push_back(std::move(frame));
      indices.push_back(-1000+offset);
      continue;
    }
    // Preview may reach the preparation boundary but must not begin a gated swing.
    if (!reset_anchor && !stop_rows_.empty() && reference_index+offset >= stop_anchor_) {
      const int end = stop_boundary_ >= 0 && !stop_gate_released_ ?
          stop_boundary_ : static_cast<int>(stop_rows_.size())-1;
      index = stop_anchor_+std::min(reference_index+offset-stop_anchor_,end);
    } else if (!reset_anchor && stop_rows_.empty() && stop_freeze_preview_ && offset>0) {
      index = stop_anchor_;
    } else
#endif
      index = std::clamp(reference_index+offset,0,current_->reference_num_frames_-1);
    const auto previous = std::find(indices.begin(), indices.end(), index);
    // Reuse only duplicate clamped frames within this control cycle.
    if (previous == indices.end()) {
#ifdef USE_RKNN
      if (!reset_anchor && !stop_rows_.empty() && index >= stop_anchor_) {
        const auto& row = stop_rows_[index-stop_anchor_];
        ReferenceFrame frame;
        std::copy_n(row.begin(),3,frame.root_position.begin());
        std::copy_n(row.begin()+3,4,frame.root_orientation.begin());
        frame.joint_position.assign(row.begin()+7,row.end());
        references.push_back(std::move(frame));
      } else
#endif
        references.push_back(inferReferenceFrame(index));
    } else {
      references.push_back(references[static_cast<std::size_t>(previous - indices.begin())]);
    }
    indices.push_back(index);
  }
  std::vector<float> input;
  input.reserve(kCommandInputSize);
  const auto& current = references[3];  // future_steps[3] is the current reference frame.
  if (trace_reference) *trace_reference = current;
  const auto reference_yaw = yawQuaternion(current.root_orientation);
  if (reset_anchor)
    yaw_anchor_wxyz_ = multiply(yawQuaternion(robot_orientation), conjugate(reference_yaw));
  // Signal-major layout: 8 positions, 8 rotation matrices' first two rows, 8 joint vectors.
  for (const auto& future : references)
  {
    const auto local = rotateInverse(reference_yaw,
        {{future.root_position[0] - current.root_position[0],
          future.root_position[1] - current.root_position[1], future.root_position[2]}});
    for (double value : local) input.push_back(static_cast<float>(value));
  }
  const auto robot_inverse = conjugate(normalize(robot_orientation));
  const auto aligned_robot_inverse = multiply(robot_inverse, yaw_anchor_wxyz_);
  for (const auto& future : references)
  {
    appendRotationFirstTwoRows(multiply(aligned_robot_inverse, future.root_orientation), input);
  }
  for (const auto& future : references)
  {
    const auto& joints = future.joint_position;
    input.insert(input.end(), joints.begin(), joints.end());
  }
  if (input.size() != kCommandInputSize) throw std::runtime_error("constructed WBC command input is not 240 elements");
  return input;
}

const RLWbc::Motion& RLWbc::actorForInference(bool commit_action) const {
#ifdef USE_RKNN
  if (commit_action && active_stop_actor_) return *active_stop_actor_;
#else
  (void)commit_action;
#endif
  return *current_;
}

bool RLWbc::inferAndPublish(double elapsed_sec, bool commit_action, std::string& error, bool* deadline_miss) {
  if (deadline_miss) *deadline_miss = false;
  const auto inference_started = std::chrono::steady_clock::now();
  reference_sec_ = 0.0;
  policy_sec_ = 0.0;
  reference_queries_ = 0;
  int64_t input_stamp = 0;
  std::unique_ptr<luvbot_control_interfaces::msg::WbcActorSample> trace;
  const bool success = [&]() {
    RobotFrame frame;
    std::array<double, 4> orientation;
    if (!captureFrame(frame, &orientation, error, &input_stamp)) return false;
    state_history_.push_front(std::move(frame));
    while (state_history_.size() > 17) state_history_.pop_back();

    try
    {
      std::vector<float> policy_input = makePolicyInput();
      int reference_index = std::min(current_->reference_num_frames_ - 1,
          current_->first_reference_frame_ + static_cast<int>(std::max(0.0, elapsed_sec - current_->start_hold_sec_) / current_->control_dt_));
#ifdef USE_RKNN
      if (commit_action && stop_anchor_ >= 0)
        reference_index = stop_anchor_+static_cast<int>(stop_tick_);
#endif
      const bool record = actor_sample_pub_->get_subscription_count() > 0;
      ReferenceFrame reference;
      bool save_reference = record;
#ifdef USE_RKNN
      save_reference |= commit_action;
#endif
      const bool trace_box = commit_action && trace_sequence_ % 25 == 0 &&
                             current_->motion_id_ == "L0_box_1_A" && reproTraceEnabled();
      if (trace_box)
        std::fprintf(stderr, "STOP_REPRO box_reference_begin request=%s frame=%d\n",
                     posCmd_.source_id.c_str(), reference_index);
      auto command_input = makeCommandInput(orientation, reference_index, !commit_action,
                                            save_reference ? &reference : nullptr);
      const auto sequence = ++trace_sequence_;
      const auto policy_started = std::chrono::steady_clock::now();
      const auto& actor = actorForInference(commit_action);
      const bool use_motion_ila = &actor == current_ && ila_adapter_;
      if (use_motion_ila) {
        std::array<float, kPolicyInputSize + kCommandInputSize> features;
        std::copy(policy_input.begin(), policy_input.end(), features.begin());
        std::copy(command_input.begin(), command_input.end(), features.begin() + kPolicyInputSize);
        if (!ila_adapter_->run(features.data(), features.size())) {
          error = "ILA reference adapter: " + ila_adapter_->lastError();
          return false;
        }
        int reference_count = current_->reference_num_frames_;
#ifdef USE_RKNN
        if (!stop_rows_.empty())
          reference_count = stop_anchor_+static_cast<int>(stop_rows_.size());
#endif
        ila_history_.correct(command_input, ila_adapter_->output(0), current_->future_steps_,
                             reference_index, reference_count);
      }
      if (trace_box)
        std::fprintf(stderr, "STOP_REPRO box_actor_begin request=%s frame=%d\n",
                     posCmd_.source_id.c_str(), reference_index);
      bool inferred;
      if (&actor == current_ && lora_assets_) {
        inferred = shared_policy_->runResident(policy_input.data(), policy_input.size(),
                                               command_input.data(), command_input.size());
      } else {
        actor_inputs_[actor.policy_input_index_] = policy_input.data();
        actor_sizes_[actor.policy_input_index_] = policy_input.size();
        actor_inputs_[actor.command_input_index_] = command_input.data();
        actor_sizes_[actor.command_input_index_] = command_input.size();
        inferred = actor.policy_->run(actor_inputs_, actor_sizes_);
      }
      if (trace_box)
        std::fprintf(stderr, "STOP_REPRO box_actor_end request=%s frame=%d ok=%d\n",
                     posCmd_.source_id.c_str(), reference_index, inferred);
      policy_sec_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - policy_started).count();
      if (record) {
        trace = std::make_unique<luvbot_control_interfaces::msg::WbcActorSample>();
        trace->header.stamp = rclcpp::Time(input_stamp);
        trace->motion_id = current_->motion_id_;
        trace->handoff_id = prepare_generation_;
        trace->sequence = sequence;
        trace->preparation = !commit_action;
        trace->reference_frame = reference_index;
        trace->reference_root_position = reference.root_position;
        trace->reference_root_quat_wxyz = reference.root_orientation;
        trace->reference_joint_position = reference.joint_position;
        trace->policy = std::move(policy_input);
        trace->command = std::move(command_input);
      }
      if (!inferred)
      {
        error = actor.policy_->lastError();
        return false;
      }
      auto action = actor.policy_->output(actor.output_index_);
      if (action.size() != kJointCount || !finiteVector(action))
      {
        error = "WBC policy returned an invalid action";
        return false;
      }
      // Reject late results and observations invalidated during inference.
      RobotFrame latest_frame;
      if (!captureFrame(latest_frame, nullptr, error)) return false;
      const double inference_sec =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - inference_started).count();
      const double input_age = (node_->now().nanoseconds() - input_stamp) * 1e-9;
      if (input_age < 0.0 || input_age > sensor_timeout_sec_ ||
          inference_sec > std::min(current_->control_dt_, std::min(sensor_timeout_sec_, command_validity_ms_ / 1000.0)))
      {
        if (deadline_miss && input_age >= 0.0 && input_age <= sensor_timeout_sec_)
          *deadline_miss = true;
        error = input_age < 0.0 || input_age > sensor_timeout_sec_ ?
            "WBC input timestamp expired/invalid" : "WBC inference exceeded command validity budget";
        return false;
      }
      posCmd_.target_positions.resize(kJointCount);
      // Bound Qreference in radians after scaling; preserve raw actor history.
      for (std::size_t i = 0; i < kJointCount; ++i)
        posCmd_.target_positions[i] = std::max(-10.0, std::min(10.0,
            static_cast<double>(action[i]) * actor.action_scale_[i] + actor.default_joint_positions_[i]));
      if (!publishPolicyCommand(rclcpp::Time(input_stamp, node_->get_clock()->get_clock_type())))
      {
        error = "WBC observation expired before command publication";
        return false;
      }
      if (commit_action)
      {
#ifdef USE_RKNN
        rememberStopReference(reference);
#endif
        if (use_motion_ila) ila_history_.advance(ila_adapter_->output(0));
        action_history_.push_front(action);
        while (action_history_.size() > static_cast<std::size_t>(current_->previous_action_steps_))
          action_history_.pop_back();
      }
      return true;
    } catch (const std::exception& exception)
    {
      error = exception.what();
      return false;
    }
  }();
  const double cycle_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - inference_started).count();
  ++timing_.samples;
  if (cycle_sec > std::min(current_->control_dt_, std::min(sensor_timeout_sec_, command_validity_ms_ / 1000.0)))
    ++timing_.timeouts;
  timing_.reference_total += reference_sec_;
  timing_.reference_max = std::max(timing_.reference_max, reference_sec_);
  timing_.policy_total += policy_sec_;
  timing_.policy_max = std::max(timing_.policy_max, policy_sec_);
  timing_.cycle_total += cycle_sec;
  timing_.cycle_max = std::max(timing_.cycle_max, cycle_sec);
  const auto bucket = [](double seconds) {
    return static_cast<std::size_t>(std::min(1000.0, std::max(0.0, seconds * 10000.0)));
  };
  ++timing_.reference_hist[bucket(reference_sec_)];
  ++timing_.policy_hist[bucket(policy_sec_)];
  ++timing_.cycle_hist[bucket(cycle_sec)];
  if (!success) {
    const double budget = std::min(current_->control_dt_, std::min(sensor_timeout_sec_, command_validity_ms_ / 1000.0));
    error += "; cycle_ms=" + std::to_string(cycle_sec * 1000.0) + " budget_ms=" + std::to_string(budget * 1000.0) +
             " input_age_ms=" + (input_stamp > 0 ? std::to_string((node_->now().nanoseconds() - input_stamp) * 1e-6) : "unavailable") +
             " reference_queries=" + std::to_string(reference_queries_);
  }
  if (trace) {
    trace->command_published = success;
    actor_sample_pub_->publish(std::move(trace));
  }
  return success;
}

void RLWbc::prepareCallback(const std::shared_ptr<robot_interfaces::srv::ControlWbcMotion::Request> request,
                            std::shared_ptr<robot_interfaces::srv::ControlWbcMotion::Response> response) {
  const auto started = std::chrono::steady_clock::now();
  response->motion_id = request->motion_id;
  if (request->command == robot_interfaces::srv::ControlWbcMotion::Request::STOP) {
#ifdef USE_RKNN
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || !current_ || request->request_id.empty() || request->request_id != posCmd_.source_id ||
        (!request->motion_id.empty() && request->motion_id != current_->motion_id_)) {
      response->message = "no matching active WBC execution";
      return;
    }
    if (!stop_speed15_) {
      response->message = "soft STOP unavailable; active WBC motion will complete normally";
      return;
    }
    if (!stopActorCompatible(*current_, stop_actor_.get())) {
      response->message = "soft STOP actor ABI mismatch; active WBC motion will complete normally";
      return;
    }
    if (stop_requested_at_ == SteadyClock::time_point{}) stop_requested_at_ = SteadyClock::now();
    response->success = true;
    response->motion_id = current_->motion_id_;
    response->message = "soft STOP queued";
#else
    response->message = "soft STOP is available in the RK3588 build";
#endif
    return;
  }
  if (request->command == robot_interfaces::srv::ControlWbcMotion::Request::CANCEL) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request->motion_id.compare(0, 2, "T_") == 0) {
      if (std::find(json_cancelled_ids_.begin(), json_cancelled_ids_.end(), request->motion_id) == json_cancelled_ids_.end())
        json_cancelled_ids_.push_back(request->motion_id);
      if (json_cancelled_ids_.size() > 256) json_cancelled_ids_.pop_front();
      const auto motion = motions_.find(request->motion_id);
      if (motion != motions_.end() && motion->second->json_reference_) motion->second->json_consumed_ = true;
    }
    if (!request->request_id.empty()) {
      if (std::find(cancelled_execution_ids_.begin(), cancelled_execution_ids_.end(), request->request_id) == cancelled_execution_ids_.end())
        cancelled_execution_ids_.push_back(request->request_id);
      if (cancelled_execution_ids_.size() > 256) cancelled_execution_ids_.pop_front();
      const bool matches_preparing = preparing_ && preparing_request_id_ == request->request_id;
      const bool matches_current = (active_ || prepared_) && posCmd_.source_id == request->request_id;
      if (!matches_preparing && !matches_current) {
        std::unique_lock<std::mutex> retired(loading_mutex_, std::try_to_lock);
        response->success = retired.owns_lock();
        response->message = "execution cancelled; waiting for any loader retirement";
        return;
      }
    }
    ++prepare_generation_;
    preparing_ = prepared_ = active_ = false;
    std::unique_lock<std::mutex> retired(loading_mutex_, std::try_to_lock);
    response->success = retired.owns_lock();
    response->message = response->success ? "WBC cancelled; loader retired" : "WBC cancellation pending loader retirement";
    return;
  }
  const bool reference_only =
      request->command == robot_interfaces::srv::ControlWbcMotion::Request::REFERENCE;
  if (request->command != robot_interfaces::srv::ControlWbcMotion::Request::START && !reference_only) {
    response->message = "unsupported WBC command";
    return;
  }
  if (request->request_id.empty() || request->request_id.size() > 32 ||
      !std::all_of(request->request_id.begin(), request->request_id.end(), [](unsigned char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
      })) {
    response->message = "a valid unique execution request_id is required";
    return;
  }
  // The executor callback is a non-realtime loader. Observation/active callbacks remain runnable.
  // A cancelled read can finish, but a new request cannot write the same spare slot until it does.
  std::unique_lock<std::mutex> loading_lock(loading_mutex_, std::try_to_lock);
  if (!loading_lock.owns_lock()) {
    response->message = "previous adapter load is still retiring";
    return;
  }
  Motion* next = nullptr;
  int slot;
  uint64_t generation;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (prepared_ && rclcpp::Time(posCmd_.valid_until) <= node_->now()) prepared_ = false;
    if (active_ || prepared_ || preparing_) {
      response->message = "a WBC motion is preparing, prepared or active";
      return;
    }
    if (std::find(cancelled_execution_ids_.begin(), cancelled_execution_ids_.end(), request->request_id) != cancelled_execution_ids_.end()) {
      response->message = "execution already cancelled";
      return;
    }
    const auto motion = motions_.find(request->motion_id);
    if (motion == motions_.end()) {
      response->message = "unknown WBC motion_id";
      return;
    }
    next = motion->second.get();
    if (reference_only && (next->json_reference_ || (lora_assets_ && lora_assets_->action(next->adapter_id_).json_only))) {
      response->message = "start reference query is only supported for fixed WBC motions";
      return;
    }
    if (lora_assets_ && lora_assets_->action(next->adapter_id_).json_only && !next->json_reference_) {
      response->message = "text tracking parameters require an admitted JSON reference";
      return;
    }
    if (next->json_reference_) {
      if (next->json_consumed_ || next->json_reference_->expired()) {
        response->message = "JSON reference already consumed/cancelled or expired";
        return;
      }
      next->json_consumed_ = true;  // A failed preparation cannot later replay this request.
    }
    slot = 1 - active_buffer_;
    generation = ++prepare_generation_;
    preparing_ = true;
    preparing_request_id_ = request->request_id;
  }
  std::string error;
  const auto load_started = std::chrono::steady_clock::now();
  const bool trace_prepare = reproTraceEnabled();
  if (trace_prepare)
    std::fprintf(stderr, "STOP_REPRO prepare_begin action=%s request=%s reference_only=%d cached=%d\n",
                 request->motion_id.c_str(), request->request_id.c_str(), reference_only,
                 next->reference_model_ != nullptr);
  try {
    initializeModel(*next);
    if (reference_only) {
      const auto reference = inferReferenceFrame(*next, next->first_reference_frame_);
      std::string mapping_file;
      if (!node_->get_parameter("mapping_file", mapping_file) || mapping_file.empty())
        throw std::runtime_error("fixed WBC start reference requires mapping_file");
      const auto limits = wbcJsonJointLimits(mapping_file, joint_names_);
      if (reference.joint_position.size() != kJointCount || !finiteVector(reference.joint_position))
        throw std::runtime_error("invalid fixed WBC start reference");
      // Only upper targets will be commanded before WBC; reject unsafe targets rather than clipping them.
      for (std::size_t j = 12; j < kJointCount; ++j)
        if (reference.joint_position[j] < limits[j].first || reference.joint_position[j] > limits[j].second)
          throw std::runtime_error("fixed WBC upper start reference exceeds joint limits: " + joint_names_[j]);
      response->joint_names = joint_names_;
      response->reference_positions.assign(reference.joint_position.begin(), reference.joint_position.end());
    }
    else if (lora_assets_) {
      lora_assets_->loadAdapter(lora_assets_->action(next->adapter_id_), adapter_buffers_[slot]);
      shared_policy_->stageResidentParameters(slot, lora_assets_->parameterInputs(adapter_buffers_[slot]));
    }
  } catch (const std::exception& exception) {
    error = exception.what();
  }
  const double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - load_started).count();
  if (trace_prepare)
    std::fprintf(stderr, "STOP_REPRO prepare_end action=%s request=%s ms=%.2f error=%s\n",
                 request->motion_id.c_str(), request->request_id.c_str(), load_ms, error.c_str());
  std::lock_guard<std::mutex> lock(mutex_);
  if (next->json_reference_ && std::find(json_cancelled_ids_.begin(), json_cancelled_ids_.end(), request->motion_id) !=
      json_cancelled_ids_.end() && generation == prepare_generation_) preparing_ = false;
  if (generation != prepare_generation_ || !preparing_) {
    response->message = "WBC preparation was cancelled";
    return;
  }
  preparing_ = false;
  const auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); };
  if (next->json_reference_ && next->json_reference_->expired())
    error = "JSON reference expired during preparation";
  if (!error.empty() || elapsed() >= prepare_timeout_sec_) {
    response->message = error.empty() ? "adapter load exceeded preparation budget" : error;
    RCLCPP_WARN(node_->get_logger(), "WBC prepare %s rejected: %s", request->motion_id.c_str(), response->message.c_str());
    return;
  }
  if (reference_only) {
    response->robot_cfg_path = next->robot_cfg_path_;
    response->success = true;
    response->message = "fixed WBC start reference ready; AMP remains in control";
    return;
  }
  // No inference is in flight while mutex_ is held. Never mutate the active adapter buffer.
  Motion* previous = current_;
  const int previous_slot = active_buffer_;
  const int previous_resident_slot = lora_assets_ ? shared_policy_->residentSlot() : -1;
  // Do allocating snapshots before committing the new device bindings.
  const auto previous_command = posCmd_;
  if (lora_assets_ && !shared_policy_->commitResidentParameters(slot)) {
    response->message = shared_policy_->lastError();
    RCLCPP_ERROR(node_->get_logger(), "WBC prepare %s rejected: %s", request->motion_id.c_str(), response->message.c_str());
    return;
  }
  // Keep the complete inactive motion state for rollback after first-frame failure.
  const auto previous_ila_history = ila_history_;
  ila_history_ = {};
  const auto previous_anchor = yaw_anchor_wxyz_;
  auto previous_states = std::move(state_history_);
  auto previous_actions = std::move(action_history_);
  const auto previous_timing = timing_;
  const bool previous_done = done_published_;
  current_ = next;
  posCmd_.source_id = request->request_id;
  active_buffer_ = slot;
  timing_ = TimingStats{};
  yaw_anchor_wxyz_ = {{1.0, 0.0, 0.0, 0.0}};
  RobotFrame initial_frame;
  std::vector<float> initial_actions;
  try {
    if (elapsed() < prepare_timeout_sec_ && captureFrame(initial_frame, nullptr, error, nullptr, &initial_actions)) {
      // Sensor/start validity is decided by the same captureFrame path for
      // ordinary and JSON motions. Only stale JSON payload matching is extra.
      if (current_->json_reference_) {
        const auto& initial = current_->json_reference_->start();
        for (std::size_t j = 0; j < kJointCount; ++j) {
          const float observed = initial_frame.joint_position[j] + current_->default_joint_positions_[j];
          if (std::abs(observed - initial[j]) > 0.15)
            throw std::runtime_error("robot pose changed since JSON generation");
        }
      }
      state_history_.assign(17, initial_frame);
      action_history_.assign(static_cast<std::size_t>(current_->previous_action_steps_), initial_actions);
      RCLCPP_DEBUG(node_->get_logger(), "[WBC history] request=%s seeded %d action frames from AMP targets",
                  request->request_id.c_str(), current_->previous_action_steps_);
      done_published_ = false;
      if (inferAndPublish(0.0, false, error) && elapsed() < prepare_timeout_sec_) {
        response->robot_cfg_path = current_->robot_cfg_path_;
        response->duration_sec = current_->duration();
        response->message = "WBC motion prepared";
        logTiming("prepare");
        if (elapsed() < prepare_timeout_sec_) {
          timing_ = TimingStats{};
          prepared_ = true;
          response->success = true;
          RCLCPP_DEBUG(node_->get_logger(), "WBC prepared action=%s generation=%llu slot=%d shared_context=%s %.2f ms load_pack=%.2f ms",
                      request->motion_id.c_str(), static_cast<unsigned long long>(generation), slot,
                      "reused", elapsed() * 1000.0, load_ms);
          return;
        }
        error = "preparation deadline after diagnostics";
      }
    }
  } catch (const std::exception& exception) {
    error = exception.what();
  }
  logTiming("prepare_failed");
  if (lora_assets_ && !shared_policy_->restoreResidentParameters(previous_resident_slot))
    error += "; " + shared_policy_->lastError();
  current_ = previous;
  active_buffer_ = previous_slot;
  ila_history_ = previous_ila_history;
  yaw_anchor_wxyz_ = previous_anchor;
  state_history_ = std::move(previous_states);
  action_history_ = std::move(previous_actions);
  timing_ = previous_timing;
  done_published_ = previous_done;
  posCmd_ = previous_command;
  response->message = "WBC pre-inference failed: " + (error.empty() ? std::string("preparation deadline") : error);
  RCLCPP_WARN(node_->get_logger(), "%s", response->message.c_str());
}

void RLWbc::activeCallback(const std_msgs::msg::String::ConstSharedPtr msg) {
  std::string request_id;
  bool active;
  try {
    if (msg->data.size() > 1024) return;
    const auto event = YAML::Load(msg->data);
    request_id = event["request_id"].as<std::string>();
    active = event["active"].as<bool>();
  } catch (const std::exception&) { return; }
  std::lock_guard<std::mutex> lock(mutex_);
  if (request_id.empty() || request_id != posCmd_.source_id || (!active_ && !prepared_)) return;
  if (!active)
  {
    ++prepare_generation_;
    preparing_ = false;
    if (active_) logTiming("deactivated");
    active_ = false;
    prepared_ = false;
    return;
  }
  // A late activation must not revive a cancelled or expired preparation.
  if (!prepared_ || rclcpp::Time(posCmd_.valid_until) <= node_->now())
  {
    prepared_ = false;
    RCLCPP_ERROR(node_->get_logger(), "Ignoring WBC activation without a fresh prepared command");
    return;
  }
#ifdef USE_RKNN
  resetSoftStop();
#endif
  motion_start_ = std::chrono::steady_clock::now();
  active_ = true;
  prepared_ = false;
}

void RLWbc::logTiming(const char* phase) {
  if (lora_assets_) {
    const auto stats = shared_policy_->residentStats();
    const double runs = static_cast<double>(std::max<std::uint64_t>(1, stats.runs));
    RCLCPP_DEBUG(node_->get_logger(),
        "WBC resident cumulative [%s]: contexts=%llu allocated_bytes=%llu layout_bytes=%llu "
        "prepares=%llu parameter_write_bytes=%llu converted_elements=%llu parameter_binds=%llu parameter_syncs=%llu "
        "commits=%llu rollbacks=%llu runs=%llu observation_syncs=%llu output_syncs=%llu "
        "pack_total_ms=%.3f commit_total_ms=%.3f; observation avg/max=%.3f/%.3f ms "
        "run_wait avg/max=%.3f/%.3f ms output avg/max=%.3f/%.3f ms",
        phase, static_cast<unsigned long long>(stats.context_initializations),
        static_cast<unsigned long long>(stats.allocated_bytes), static_cast<unsigned long long>(stats.layout_bytes),
        static_cast<unsigned long long>(stats.parameter_prepares), static_cast<unsigned long long>(stats.parameter_write_bytes),
        static_cast<unsigned long long>(stats.parameter_converted_elements),
        static_cast<unsigned long long>(stats.parameter_bind_calls), static_cast<unsigned long long>(stats.parameter_sync_calls),
        static_cast<unsigned long long>(stats.commits), static_cast<unsigned long long>(stats.rollbacks),
        static_cast<unsigned long long>(stats.runs), static_cast<unsigned long long>(stats.observation_sync_calls),
        static_cast<unsigned long long>(stats.output_sync_calls), stats.pack_ms, stats.commit_ms,
        stats.observation_ms / runs, stats.observation_max_ms, stats.execution_ms / runs, stats.execution_max_ms,
        stats.output_ms / runs, stats.output_max_ms);
    RCLCPP_DEBUG(node_->get_logger(),
        "WBC resident startup SDK memory: query_ret=%d weight_bytes=%llu internal_bytes=%llu dma_bytes=%llu "
        "(SDK DMA may include persistent I/O; do not add these totals)",
        stats.sdk_memory_query, static_cast<unsigned long long>(stats.sdk_weight_bytes),
        static_cast<unsigned long long>(stats.sdk_internal_bytes), static_cast<unsigned long long>(stats.sdk_dma_bytes));
  }
  if (!current_ || timing_.samples == 0) return;
  const double mean_ms = 1000.0 / static_cast<double>(timing_.samples);
  RCLCPP_DEBUG(node_->get_logger(),
              "WBC timing %s [%s]: samples=%llu, timeouts=%llu; "
              "reference avg/max=%.3f/%.3f ms, policy avg/max=%.3f/%.3f ms, cycle avg/max=%.3f/%.3f ms",
              current_->motion_id_.c_str(), phase,
              static_cast<unsigned long long>(timing_.samples), static_cast<unsigned long long>(timing_.timeouts),
              timing_.reference_total * mean_ms, timing_.reference_max * 1000.0,
              timing_.policy_total * mean_ms, timing_.policy_max * 1000.0,
              timing_.cycle_total * mean_ms, timing_.cycle_max * 1000.0);
  const auto percentile = [&](const std::array<uint64_t, 1001>& histogram, double fraction) {
    const auto rank = static_cast<uint64_t>(std::ceil(fraction * static_cast<double>(timing_.samples)));
    uint64_t cumulative = 0;
    for (std::size_t i = 0; i < histogram.size(); ++i) {
      cumulative += histogram[i];
      if (cumulative >= rank)
        return i == histogram.size() - 1 ? std::numeric_limits<double>::infinity() : (i + 1) * 0.1;
    }
    return std::numeric_limits<double>::infinity();
  };
  RCLCPP_DEBUG(node_->get_logger(),
      "WBC timing %s [%s]: histogram P95/P99 upper bounds (0.1 ms bins, inf means >=100 ms): "
      "reference=%.1f/%.1f policy=%.1f/%.1f cycle=%.1f/%.1f ms",
      current_->motion_id_.c_str(), phase,
      percentile(timing_.reference_hist, .95), percentile(timing_.reference_hist, .99),
      percentile(timing_.policy_hist, .95), percentile(timing_.policy_hist, .99),
      percentile(timing_.cycle_hist, .95), percentile(timing_.cycle_hist, .99));
}

void RLWbc::stateCallback(const robot_interfaces::msg::PolicyObservation::ConstSharedPtr msg) {
  const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  const double age = (node_->now().nanoseconds() - stamp_ns) * 1e-9;
  const bool valid = validatePolicyObservation(*msg, joint_names_, "WBC");
  std::lock_guard<std::mutex> lock(observation_mutex_);
  if (!valid || stamp_ns <= 0 || age < 0.0 || age > sensor_timeout_sec_ ||
      (observation_received_ && stamp_ns <= observation_stamp_ns_))
  {
    observation_received_ = false;
    return;
  }
  policy_observation_ = *msg;
  observation_received_at_ = std::chrono::steady_clock::now();
  observation_stamp_ns_ = stamp_ns;
  observation_received_ = true;
}

void RLWbc::publishDone(bool success, const char* reason, bool soft_stop) {
  if (done_published_) return;
  done_published_ = true;
  logTiming(reason);
  std_msgs::msg::String done;
  done.data = "{\"request_id\":\"" + posCmd_.source_id + "\",\"success\":" + (success ? "true" : "false") +
      (soft_stop ? ",\"soft_stop\":true}" : "}");
  done_pub_->publish(done);
  if (success)
    RCLCPP_DEBUG(node_->get_logger(), "WBC motion '%s' stopped: %s", current_->motion_id_.c_str(), reason);
  else
    RCLCPP_WARN(node_->get_logger(), "WBC motion '%s' stopped: %s", current_->motion_id_.c_str(), reason);
}

void RLWbc::runLoop() {
  while (loop_running_.load() && rclcpp::ok())
  {
    const auto started = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_)
      {
        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - motion_start_).count();
        const double duration = current_->duration();
        RobotFrame current_frame;
        std::array<double,4> current_orientation{};
        int64_t observation_stamp=0;
        std::string state_error;
        bool amp_return_requested;
        {
          std::lock_guard<std::mutex> observation_lock(observation_mutex_);
          amp_return_requested = !posCmd_.source_id.empty() && policy_observation_.amp_return_id == posCmd_.source_id;
        }
        bool soft_stop = false;
#ifdef USE_RKNN
        soft_stop = stop_requested_at_ != SteadyClock::time_point{};
#endif
        if (amp_return_requested && !soft_stop)
        {
          // Observe return intent independently of the execution callback waiting on this inference mutex.
          active_ = false;
          logTiming("AMP return requested");
        }
        else if (!captureFrame(current_frame, &current_orientation, state_error, &observation_stamp))
        {
          active_ = false;
          publishDone(false, state_error.c_str());
        }
        else if (elapsed >= duration && !soft_stop)
        {
          active_ = false;
          publishDone(true, "completed");
        }
        else
        {
          std::string error;
          bool deadline_miss = false;
#ifdef USE_RKNN
          if (soft_stop) updateSoftStop(elapsed,current_frame,current_orientation,observation_stamp);
#endif
          if (!inferAndPublish(elapsed, true, error, &deadline_miss))
          {
            if (deadline_miss && rclcpp::Time(posCmd_.valid_until) > node_->now())
            {
              RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                  "Discarding late WBC result; retrying without renewing the previous command: %s", error.c_str());
            }
            else
            {
              active_ = false;
              RCLCPP_ERROR(node_->get_logger(), "WBC inference failed: %s", error.c_str());
              publishDone(false, "runtime failure");
            }
          }
#ifdef USE_RKNN
          else if (soft_stop) advanceSoftStop();
#endif
        }
      }
    }
    finishPolicyCycle(started, 50);
  }
}
