#include "rl_controller_wbc.h"
#include "stop_delivery_specials.h"

#include <algorithm>
#include <cmath>

namespace {
// Leave room for Speed10 RKNN, reply decoding, and a WBC tick to consume the plan.
constexpr double kSpeed10PlanWindowSeconds = .22;
constexpr double kStopWindowSeconds = 8.;
constexpr double kGateWindowSeconds = .32;
constexpr double kExtendedGateWindowSeconds = .48;
constexpr auto kUnloadedSwingGrace = std::chrono::milliseconds(120);
constexpr double kTilt70Cosine = .3420201433;
constexpr double kTilt15Cosine = .9659258263;
constexpr std::size_t kHistory = 8;
}

StopReferenceFp16::Row RLWbc::packStopReference(const ReferenceFrame& frame) {
  StopReferenceFp16::Row row{};
  std::copy(frame.root_position.begin(),frame.root_position.end(),row.begin());
  std::copy(frame.root_orientation.begin(),frame.root_orientation.end(),row.begin()+3);
  std::copy(frame.joint_position.begin(),frame.joint_position.end(),row.begin()+7);
  return row;
}

void RLWbc::rememberStopReference(const ReferenceFrame& frame) {
  stop_history_.push_back(packStopReference(frame));
  if (stop_history_.size()>kHistory) stop_history_.pop_front();
}

void RLWbc::initializeSoftStop() {
  const std::string root=std::string(LEGGED_POLICY_PATH)+"/l0_v5/";
  const auto load_tracker = [&](const std::string& name) {
    const std::string tracker=root+"stop_tracker_sonic800_"+name+"/";
    auto actor=std::make_unique<Motion>();
    loadConfig(*actor,tracker+"rl_config.yaml");
    actor->model_=std::make_unique<InferenceModel>(tracker+"model/actor.rknn");
    bindActor(*actor,*actor->model_,true);
    std::vector<std::size_t> sizes{actor->policy_->inputElements(0),actor->policy_->inputElements(1)};
    const std::vector<float> zero(std::max(sizes[0],sizes[1]),0.f);
    if (!actor->policy_->run({zero.data(),zero.data()},sizes))
      throw std::runtime_error("STOP tracker warmup: "+actor->policy_->lastError());
    for (float value : actor->policy_->output(actor->output_index_))
      if (!std::isfinite(value)) throw std::runtime_error("STOP tracker warmup produced a nonfinite action");
    return actor;
  };
  try {
    stop_actor_=load_tracker("035000");
    RCLCPP_INFO(node_->get_logger(),"Soft STOP reference tracking actor: Sonic800 035000");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(),
                 "Soft STOP tracker unavailable; WBC motions will run to normal completion (%s)",e.what());
    return;
  }
  try {
    stop_kneeling_actor_=load_tracker("73983");
    RCLCPP_INFO(node_->get_logger(),"Soft STOP kneeling and deep squat rise tracking actor: Sonic800 73983");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(),"Sonic800 73983 kneeling STOP tracker unavailable (%s)",e.what());
  }
  try {
    stop_speed15_=std::make_shared<StopSpeed15>(root+"stop_speed15_fp16",joint_names_);
    RCLCPP_INFO(node_->get_logger(),"Soft STOP Speed10 RKNN FP16 enabled with shared recovery");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(),
                 "Speed10 soft STOP unavailable; WBC motions will run to normal completion (%s)",e.what());
  }
}

bool RLWbc::stopActorCompatible(const Motion& motion, const Motion* tracker) {
  // Keep the current command gains and preserve the measured and commanded histories.
  return tracker && tracker->default_joint_positions_==motion.default_joint_positions_ &&
      tracker->action_scale_==motion.action_scale_ && tracker->kps_==motion.kps_ &&
      tracker->kds_==motion.kds_;
}

void RLWbc::resetSoftStop() {
  active_stop_actor_=nullptr;
  stop_requested_at_ = {};
  stop_plan_started_ = {};
  stop_gate_started_ = {};
  stop_gate_sampled_ = {};
  stop_anchor_ = stop_boundary_ = stop_support_ = -1;
  stop_tick_ = 0;
  stop_gate_good_ = 0;
  stop_gate_stamp_ = 0;
  stop_gate_released_ = false;
  stop_freeze_preview_ = false;
  stop_rows_.clear();
  stop_history_.clear();
}

void RLWbc::advanceSoftStop() {
  if (done_published_ || stop_rows_.empty() || stop_tick_+1>=stop_rows_.size()) return;
  if (!stop_gate_released_ && stop_boundary_==static_cast<int>(stop_tick_)) return;
  ++stop_tick_;
}

void RLWbc::updateSoftStop(double& elapsed, const RobotFrame& state,
                          const std::array<double,4>& orientation, int64_t stamp) {
  if (done_published_) return;
  const auto now=SteadyClock::now();
  const auto return_to_amp = [&](const char* reason) {
    RCLCPP_INFO(node_->get_logger(),"Soft STOP %s; requesting a fresh zero-command AMP result",reason);
    publishDone(true,reason,true);
  };
  const auto resume_wbc = [&](const char* reason) {
    // Planning held the original reference at its entry frame. Resume from that time.
    if (stop_plan_started_ != SteadyClock::time_point{}) {
      motion_start_ += now-stop_plan_started_;
      elapsed=std::chrono::duration<double>(now-motion_start_).count();
    }
    resetSoftStop();
    RCLCPP_WARN(node_->get_logger(),"Soft STOP %s; continuing original WBC motion until completion",reason);
  };
  if (-state.projected_gravity[2]<kTilt70Cosine) {
    return_to_amp("tilt exceeded STOP replay envelope");
    return;
  }
  if (std::chrono::duration<double>(now-stop_requested_at_).count()>=kStopWindowSeconds) {
    return_to_amp("8 second observation window elapsed");
    return;
  }
  const auto observation = [&] {
    StopSpeed15::Observation packet{};
    packet.imu=orientation;
    packet.gyro=state.angular_velocity;
    std::copy_n(state.joint_velocity.begin(),21,packet.velocity.begin());
    for (int j=0;j<21;++j)
      packet.joints[j]=state.joint_position[j]+current_->default_joint_positions_[j];
    return packet;
  };

  if (stop_anchor_<0) {
    stop_anchor_ = std::min(current_->reference_num_frames_-1,
        current_->first_reference_frame_ + static_cast<int>(
            std::max(0.,elapsed-current_->start_hold_sec_)/current_->control_dt_));
    if (!stop_speed15_) { resume_wbc("decoder unavailable"); return; }
    try {
      if (stop_future_.valid()) {
        if (stop_future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
          resume_wbc("previous decoder request still running");
          return;
        }
        try { (void)stop_future_.get(); } catch (const std::exception&) {}
      }
      if (stop_gate_future_.valid()) {
        if (stop_gate_future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
          resume_wbc("previous gate observation still running");
          return;
        }
        try { (void)stop_gate_future_.get(); } catch (const std::exception&) {}
      }
      StopReferenceFp16::Entry entry{};
      for (int slot=0;slot<3;++slot)
        entry[slot]=packStopReference(inferReferenceFrame(stop_anchor_+slot-1));
      const stop_delivery::Specials specials(current_->motion_id_,stop_anchor_);
      const double left_knee=state.joint_position[3]+current_->default_joint_positions_[3];
      const double right_knee=state.joint_position[9]+current_->default_joint_positions_[9];
      const bool box_braking=specials.boxBraking();
      stop_freeze_preview_=specials.freezePreview(
          entry,state.projected_gravity,state.angular_velocity,left_knee,right_knee);
      bool stationary=-state.projected_gravity[2]>.985;
      for (const auto omega : state.angular_velocity) stationary &= std::abs(omega)<.25f;
      const auto& stand=stop_speed15_->standingJoints();
      for (int j=0;j<12;++j)
        stationary &= std::abs(state.joint_velocity[j])<.20f &&
            std::abs(state.joint_position[j]+current_->default_joint_positions_[j]-stand[j])<=.12 &&
            std::abs(entry[1][7+j]-stand[j])<=.12 && std::abs(entry[2][7+j]-entry[0][7+j])<=.0008;
      stop_plan_started_=now;
      stop_future_=std::async(std::launch::async,[decoder=stop_speed15_,entry,packet=observation(),
          stationary,box_braking,motion_id=current_->motion_id_,reference_frame=stop_anchor_] {
        return decoder->plan(entry,packet,stationary,box_braking,motion_id,reference_frame);
      });
      RCLCPP_INFO(node_->get_logger(),"Soft STOP request=%s reference=%d stationary=%d",
                  posCmd_.source_id.c_str(),stop_anchor_,stationary);
    } catch (const std::exception& error) {
      RCLCPP_WARN(node_->get_logger(),"Soft STOP planning failed (%s)",error.what());
      resume_wbc("planning unavailable");
    }
    return;
  }

  if (stop_rows_.empty()) {
    const double seconds=std::chrono::duration<double>(now-stop_plan_started_).count();
    const double window=kSpeed10PlanWindowSeconds;
    if (!stop_future_.valid()) {
      resume_wbc("planning unavailable");
      return;
    }
    if (stop_future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      if (seconds>=window) {
        RCLCPP_WARN(node_->get_logger(),"Soft STOP plan still pending for reference=%d after %.2f ms",
                    stop_anchor_,seconds*1000.);
        resume_wbc("planning deadline exceeded");
      }
      return;
    }
    try {
      auto plan=stop_future_.get();
      if (seconds>=window) {
        RCLCPP_WARN(node_->get_logger(),"Soft STOP plan for reference=%d arrived after %.2f ms",
                    stop_anchor_,seconds*1000.);
        resume_wbc("planning deadline exceeded");
        return;
      }
      if (plan.rows.empty()) throw std::runtime_error("empty STOP output");
      const bool rise_tracker=plan.kneeling_tracker;
      const auto* tracker=rise_tracker ? stop_kneeling_actor_.get() : stop_actor_.get();
      if (!stopActorCompatible(*current_,tracker)) {
        resume_wbc("selected STOP tracker unavailable or incompatible");
        return;
      }
      stop_rows_=std::move(plan.rows);
      active_stop_actor_=tracker;
      stop_boundary_=plan.boundary;
      stop_support_=plan.support_side;
      const bool yoga_gate=stop_boundary_>=0 && stop_delivery::Specials(current_->motion_id_,stop_anchor_).yogaGate();
      stop_gate_speed_=yoga_gate ? .30 : plan.gate_speed;
      stop_gate_ticks_=yoga_gate ? 1 : plan.gate_ticks;
      stop_gate_released_=stop_boundary_<0;
      stop_tick_=0;
      RCLCPP_INFO(node_->get_logger(),"Soft STOP accepted %zu frames, path=%s, speed=%.2fx, gate=%d, ready=%.2f ms, tracker=Sonic800 %s%s",
                  stop_rows_.size(),plan.path.c_str(),plan.timing_factor,stop_boundary_,seconds*1000.,
                  rise_tracker ? "73983" : "035000",
                  yoga_gate ? ", yoga swing gate" : "");
    } catch (const std::exception& error) {
      RCLCPP_WARN(node_->get_logger(),"Soft STOP planner failed (%s)",error.what());
      resume_wbc("planning unavailable");
    }
    return;
  }

  if (stop_tick_+1>=stop_rows_.size()) {
    return_to_amp("reference reached last frame");
    return;
  }
  if (stop_gate_released_ || stop_boundary_!=static_cast<int>(stop_tick_)) return;
  if (stop_gate_started_==SteadyClock::time_point{}) stop_gate_started_=now;
  const stop_delivery::Specials specials(current_->motion_id_,stop_anchor_);
  const bool long_box_transfer=specials.extendTransfer(stop_boundary_);
  const double waited=std::chrono::duration<double>(now-stop_gate_started_).count();
  try {
    // Consume the last fresh reply before expiring the window that admitted its sample.
    if (stop_gate_future_.valid() &&
        stop_gate_future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      const bool ready=stop_gate_future_.get();
      const bool fresh=now-stop_gate_sampled_<=std::chrono::milliseconds(40);
      stop_gate_good_=ready && fresh ? stop_gate_good_+1 : 0;
      if (stop_gate_good_>=stop_gate_ticks_) {
        stop_gate_released_=true;
        RCLCPP_INFO(node_->get_logger(),"Soft STOP swing gate released at frame=%zu after %.2f ms",
                    stop_tick_,std::chrono::duration<double,std::milli>(now-stop_gate_started_).count());
        return;
      }
    }
    if (waited>=kGateWindowSeconds) {
      double angular_speed_sq=0.;
      for (const auto omega : state.angular_velocity) angular_speed_sq+=omega*omega;
      const bool calm_pause=-state.projected_gravity[2]>kTilt15Cosine && angular_speed_sq<.65*.65;
      if (waited>=kExtendedGateWindowSeconds || !(long_box_transfer || calm_pause)) {
        return_to_amp("swing preparation timed out");
        return;
      }
    }
    if (stop_gate_future_.valid()) return;
    if (stamp<=stop_gate_stamp_) return;
    stop_gate_stamp_=stamp;
    stop_gate_sampled_=now;
    const auto boundary=stop_rows_[stop_boundary_];
    const bool yoga_gate=specials.yogaGate();
    const bool allow_unloaded_swing=!yoga_gate && now-stop_gate_started_>=kUnloadedSwingGrace;
    const bool allow_settled_mismatch=!yoga_gate && waited>=kGateWindowSeconds;
    stop_gate_future_=std::async(std::launch::async,[decoder=stop_speed15_,data=observation(),
                                    boundary,side=stop_support_,speed=stop_gate_speed_,
                                    yoga_gate,allow_unloaded_swing,allow_settled_mismatch] {
      return decoder->ready(boundary,data,boundary,side,speed,yoga_gate,allow_unloaded_swing,
                            allow_settled_mismatch);
    });
  } catch (const std::exception& error) {
    RCLCPP_WARN(node_->get_logger(),"Soft STOP gate evaluation failed (%s)",error.what());
    return_to_amp("swing observations unavailable");
  }
}
