#pragma once

#include <array>
#include <string>
#include <sys/types.h>
#include <vector>

#include "stop_reference_fp16.h"

class StopSpeed15 {
 public:
  struct Observation {
    std::array<double, 4> imu;
    std::array<float, 3> gyro;
    std::array<float, 21> joints;
    std::array<float, 21> velocity;
  };

  StopSpeed15(const std::string& folder, const std::vector<std::string>& names);
  ~StopSpeed15();
  StopSpeed15(const StopSpeed15&) = delete;
  StopSpeed15& operator=(const StopSpeed15&) = delete;

  StopReferenceFp16::Plan plan(const StopReferenceFp16::Entry& entry, const Observation& observation,
                               bool stationary, bool box_braking,
                               const std::string& motion_id, int reference_frame);
  bool ready(const StopReferenceFp16::Row& command, const Observation& observation,
             const StopReferenceFp16::Row& boundary, int support, double speed_limit,
             bool yoga_gate, bool allow_unloaded_swing, bool allow_settled_mismatch);
  const std::array<double,21>& standingJoints() const { return stand_; }

 private:
  void close();
  std::string exchange(const std::string& request, int timeout_ms);
  std::string receive(int timeout_ms);
  int fd_{-1};
  pid_t pid_{-1};
  std::array<double,21> stand_{};
};
