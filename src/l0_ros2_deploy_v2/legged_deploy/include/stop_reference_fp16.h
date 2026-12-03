#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "rknn_model.h"

class StopReferenceFp16 {
public:
  using Row = std::array<double, 28>;
  using Entry = std::array<Row, 3>;
  struct Plan {
    std::vector<Row> rows;
    int decoder_frames;
    double max_leg_projection;
    double max_joint_step;
    int boundary{-1};
    int support_side{-1};
    double gate_speed{.14};
    int gate_ticks{3};
    std::string path{"v2000"};
    double timing_factor{1.};
    bool kneeling_tracker{false};
  };

  StopReferenceFp16(const std::string& model, const std::string& profile,
                    const std::vector<std::string>& joint_names);
  Plan plan(Entry entry, bool stationary);
  static Plan boundRows(std::vector<Row>& base, int decoder_frames, double max_projection,
                        int boundary = -1);
  const std::array<double, 21>& standingJoints() const { return stand_; }

private:
  RknnModel decoder_;
  std::array<double, 21> stand_{};
  std::array<float, 21> target_{};
  int first_, last_, requested_, motion_, length_;
};
