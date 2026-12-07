#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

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
    std::string path;
    double timing_factor{1.};
    bool kneeling_tracker{false};
  };

  static Plan boundRows(std::vector<Row>& base, int decoder_frames, double max_projection,
                        int boundary = -1);
};
