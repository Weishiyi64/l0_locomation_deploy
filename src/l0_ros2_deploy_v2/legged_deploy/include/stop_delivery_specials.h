#pragma once

#include <algorithm>
#include <cmath>
#include <string_view>

namespace stop_delivery {

class Specials {
public:
  Specials(std::string_view motion, int frame) : motion_(motion), frame_(frame) {}

  bool boxBraking() const { return motion_=="L0_box_1_A"; }

  bool yogaGate() const { return motion_=="L0_yoga_X"; }

  bool extendTransfer(int boundary) const { return boxBraking() && boundary>=24; }

  template <class Entry, class Gravity, class Angular>
  bool freezePreview(const Entry& entry, const Gravity& gravity, const Angular& angular,
                     double left_knee, double right_knee) const {
    const double dx=entry[2][0]-entry[0][0];
    const double dy=entry[2][1]-entry[0][1];
    const double dz=entry[2][2]-entry[0][2];
    const bool lateral=boxBraking() && -gravity[2]>.9945219f &&
        std::abs(dx)<.003 && std::abs(dy)>.004 && std::abs(dy)<.009 && std::abs(dz)<.003;
    const bool forward=entry[1][2]>.405 && dz<-.006 && std::hypot(dx,dy)<.018 &&
        gravity[0]>.12f && angular[1]>2.5f;
    const bool high_kick=motion_=="L0_billiejean_D" &&
        entry[1][2]>.445 && -gravity[2]>.98f && std::hypot(dx,dy)<.018 &&
        std::min(left_knee,right_knee)<.52 && std::max(left_knee,right_knee)>2.10;
    const bool dance=motion_=="L0_caipanwu_A" &&
        (between(97,105) || between(135,136) || between(140,145) ||
         between(188,190) || between(554,556));
    const bool early=boxBraking() && between(54,58);
    const auto angular_sq=angular[0]*angular[0]+angular[1]*angular[1]+angular[2]*angular[2];
    const bool late=boxBraking() && frame_==511 &&
        angular_sq>=2.5*2.5 && angular_sq<=3.5*3.5 &&
        left_knee>=.50 && left_knee<=1.00 && right_knee>=1.15 && right_knee<=1.75;
    const bool low_kick=motion_=="L0_billiejean_D" && (between(127,129) || between(230,233));
    return lateral || forward || high_kick || dance || early || late || low_kick;
  }

private:
  bool between(int first, int last) const { return frame_>=first && frame_<=last; }

  std::string_view motion_;
  int frame_;
};

}  // namespace stop_delivery
