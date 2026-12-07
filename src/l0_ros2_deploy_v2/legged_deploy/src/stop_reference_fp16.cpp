#include "stop_reference_fp16.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
constexpr std::size_t kMaximumFrames = 400;
constexpr double kStep = .14;
constexpr double kBounds[12][2] = {
  {-2.618,1.047},{-.349,1.745},{-1.047,1.047},{0,2.35619449},{-.6981317,.87266463},{-.436,.436},
  {-2.618,1.047},{-1.745,.349},{-1.047,1.047},{0,2.35619449},{-.6981317,.87266463},{-.436,.436}
};

Eigen::Quaterniond quaternion(const StopReferenceFp16::Row& row) {
  const Eigen::Quaterniond q(row[3], row[4], row[5], row[6]);
  if (!q.coeffs().allFinite() || q.norm() < 1e-9)
    throw std::runtime_error("STOP invalid root quaternion");
  return q.normalized();
}

void copyQuaternion(StopReferenceFp16::Row& row, const Eigen::Quaterniond& q) {
  row[3] = q.w();
  row[4] = q.x();
  row[5] = q.y();
  row[6] = q.z();
}
}  // namespace

StopReferenceFp16::Plan StopReferenceFp16::boundRows(std::vector<Row>& base, int count,
                                                       double max_projection, int boundary) {
  if (base.empty() || base.size()>kMaximumFrames || boundary>=static_cast<int>(base.size()))
    throw std::runtime_error("STOP invalid reference size");
  for (auto& row : base) {
    if (!std::all_of(row.begin(),row.end(),[](double v){return std::isfinite(v);}))
      throw std::runtime_error("STOP nonfinite composed reference");
    copyQuaternion(row,quaternion(row));
    for (int j=0; j<12; ++j) {
      const double bounded = std::clamp(row[7+j],kBounds[j][0],kBounds[j][1]);
      max_projection=std::max(max_projection,std::abs(bounded-row[7+j]));
      row[7+j]=bounded;
    }
  }
  const int count_full=static_cast<int>(base.size());
  Plan result{{base.front()},count,max_projection,0.};
  for (int i=1; i<count_full; ++i) {
    const auto& a = base[i-1];
    const auto& b = base[i];
    double step = 0.;
    for (int j=7; j<28; ++j) step = std::max(step,std::abs(b[j]-a[j]));
    result.max_joint_step = std::max(result.max_joint_step,step);
    const auto room = kMaximumFrames-result.rows.size()-static_cast<std::size_t>(count_full-i-1);
    // Use spare frames for speed repair. A large speed diagnostic still yields a plan.
    const int divisions = step > .14001 ?
        static_cast<int>(std::min<double>(room,std::ceil(step/kStep))) : 1;
    for (int k=1; k<divisions; ++k) {
      const double t = static_cast<double>(k)/divisions;
      Row row;
      for (int j=0; j<28; ++j) row[j] = a[j]+t*(b[j]-a[j]);
      copyQuaternion(row,quaternion(a).slerp(t,quaternion(b)).normalized());
      result.rows.push_back(row);
    }
    if (i==boundary) result.boundary=static_cast<int>(result.rows.size());
    result.rows.push_back(b);
  }
  return result;
}
