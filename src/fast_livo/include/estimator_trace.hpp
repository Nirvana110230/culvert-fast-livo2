#pragma once

#include "common_lib.h"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>

namespace estimator_trace {
inline bool enabled()
{
  static const bool active = std::getenv("FAST_LIVO2_ESTIMATOR_TRACE") != nullptr;
  return active;
}

struct Window {
  double begin = std::numeric_limits<double>::quiet_NaN();
  double end = begin;
  double min_step = begin;
  double max_step = begin;
  double integrated = 0;
  std::size_t steps = 0;

  void add(double dt)
  {
    min_step = steps ? std::min(min_step, dt) : dt;
    max_step = steps ? std::max(max_step, dt) : dt;
    integrated += dt;
    ++steps;
  }
};

// The mapper and offline reader process measurements on one thread.
inline Window window;
inline std::size_t update_index = 0;

inline void record(double stamp, const char* stage, const StatesGroup& state,
                   std::size_t imu_count = 0, std::size_t lidar_voxels = 0,
                   std::size_t visual_voxels = 0, std::size_t matches = 0,
                   std::size_t accepted_visual_steps = 0)
{
  static std::ofstream output = [] {
    std::ofstream file("estimator_trace.csv");
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << "index,stamp_s,stage,prop_begin_s,prop_end_s,imu_count,imu_steps,"
            "min_imu_dt_s,max_imu_dt_s,integrated_dt_s,lidar_voxels,visual_voxels,"
            "matches,visual_steps,x,y,z,qx,qy,qz,qw,vx,vy,vz,gx,gy,gz,"
            "bgx,bgy,bgz,bax,bay,baz,inv_expo,cov_asym_max";
    for (int i = 0; i < DIM_STATE; ++i) file << ",var_" << i;
    file << '\n';
    return file;
  }();
  const Eigen::Quaterniond orientation(state.rot_end);
  output << std::setprecision(15) << update_index << ',' << stamp << ',' << stage
         << ',' << window.begin << ',' << window.end << ',' << imu_count << ',' << window.steps
         << ',' << window.min_step << ',' << window.max_step << ',' << window.integrated
         << ',' << lidar_voxels << ',' << visual_voxels << ',' << matches << ',' << accepted_visual_steps;
  for (const auto* vector : {&state.pos_end, &state.vel_end, &state.gravity, &state.bias_g, &state.bias_a}) {
    for (int i = 0; i < 3; ++i) output << ',' << (*vector)[i];
    if (vector == &state.pos_end) {
      for (int i = 0; i < 4; ++i) output << ',' << orientation.coeffs()[i];
    }
  }
  output << ',' << state.inv_expo_time << ','
         << (state.cov - state.cov.transpose()).cwiseAbs().maxCoeff();
  for (int i = 0; i < DIM_STATE; ++i) output << ',' << state.cov(i, i);
  output << '\n';
}
}  // namespace estimator_trace
