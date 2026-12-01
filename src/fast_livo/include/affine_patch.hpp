#pragma once
#include <Eigen/Core>
#include <cmath>

namespace affine_patch {
// Eliminate additive brightness and a positive reference-to-current contrast gain.
// The reference is held fixed during each pyramid-level direct alignment.
inline bool gate(const float* ref, const float* cur, int n, float& sse) {
  double mr = 0., mc = 0.;
  for (int k = 0; k < n; ++k) { mr += ref[k]; mc += cur[k]; }
  mr /= n;
  mc /= n;
  double rr = 0., cc = 0., rc = 0.;
  for (int k = 0; k < n; ++k) {
    const double a = ref[k] - mr, b = cur[k] - mc;
    rr += a*a; cc += b*b; rc += a*b;
  }
  // At least one quarter of observed intensity variation explained by the reference.
  // A sub-quantization-variance patch is inadequate to fit a local gain.
  if (!(rr > n/12. && cc > n/12. && rc > 0. && rc*rc >= .25*rr*cc)) return false;
  sse = static_cast<float>(std::max(0., cc - rc*rc/rr));
  return true;
}

inline bool project(const float* ref, int n, int first, Eigen::VectorXd& residual,
                    Eigen::MatrixXd& jacobian, float& cost) {
  auto r = residual.segment(first,n);
  auto j = jacobian.block(first,0,n,6);
  double mean = 0.;
  for (int k = 0; k < n; ++k) mean += ref[k];
  mean /= n;
  const double rmean = r.mean();
  const Eigen::Matrix<double,1,6> jmean = j.colwise().mean();
  Eigen::Matrix<double,1,6> slope_j = Eigen::Matrix<double,1,6>::Zero();
  double energy = 0., slope_r = 0.;
  for (int k = 0; k < n; ++k) {
    const double v = ref[k] - mean;
    energy += v*v;
    slope_r += v*(r[k]-rmean);
    slope_j.noalias() += v*j.row(k);
  }
  // r = cur - ref. A fitted gain of 1+slope_r/energy must be positive.
  if (!(energy > n/12. && energy+slope_r > 0.)) {
    r.setZero();
    j.setZero();
    cost = 0.f;
    return false;
  }
  slope_r /= energy;
  slope_j /= energy;
  for (int k = 0; k < n; ++k) {
    const double v = ref[k] - mean;
    r[k] -= rmean + v*slope_r;
    j.row(k) -= jmean + v*slope_j;
  }
  cost = static_cast<float>(r.squaredNorm());
  return true;
}
} // namespace affine_patch
