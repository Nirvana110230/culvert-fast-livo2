#include "affine_patch.hpp"
#include <Eigen/QR>
#include <array>
#include <iostream>

int main() {
  constexpr int n = 64;
  std::array<float,n> ref{}, cur{};
  Eigen::MatrixXd model(n,2), j(n,7);
  Eigen::VectorXd observed(n);
  for (int k=0; k<n; ++k) {
    ref[k] = 25.f + (k*k % 97);
    cur[k] = 18.f + 1.3f*ref[k] + 2.f*std::sin(.31*k);
    model.row(k) << 1.,ref[k];
    observed[k] = cur[k];
    for (int c=0;c<6;++c) j(k,c)=std::cos(.37*k+.21*c)+.002*k*c;
    j(k,6)=0.;
  }
  float initial = 0.f;
  if (!affine_patch::gate(ref.data(),cur.data(),n,initial)) return 1;
  Eigen::VectorXd residual = observed - model.col(1);
  const Eigen::MatrixXd unprojected = j;
  float projected = 0.f;
  if (!affine_patch::project(ref.data(),n,0,residual,j,projected)) return 2;
  const auto qr = model.colPivHouseholderQr();
  auto fit = [&](const Eigen::VectorXd& obs) -> Eigen::VectorXd {
    return obs - model*qr.solve(obs);
  };
  const double rerr = (residual-fit(observed)).cwiseAbs().maxCoeff();
  double jerr = 0.;
  for (int c=0;c<6;++c) {
    const double eps = 1.e-4;
    const Eigen::VectorXd delta = eps*unprojected.col(c);
    const Eigen::VectorXd central = (fit(observed+delta)-fit(observed-delta))/(2.*eps);
    jerr = std::max(jerr,(central-j.col(c)).cwiseAbs().maxCoeff());
  }
  const double cost_error = std::abs(initial-projected);
  std::cout << "max_residual_error=" << rerr << " max_pose_column_error=" << jerr
            << " gate_solver_SSE_difference=" << cost_error << "\n";
  return (rerr<1.e-9 && jerr<1.e-7 && cost_error<1.e-3) ? 0 : 3;
}
