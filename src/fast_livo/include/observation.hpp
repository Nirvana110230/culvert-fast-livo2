#pragma once
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <vector>
#include <algorithm>

// One row per estimator event. H excludes the prior and uses the final
// linearization used for covariance, including when a later trial is rejected.
namespace observation {
using Matrix = Eigen::Matrix<double,6,6>;
struct Event {
  double stamp = 0, rms = NAN, q50 = NAN, q90 = NAN, depth_sum = 0;
  int visible = 0, candidates = 0, tested = 0, accepted = 0, pixels = 0, steps = 0, level = -1;
  int rejected_low_support = 0, rejected_patches = 0;
  std::array<int,9> cells{};
  Matrix info = Matrix::Zero();
  Eigen::Matrix3d linear_rotation = Eigen::Matrix3d::Identity();
};
inline Event event;
inline bool muted() { static const bool flag = std::getenv("STUDY_MUTE_VISION") != nullptr; return flag; }

inline void capturePhoto(const Eigen::VectorXd& z, const std::vector<unsigned char>& used,
                         int patch, int level, int iteration, int frame) {
  // One deterministic pixel per valid patch for descriptive absolute quantiles.
  std::vector<double> sample;
  for (size_t i=0; i<used.size(); ++i) if (used[i])
    sample.push_back(std::abs(z(i*patch + ((i*17+frame*13)%patch))));
  std::sort(sample.begin(),sample.end());
  if (!sample.empty()) {
    event.q50=sample[(sample.size()-1)/2];
    event.q90=sample[(sample.size()-1)*9/10];
  }
}
template<class S> void write(char mode, const S& before, const S& after, double elapsed_ms) {
  static std::ofstream csv = []{
    std::ofstream f("observations.csv");
    f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<"stamp_s,kind,visible_visits,candidates,tested,accepted,rows,steps,level,rms,abs_p50_sample,abs_p90_sample,depth_sum,ms";
    for(int i=0;i<9;++i) f<<",cell"<<i;
    f<<",dx,dy,dz,drx,dry,drz,x,y,z,qx,qy,qz,qw";
    for(auto prefix:{"h","p0","p1"}) for(int i=0;i<6;++i) for(int j=i;j<6;++j) f<<','<<prefix<<i<<j;
    f<<",rejected_low_support,rejected_patches";
    f<<'\n'; return f;
  }();
  auto& e=event;
  csv<<std::fixed<<std::setprecision(9)<<e.stamp<<','<<mode<<std::defaultfloat<<std::setprecision(8)
     <<','<<e.visible<<','<<e.candidates<<','<<e.tested<<','<<e.accepted<<','<<e.pixels<<','<<e.steps<<','<<e.level
     <<','<<e.rms<<','<<e.q50<<','<<e.q90<<','<<e.depth_sum<<','<<elapsed_ms;
  for(auto n:e.cells) csv<<','<<n;
  Eigen::Vector3d dp=after.pos_end-before.pos_end;
  Eigen::AngleAxisd rotation(after.rot_end*before.rot_end.transpose());
  Eigen::Vector3d dr=rotation.axis()*rotation.angle();
  for(auto v:{dp,dr,Eigen::Vector3d(after.pos_end)}) for(int i=0;i<3;++i) csv<<','<<v[i];
  Eigen::Quaterniond q(after.rot_end); for(int i=0;i<4;++i) csv<<','<<q.coeffs()[i];
  // Native right body rotation and additive world translation -> [world rad, world m].
  auto world=[](const Matrix& m,const Eigen::Matrix3d& r)->Matrix {
    Matrix basis=Matrix::Identity(); basis.topLeftCorner<3,3>()=r;
    return basis*m*basis.transpose();
  };
  for(const Matrix& m:{world(e.info,e.linear_rotation),world(before.cov.template topLeftCorner<6,6>(),before.rot_end),
                      world(after.cov.template topLeftCorner<6,6>(),after.rot_end)})
    for(int i=0;i<6;++i) for(int j=i;j<6;++j) csv<<','<<m(i,j);
  csv<<','<<e.rejected_low_support<<','<<e.rejected_patches;
  csv<<'\n';
}
}

