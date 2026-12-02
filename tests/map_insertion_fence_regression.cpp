#include "map_insertion_fence.h"

#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace map_insertion_fence;

void runAssertions()
{
  Fence off;
  assert(off.checkMotion(1.0, Stage::Prediction, false, std::nan("")));
  assert(off.acceptLio(1.0, 0));
  assert(off.canWriteVisual());

  bool rejected_config = false;
  try { Fence invalid({true, 0.0, 0.3, 8}); }
  catch (const std::invalid_argument&) { rejected_config = true; }
  assert(rejected_config);

  Fence healthy({true, 0.8, 0.3, 8});
  assert(healthy.status() == Status::Initialized);
  assert(!healthy.canWriteVisual());
  assert(healthy.checkMotion(1.0, Stage::Prediction, true, 0.8));
  assert(healthy.acceptLio(1.0, 12));
  assert(healthy.status() == Status::Normal);
  assert(healthy.canWriteVisual());
  assert(!healthy.acceptLio(1.1, 7));
  assert(healthy.status() == Status::Degenerate);
  assert(!healthy.canWriteVisual());
  assert(healthy.acceptLio(1.2, 8));
  assert(healthy.canWriteVisual());

  assert(!healthy.acceptLio(10.0, 0));
  assert(!healthy.acceptLio(10.1, 7));
  assert(!healthy.acceptLio(10.3, 1));
  assert(healthy.status() == Status::Untrusted);
  assert(healthy.reason() == Reason::MatchTimeout);
  assert(healthy.firstTrustLossTime() == 10.3);
  assert(!healthy.acceptLio(10.4, 99));
  assert(!healthy.canWriteVisual());

  for (auto stage : {Stage::Prior, Stage::Prediction, Stage::Lio, Stage::Vio})
  {
    Fence invalid({true, 0.8, 0.3, 8});
    assert(!invalid.checkMotion(1.0, stage, false, 0.2));
    assert(invalid.status() == Status::Diverged);
    assert(invalid.reason() == Reason::NonFinite);
    assert(invalid.failureStage() == stage);
    assert(!invalid.acceptLio(1.1, 999));
  }

  Fence speed({true, 0.8, 0.3, 8});
  assert(!speed.checkMotion(12.5, Stage::Vio, true, .81));
  assert(speed.status() == Status::Diverged);
  assert(speed.reason() == Reason::ExcessiveSpeed);
  assert(speed.failureStage() == Stage::Vio);
  assert(speed.firstTrustLossTime() == 12.5);
  assert(!speed.checkMotion(12.6, Stage::Prediction, true, .3));

  Fence bad_time({true, .8, .3, 8});
  assert(!bad_time.checkMotion(std::numeric_limits<double>::infinity(), Stage::Prediction, true, .1));
  assert(bad_time.reason() == Reason::InvalidTimestamp);
}

int main(int argc, char** argv)
{
  if (argc == 1) {
    runAssertions();
    return 0;
  }
  if (argc != 3) return 2;
  Fence study({true, std::stod(argv[1]), std::stod(argv[2]), 1});
  double stamp, speed;
  bool finite_state;
  std::size_t matches;
  std::string tag;
  std::cout << "stamp_s,stage,status,reason,write_allowed,first_trust_loss_s\n" << std::setprecision(17);
  while (std::cin >> stamp >> tag >> finite_state >> speed >> matches) {
    const Stage stage = tag == "LIO" ? Stage::Lio : tag == "VIO" ? Stage::Vio : Stage::Prediction;
    const bool motion_permitted = study.checkMotion(stamp, stage, finite_state, speed);
    const bool write = motion_permitted && (stage == Stage::Lio ? study.acceptLio(stamp, matches)
                                                              : stage == Stage::Vio && study.canWriteVisual());
    std::cout << stamp << ',' << name(stage) << ',' << name(study.status()) << ',' << name(study.reason())
              << ',' << write << ',' << study.firstTrustLossTime() << '\n';
  }
  return std::cin.eof() ? 0 : 3;
}
