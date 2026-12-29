#include <cassert>

#include "selfdrive/pandad/pandad.h"
#include "common/swaglog.h"
#include "common/util.h"
#include "common/hardware/hw.h"

int main(int argc, char *argv[]) {
  LOGW("starting pandad");

  if (!Hardware::PC()) {
    int err;
    err = util::set_realtime_priority(55);
    assert(err == 0);
    // Prefer isolated Gold Core 4 (co-located with fused_controlsd/card for L2 cache locality);
    // fall back to Silver Core 3 when starting offroad while big cores 4-7 are offlined.
    if (util::set_core_affinity({4}) != 0) {
      err = util::set_core_affinity({3});
      assert(err == 0);
    }
  }

  std::string serial = (argc > 1) ? argv[1] : "";
  pandad_main_thread(serial);
  return 0;
}
