#include <cassert>
#include <cstdlib>
#include <cstring>
#include <malloc.h>
#include <sys/mman.h>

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
    const char *memlock_env = std::getenv("NIXPILOT_RT_MEMLOCK");
    if (memlock_env != nullptr && std::strcmp(memlock_env, "1") == 0) {
      mallopt(M_TRIM_THRESHOLD, -1);
      mallopt(M_TOP_PAD, 1024 * 1024);
      mallopt(M_MMAP_THRESHOLD, 256 * 1024);
      if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        LOGW("pandad: mlockall failed (RLIMIT_MEMLOCK?)");
      }
      volatile char stack_touch[128 * 1024];
      for (size_t i = 0; i < sizeof(stack_touch); i += 4096) stack_touch[i] = 0;
    }
  }

  std::string serial = (argc > 1) ? argv[1] : "";
  pandad_main_thread(serial);
  return 0;
}
