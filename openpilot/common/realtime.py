"""Utilities for reading real time clocks and keeping soft real time constraints."""
import ctypes
import gc
import os
import sys
import time

from setproctitle import getproctitle

from openpilot.common.moving_average import MovingAverage
from openpilot.common.hardware import PC


# time step for each process
DT_CTRL = 0.01  # controlsd
DT_MDL = 0.05  # model
DT_HW = 0.5  # hardwared and manager
DT_DMON = 0.25  # driver monitoring (4 Hz decimated on mainline Adreno 630)


class Priority:
  # Isolated Kryo Gold cores (isolcpus=4,5,6,7 on mainline):
  # - Core 4: pandad = 55, fused_controlsd / card / selfdrived / controlsd = 53
  # - Core 5: nixpilot-ui = 40
  # - Core 6: camerad = 54, plannerd & radard = 51
  # - Core 7: modeld = 54
  # Silver cores 0-1: IRQs (irqaffinity=0-1) + system.slice; Silver cores 2-3: CFS estimators & encoderd
  CTRL_LOW = 51  # plannerd & radard

  # Core 4 control loop
  CTRL_HIGH = 53


def drop_realtime() -> None:
  if sys.platform == 'linux' and not PC:
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))


def set_core_affinity(cores: list[int]) -> None:
  if sys.platform == 'linux' and not PC:
    os.sched_setaffinity(0, cores)


def config_realtime_process(cores: int | list[int], priority: int) -> None:
  gc.disable()
  if sys.platform == 'linux' and not PC:
    if priority > 0:
      os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
    else:
      os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  c = cores if isinstance(cores, list) else [cores, ]
  set_core_affinity(c)
  if priority > 0 and os.getenv("NIXPILOT_RT_MEMLOCK") == "1":
    harden_realtime_memory()


def harden_realtime_memory(prefault_stack_kb: int = 128, lock_pages: bool = False) -> dict[str, bool]:
  """Suppress glibc mmap/trim churn and prefault stack to avoid page faults & TLB shootdowns.

  `lock_pages` defaults to False for Python daemons: on 3.6 GB comma four with 0 swap,
  mlockall(MCL_CURRENT|MCL_FUTURE) across modeld/fused_controlsd/plannerd pins ~775 MB
  unevictable (89% RAM used), starving page cache and tripping openpilot's 90% Low Memory Alert.
  """
  status = {"mallopt": False, "mlockall": False, "prefault": False}
  if sys.platform != "linux":
    return status
  try:
    libc = ctypes.CDLL(None, use_errno=True)
    # glibc mallopt constants: M_TRIM_THRESHOLD=-1, M_TOP_PAD=-2, M_MMAP_THRESHOLD=-3
    if hasattr(libc, "mallopt"):
      libc.mallopt.argtypes = [ctypes.c_int, ctypes.c_int]
      libc.mallopt.restype = ctypes.c_int
      ok_trim = libc.mallopt(-1, -1) != 0
      ok_pad = libc.mallopt(-2, 1024 * 1024) != 0
      ok_mmap = libc.mallopt(-3, 256 * 1024) != 0
      status["mallopt"] = ok_trim and ok_pad and ok_mmap
    # Linux mlockall(MCL_CURRENT=1 | MCL_FUTURE=2) — opt-in only (used by tiny C++ pandad, not Python)
    if lock_pages and hasattr(libc, "mlockall"):
      libc.mlockall.argtypes = [ctypes.c_int]
      libc.mlockall.restype = ctypes.c_int
      status["mlockall"] = libc.mlockall(1 | 2) == 0
  except OSError:
    pass

  if prefault_stack_kb > 0:
    buf = bytearray(prefault_stack_kb * 1024)
    for off in range(0, len(buf), 4096):
      buf[off] = 1
    status["prefault"] = True
  return status


def demote_to_background_cores(cores: list[int] | None = None) -> None:
  """Drop a helper thread off an RT Gold core onto Silver CFS housekeeping cores (CPUs 2-3)."""
  if sys.platform != "linux" or PC:
    return
  try:
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  except OSError:
    pass
  try:
    ncpus = os.cpu_count() or 0
    target = cores if cores is not None else ([2, 3] if ncpus >= 4 else None)
    if target:
      os.sched_setaffinity(0, target)
  except OSError:
    pass


class Ratekeeper:
  def __init__(self, rate: float, print_delay_threshold: float | None = 0.0) -> None:
    """Rate in Hz for ratekeeping. print_delay_threshold must be nonnegative."""
    self._interval = 1. / rate
    self._print_delay_threshold = print_delay_threshold
    self._frame = 0
    self._remaining = 0.0
    self._process_name = getproctitle()
    self._last_monitor_time = -1.
    self._next_frame_time = -1.

    self.avg_dt = MovingAverage(100)
    self.avg_dt.add_value(self._interval)

  @property
  def frame(self) -> int:
    return self._frame

  @property
  def remaining(self) -> float:
    return self._remaining

  @property
  def lagging(self) -> bool:
    expected_dt = self._interval * (1 / 0.9)
    return self.avg_dt.get_average() > expected_dt

  # Maintain loop rate by calling this at the end of each loop
  def keep_time(self) -> bool:
    lagged = self.monitor_time()
    if self._remaining > 0:
      time.sleep(self._remaining)
    return lagged

  # Monitors the cumulative lag, but does not enforce a rate
  def monitor_time(self) -> bool:
    if self._last_monitor_time < 0:
      self._next_frame_time = time.monotonic() + self._interval
      self._last_monitor_time = time.monotonic()

    prev = self._last_monitor_time
    self._last_monitor_time = time.monotonic()
    self.avg_dt.add_value(self._last_monitor_time - prev)

    lagged = False
    now = time.monotonic()
    remaining = self._next_frame_time - now
    if remaining < -self._interval:
      # more than a frame behind (e.g. a stall): resync instead of running catch-up frames back-to-back
      self._next_frame_time = now + self._interval
    else:
      self._next_frame_time += self._interval
    if self._print_delay_threshold is not None and remaining < -self._print_delay_threshold:
      print(f"{self._process_name} lagging by {-remaining * 1000:.2f} ms")
      lagged = True
    self._frame += 1
    self._remaining = remaining
    return lagged
