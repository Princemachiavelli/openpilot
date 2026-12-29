"""Zero-latency cross-process Adreno 630 GPU TDMA synchronization via /dev/shm + Linux futex.

modeld signals `mark_gpu_busy()` right before GPU submission and `mark_gpu_idle()` immediately
after `copy_outputs()` returns (before CPU post-processing and capnp/msgq publish, saving
~1.5-2.0 ms vs subscribing to `modelV2`).

dmonitoringmodeld calls `wait_for_idle_window()` before submitting GPU work (and between
chunks when `NIXPILOT_DM_GPU_CHUNKED=1`):
- Instant 0 ms fallback if modeld is absent, offroad, or stale (> stale_s).
- Instant dispatch if modeld is idle and finished within `fresh_window_s` (default 2.0 ms).
- Otherwise sleeps on a cross-process Linux futex (`FUTEX_WAIT`) until modeld's next
  GPU-done edge (~50 us wakeup latency) or `max_wait_s` expires.
"""
from __future__ import annotations

import ctypes
import errno
import mmap
import os
import platform
import sys
import time

DEFAULT_SHM_PATH = "/dev/shm/nixpilot_modeld_gpu_tdma"
_SHM_SIZE = 64

_FUTEX_WAIT = 0  # shared across processes (do NOT set FUTEX_PRIVATE_FLAG)
_FUTEX_WAKE = 1
_SYS_FUTEX = {
  "x86_64": 202,
  "amd64": 202,
  "aarch64": 98,
  "arm64": 98,
}.get(platform.machine().lower())


class _Timespec(ctypes.Structure):
  _fields_ = [("tv_sec", ctypes.c_long), ("tv_nsec", ctypes.c_long)]


_LIBC = None
if sys.platform == "linux" and _SYS_FUTEX is not None:
  try:
    _LIBC = ctypes.CDLL(None, use_errno=True)
    _LIBC.syscall.restype = ctypes.c_long
  except OSError:
    _LIBC = None


class ModelGpuTdma:
  """Shared-memory futex channel for modeld -> dmonitoringmodeld GPU TDMA scheduling."""

  def __init__(self, path: str = DEFAULT_SHM_PATH):
    self.path = path
    self._fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o666)
    try:
      os.chmod(path, 0o666)
    except OSError:
      pass
    if os.fstat(self._fd).st_size < _SHM_SIZE:
      os.ftruncate(self._fd, _SHM_SIZE)
    self._mm = mmap.mmap(self._fd, _SHM_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
    self._seq = ctypes.c_uint32.from_buffer(self._mm, 0)
    self._flags = ctypes.c_uint32.from_buffer(self._mm, 4)
    self._done_ns = ctypes.c_uint64.from_buffer(self._mm, 8)
    self._start_ns = ctypes.c_uint64.from_buffer(self._mm, 16)
    self._last_dur_ns = ctypes.c_uint64.from_buffer(self._mm, 24)
    self._seq_addr = ctypes.addressof(self._seq)

  @classmethod
  def open_default(cls) -> ModelGpuTdma | None:
    path = os.getenv("NIXPILOT_GPU_TDMA_SHM", DEFAULT_SHM_PATH)
    try:
      return cls(path)
    except OSError:
      return None

  def close(self) -> None:
    # Release ctypes buffer references before closing mmap
    self._seq = None  # type: ignore[assignment]
    self._flags = None  # type: ignore[assignment]
    self._done_ns = None  # type: ignore[assignment]
    self._start_ns = None  # type: ignore[assignment]
    self._last_dur_ns = None  # type: ignore[assignment]
    if self._mm is not None:
      self._mm.close()
      self._mm = None  # type: ignore[assignment]
    if self._fd >= 0:
      os.close(self._fd)
      self._fd = -1

  def _futex_wake(self, count: int = 1) -> None:
    if _LIBC is not None and _SYS_FUTEX is not None:
      _LIBC.syscall(
        ctypes.c_long(_SYS_FUTEX),
        ctypes.c_void_p(self._seq_addr),
        ctypes.c_int(_FUTEX_WAKE),
        ctypes.c_uint32(count),
        ctypes.c_void_p(0),
        ctypes.c_void_p(0),
        ctypes.c_uint32(0),
      )

  def _futex_wait(self, expected_seq: int, timeout_ns: int) -> None:
    if timeout_ns <= 0:
      return
    if _LIBC is not None and _SYS_FUTEX is not None:
      ts = _Timespec(timeout_ns // 1_000_000_000, timeout_ns % 1_000_000_000)
      rc = _LIBC.syscall(
        ctypes.c_long(_SYS_FUTEX),
        ctypes.c_void_p(self._seq_addr),
        ctypes.c_int(_FUTEX_WAIT),
        ctypes.c_uint32(expected_seq),
        ctypes.byref(ts),
        ctypes.c_void_p(0),
        ctypes.c_uint32(0),
      )
      if rc == 0 or ctypes.get_errno() in (errno.EAGAIN, errno.EINTR, errno.ETIMEDOUT):
        return
    time.sleep(min(0.0005, timeout_ns * 1e-9))

  def snapshot(self) -> tuple[int, int, int, int, int]:
    """Consistent seqlock read: (seq, flags, done_ns, start_ns, last_dur_ns)."""
    for _ in range(8):
      s1 = self._seq.value
      flags = self._flags.value
      done_ns = self._done_ns.value
      start_ns = self._start_ns.value
      dur_ns = self._last_dur_ns.value
      if s1 == self._seq.value:
        return s1, flags, done_ns, start_ns, dur_ns
    return self._seq.value, self._flags.value, self._done_ns.value, self._start_ns.value, self._last_dur_ns.value

  def reset_idle(self) -> None:
    self._flags.value = 0

  def mark_gpu_busy(self) -> None:
    self._start_ns.value = time.monotonic_ns()
    self._flags.value = 1

  def mark_gpu_idle(self) -> None:
    now_ns = time.monotonic_ns()
    start_ns = self._start_ns.value
    self._done_ns.value = now_ns
    if start_ns > 0 and now_ns >= start_ns:
      self._last_dur_ns.value = now_ns - start_ns
    self._flags.value = 0
    self._seq.value = (self._seq.value + 1) & 0xFFFFFFFF
    self._futex_wake(4)

  def wait_for_idle_window(
    self,
    fresh_window_s: float = 0.002,
    max_wait_s: float = 0.060,
    stale_s: float = 0.250,
    require_next_edge: bool = False,
  ) -> tuple[bool, int]:
    """Wait for the start of a post-modeld GPU idle window.

    Returns (waited, done_ns). Never stalls if modeld is absent or stale.
    """
    fresh_ns = int(max(0.0, fresh_window_s) * 1e9)
    stale_ns = int(max(0.0, stale_s) * 1e9)
    now_ns = time.monotonic_ns()
    seq, flags, done_ns, start_ns, _ = self.snapshot()

    if flags == 0:
      if done_ns == 0 or (now_ns - done_ns) >= stale_ns:
        return False, done_ns
      if (not require_next_edge) and 0 <= (now_ns - done_ns) <= fresh_ns:
        return False, done_ns
    else:
      if start_ns > 0 and (now_ns - start_ns) >= stale_ns:
        return False, done_ns

    start_seq = seq
    deadline_ns = now_ns + int(max(0.0, max_wait_s) * 1e9)
    while True:
      rem_ns = deadline_ns - time.monotonic_ns()
      if rem_ns <= 0:
        return True, done_ns
      self._futex_wait(seq, rem_ns)
      now_ns = time.monotonic_ns()
      seq, flags, done_ns, start_ns, _ = self.snapshot()
      if seq != start_seq and flags == 0:
        return True, done_ns
      if (not require_next_edge) and flags == 0 and done_ns > 0 and 0 <= (now_ns - done_ns) <= fresh_ns:
        return True, done_ns
      if flags == 1 and start_ns > 0 and (now_ns - start_ns) >= stale_ns:
        return True, done_ns
