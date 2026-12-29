import os

_PROC_FDS: dict[str, int] = {}


def _pread_proc(path: str, bufsize: int) -> str:
  for _ in range(2):
    fd = _PROC_FDS.get(path, -1)
    try:
      if fd < 0:
        fd = os.open(path, os.O_RDONLY | os.O_CLOEXEC)
        _PROC_FDS[path] = fd
      return os.pread(fd, bufsize, 0).decode()
    except OSError:
      if fd >= 0:
        try:
          os.close(fd)
        except OSError:
          pass
        _PROC_FDS.pop(path, None)
  with open(path) as f:
    return f.read()


class LinuxSystemStats:
  def __init__(self) -> None:
    self._last_cpu_times = self._read_cpu_times()

  @staticmethod
  def _read_cpu_times() -> dict[int, tuple[int, int]]:
    cpu_times = {}
    raw = _pread_proc('/proc/stat', 2048)
    lines = raw.splitlines()
    if len(raw) >= 2048 and lines and lines[-1].startswith('cpu'):
      with open('/proc/stat') as f:
        lines = list(f)
    for line in lines:
      if not line.startswith('cpu'):
        break
      name, *values = line.split()
      if not name[3:].isdigit():
        continue

      times = [int(value) for value in values]
      idle = sum(times[3:5])
      total = sum(times[:8])
      cpu_times[int(name[3:])] = (idle, total)
    return cpu_times

  def cpu_usage_percent(self) -> list[float]:
    current_cpu_times = self._read_cpu_times()
    usage = []
    for cpu, (idle, total) in sorted(current_cpu_times.items()):
      last_times = self._last_cpu_times.get(cpu)
      if last_times is None:
        usage.append(0.)
        continue

      last_idle, last_total = last_times
      idle_delta = idle - last_idle
      total_delta = total - last_total
      if idle_delta < 0 or total_delta <= 0:
        usage.append(0.)
      else:
        usage.append(max(0., min(100., 100. * (total_delta - idle_delta) / total_delta)))

    self._last_cpu_times = current_cpu_times
    return usage

  @staticmethod
  def memory_usage_percent() -> float:
    memory = {}
    for line in _pread_proc('/proc/meminfo', 512).splitlines():
      key, value, *_ = line.split()
      if key in ('MemTotal:', 'MemAvailable:'):
        memory[key] = int(value)
        if len(memory) == 2:
          break
    if len(memory) < 2:
      with open('/proc/meminfo') as f:
        for line in f:
          key, value, *_ = line.split()
          if key in ('MemTotal:', 'MemAvailable:'):
            memory[key] = int(value)
            if len(memory) == 2:
              break

    total = memory['MemTotal:']
    return max(0., min(100., 100. * (total - memory['MemAvailable:']) / total))
