import functools
import os

API = 3              # the jetlink.openpilot API this adapter is written to
OWNER = 'jetlinkd'   # manager's name for the gadget owner


def _adapter_class():
  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """Stock openpilot 0.11 adapter with early-warp VisionIPC camera clients."""

    @classmethod
    def owner_config(cls):
      from dataclasses import replace
      cfg = super().owner_config()
      if pp := os.environ.get('PYTHONPATH'):
        base = cfg.env.get('PYTHONPATH', '')
        full = pp if not base or base in pp.split(os.pathsep) else f'{base}{os.pathsep}{pp}'
        cfg = replace(cfg, env={**cfg.env, 'PYTHONPATH': full})
      return cfg

    def camera_clients(self):
      import time
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      available = VisionIpcClient.available_streams('camerad', False)
      if not available:
        return None
      kinds = [VisionStreamType.VISION_STREAM_WIDE_ROAD]
      if VisionStreamType.VISION_STREAM_NARROW_ROAD in available:
        kinds.insert(0, VisionStreamType.VISION_STREAM_NARROW_ROAD)
      clients = [VisionIpcClient('camerad', kind, True) for kind in kinds]
      end = time.monotonic() + 5.0
      for client in clients:
        while not client.connect(False):
          if time.monotonic() > end:
            return None
          time.sleep(0.05)
      return clients[0], clients[-1]

  return Adapter


def adapter():
  return _adapter_class()()


def owner_config():
  return _adapter_class().owner_config()


def main():
  _adapter_class().main()


def link_on() -> bool:
  """The Jetlink setting, read as a file, so it works with no jetlink at all."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT') or ('/data/params' if os.path.isfile('/AGNOS') else
                                           os.path.expanduser(f'~/.comma{prefix}/params'))
  try:
    with open(os.path.join(root, os.environ.get('OPENPILOT_PREFIX', 'd'), 'JetlinkLink')) as f:
      return f.read().strip() not in ('', '0')
  except OSError:
    return False


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


class _NoJetlink:
  """The hooks with no usable jetlink checkout: the link off on every one."""
  def __init__(self, why): self._why = why
  def should_run(self, started, params, CP): return False
  def status(self): return None
  def reason(self): return self._why if link_on() else None
  def prepare(self, chestnut): return False
  def attach(self, model, small, cam_w, cam_h): return model
  def handed_over(self, model): return False
  def state(self, model): return 'none'
  def shutdown_step(self, should_shutdown, reason=''): return should_shutdown
  def runtime(self): return None
  def swap_events(self, tick_s): return None


@functools.cache
def hooks():
  """What every hook line calls, one per process. Never raises."""
  try:
    from jetlink.openpilot.hooks import Hooks
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    try:
      from jetlink.openpilot.hooks import Off
    except Exception:
      return _NoJetlink(f"jetlink is missing: {e}")
    return Off(str(e), link_on=link_on)


def should_run(started, params, CP) -> bool:
  return hooks().should_run(started, params, CP)
