"""Finds open lines between the device and the harness box, from pandaStates only.

The box ties CAN0 (car) and CAN2 (camera) together while its relay is closed, so both must get the same frames.
If only one does, the fault is between the box and the device, not in the car.
"""
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert

PandaType = log.PandaState.PandaType
SafetyModel = car.CarParams.SafetyModel

OK = "ok"
NO_SIGNALS = "12V is good, but all signal lines are open. This is probably a charging cable."
RELAY_OPEN = "The relay line (SBU1) is open between the device and the harness box."
CAR_CAN_OPEN = "The car CAN lines (CAN0) are open between the device and the harness box."
CAMERA_CAN_OPEN = "The camera CAN lines (CAN2) are open between the device and the harness box."
NO_CAN = "There is no CAN data with the ignition on. The cause is the cable or the car harness."

# SBU voltages with the 1.8V pull-up of the comma 3X and four. Measured on a four: relay 0.1V, ignition 0.3V, open 1.8V
RELAY_MAX_V = 0.2
IGNITION_MAX_V = 0.5
OPEN_MIN_V = 1.5
HARNESS_MIN_MV = 9000  # below this, the device has power from USB and not from a harness

LINES_STABLE_S = 5.
NO_CAN_S = 10.
CAN_GOOD_FRAMES = 100
CAN_OPEN_FRAMES = 500  # frames on one bus, with none on the other


def check_lines(ps) -> str | None:
  # don't use harnessStatus: with only the relay line open, the panda takes the ignition line for it
  low = min(ps.sbu1Voltage, ps.sbu2Voltage)
  if low < RELAY_MAX_V:
    return OK
  if low < IGNITION_MAX_V:
    return RELAY_OPEN
  if low > OPEN_MIN_V and ps.voltage > HARNESS_MIN_MV:
    return NO_SIGNALS
  return None


class HarnessCheck:
  def __init__(self):
    self.result: str | None = None
    self.lines: str | None = None
    self.lines_t = 0.
    self.can_start: tuple[float, int, int] | None = None

  def update(self, ps, t: float) -> str | None:
    """Returns the result when it changes, else None"""
    result = self._check(ps, t)
    if result is None or result == self.result:
      return None
    self.result = result
    return result

  def _check(self, ps, t: float) -> str | None:
    # the SBU voltages are only read, and the buses only tied together, while the relay is closed
    relay_closed = ps.safetyModel in (SafetyModel.silent, SafetyModel.noOutput, SafetyModel.elm327)
    lines = check_lines(ps) if relay_closed and ps.pandaType in (PandaType.tres, PandaType.cuatro) else None
    if lines != self.lines:
      self.lines, self.lines_t = lines, t
      self.can_start = None

    if lines != OK:
      return lines if t - self.lines_t >= LINES_STABLE_S else None
    return self._check_can(ps, t)

  def _check_can(self, ps, t: float) -> str | None:
    # power save turns off all buses but one
    if ps.powerSaveEnabled or not (ps.ignitionLine or ps.ignitionCan):
      self.can_start = None
      return None

    # canState is per CAN controller, and a flipped cable swaps the controllers of CAN0 and CAN2
    car_rx, camera_rx = ps.canState0.totalRxCnt, ps.canState2.totalRxCnt
    if ps.harnessStatus == log.PandaState.HarnessStatus.flipped:
      car_rx, camera_rx = camera_rx, car_rx

    if self.can_start is None or car_rx < self.can_start[1] or camera_rx < self.can_start[2]:
      self.can_start = (t, car_rx, camera_rx)
    start_t, car_start, camera_start = self.can_start
    car_rx -= car_start
    camera_rx -= camera_start

    if min(car_rx, camera_rx) >= CAN_GOOD_FRAMES:
      return OK
    if car_rx == 0 and camera_rx >= CAN_OPEN_FRAMES:
      return CAR_CAN_OPEN
    if camera_rx == 0 and car_rx >= CAN_OPEN_FRAMES:
      return CAMERA_CAN_OPEN
    if car_rx == camera_rx == 0 and t - start_t >= NO_CAN_S:
      return NO_CAN
    return None


def set_harness_alert(params: Params, result: str) -> None:
  # The alert is persistent: changing the cable cuts the power, and the next good result must know about the fault
  had_fault = params.get("Offroad_HarnessConnection") is not None
  fault = result != OK
  if fault or had_fault:
    cloudlog.event("harness check", result=result, error=fault)
    set_offroad_alert("Offroad_HarnessConnection", fault, extra_text=result)
    set_offroad_alert("Offroad_HarnessConnectionGood", not fault)
