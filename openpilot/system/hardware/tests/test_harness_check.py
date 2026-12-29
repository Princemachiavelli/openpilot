from openpilot.cereal import log
from openpilot.common.params import ParamKeyFlag, Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.hardware.harness_check import CAMERA_CAN_OPEN, CAR_CAN_OPEN, NO_CAN, NO_SIGNALS, OK, RELAY_OPEN, HarnessCheck, set_harness_alert

DT = 0.1
RELAY, IGNITION, OPEN = 0.10, 0.30, 1.81  # volts, measured on a comma four


def run(check=None, sbu1=IGNITION, sbu2=RELAY, can0=100, can2=100, seconds=15., **kwargs):
  """Results of a constant state. can0 and can2 are frames per update on each CAN controller"""
  check = check or HarnessCheck()
  results = []
  for i in range(int(seconds / DT)):
    ps = log.PandaState.new_message(**({"pandaType": "cuatro", "safetyModel": "noOutput", "harnessStatus": "normal", "voltage": 12000,
                                        "sbu1Voltage": sbu1, "sbu2Voltage": sbu2, "ignitionLine": True} | kwargs))
    ps.canState0.totalRxCnt = 1000 + i * can0
    ps.canState2.totalRxCnt = 1000 + i * can2
    result = check.update(ps.as_reader(), i * DT)
    if result is not None:
      results.append(result)
  return results


class TestHarnessCheck(OpenpilotTestCase):
  def test_good(self):
    for panda in ("tres", "cuatro"):
      assert run(pandaType=panda) == [OK]
    assert run(sbu1=RELAY, sbu2=IGNITION, harnessStatus="flipped") == [OK]

  def test_open_lines(self):
    assert run(sbu1=OPEN, sbu2=OPEN, harnessStatus="notConnected", ignitionLine=False) == [NO_SIGNALS]
    # the panda reports the wrong orientation and no ignition here
    assert run(sbu1=IGNITION, sbu2=OPEN, harnessStatus="flipped", ignitionLine=False) == [RELAY_OPEN]

  def test_open_can(self):
    assert run(can0=0) == [CAR_CAN_OPEN]
    assert run(can2=0) == [CAMERA_CAN_OPEN]
    assert run(can0=0, can2=0) == [NO_CAN]
    flipped = {"sbu1": RELAY, "sbu2": IGNITION, "harnessStatus": "flipped"}
    assert run(can0=0, **flipped) == [CAMERA_CAN_OPEN]
    assert run(can2=0, **flipped) == [CAR_CAN_OPEN]

  def test_no_result(self):
    # car off, also with only the always-on bus awake
    assert run(sbu1=OPEN, ignitionLine=False, powerSaveEnabled=True, can2=0) == []
    assert run(powerSaveEnabled=True, can2=0) == []
    # relay open: the buses are separate and the voltages are old
    assert run(safetyModel="subaru", can2=0) == []
    assert run(safetyModel="subaru", sbu1=OPEN, sbu2=OPEN) == []
    # power from USB on a desk
    assert run(sbu1=OPEN, sbu2=OPEN, voltage=5000) == []
    # other voltage levels
    assert run(pandaType="redPanda", sbu1=OPEN, sbu2=OPEN) == []
    # short disconnect
    assert run(sbu1=OPEN, sbu2=OPEN, seconds=3.) == []

  def test_result_only_on_change(self):
    check = HarnessCheck()
    assert run(check, can2=0) == [CAMERA_CAN_OPEN]
    assert run(check, can2=0) == []
    assert run(check) == [OK]

  def test_alert(self):
    params = Params()

    def shown():
      return [params.get(k) is not None for k in ("Offroad_HarnessConnection", "Offroad_HarnessConnectionGood")]

    set_harness_alert(params, OK)
    assert shown() == [False, False]
    set_harness_alert(params, NO_SIGNALS)
    assert shown() == [True, False]
    assert params.get("Offroad_HarnessConnection")["extra"] == NO_SIGNALS
    # the fault stays through a power cycle, and the good result then replaces it
    params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
    assert shown() == [True, False]
    set_harness_alert(params, OK)
    assert shown() == [False, True]
