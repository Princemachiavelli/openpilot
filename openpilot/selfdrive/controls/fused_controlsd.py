#!/usr/bin/env python3
"""Opt-in fused single-process 100 Hz control daemon (`NIXPILOT_FUSED_CONTROLS=1`).

Runs `card` -> `selfdrived` -> `controlsd` -> `card.controls_update()` sequentially inside
one core-4 RT process so:
- Zero 1-tick (`~6.7 ms`) `carControl -> sendcan` pipeline bubble (emits `sendcan` from THIS tick's `carControl`)
- Zero inter-process `poll()` wakeups / core-4 RT preemption jitter (`p95` double-tick spikes eliminated)
- 100% identical openpilot/opendbc safety logic (`Car`, `SelfdriveD`, `Controls`) and `msgq` topics
  (`carState`, `carOutput`, `carParams`, `radarTracks`, `selfdriveState`, `onroadEvents`,
   `controlsState`, `carControl`, `sendcan`).
- Composes directly with `NIXPILOT_NATIVE_CONTROLS=1` (Fix 4 Rust control kernel).
"""

import os
import threading
import time

from openpilot.cereal import log
from openpilot.common.realtime import config_realtime_process, Priority
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.card import Car, REPLAY, can_list_to_can_capnp
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

EventName = log.OnroadEvent.EventName


class FusedControlsDaemon:
  def __init__(self, car_inst: Car | None = None, sd_inst: SelfdriveD | None = None, ctrl_inst: Controls | None = None) -> None:
    # Order matters: Car writes CarParams to Params, which SelfdriveD and Controls read on init.
    self.car = car_inst if car_inst is not None else Car()
    self.sd = sd_inst if sd_inst is not None else SelfdriveD()
    self.ctrl = ctrl_inst if ctrl_inst is not None else Controls()
    self.ticks = 0
    self.native_subaru_cc = None
    if os.getenv("NIXPILOT_NATIVE_SUBARU_CAN") == "1":
      try:
        from openpilot.selfdrive.controls.native_controls import NativeSubaruAngleController
        if NativeSubaruAngleController.is_supported(self.car.CP, getattr(self.car.CI, "CC", None)):
          self.native_subaru_cc = NativeSubaruAngleController(self.car.CI)
          cloudlog.info("fused_controlsd: Phase 4 native Rust Subaru Gen2 angle CAN TX active")
      except Exception as e:
        cloudlog.warning(f"fused_controlsd: native Rust Subaru CAN TX unavailable, using Python fallback: {e}")
        self.native_subaru_cc = None

  def _controls_update_fast(self, CS, CC):
    if not self.car.initialized_prev:
      self.car.CI.init(self.car.CP, *self.car.can_callbacks)
      self.car.params.put_bool("ControlsReady", True)
    if self.car.sm.all_alive(['carControl']):
      now_nanos = self.car.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.car.last_actuators_output, can_sends = self.native_subaru_cc.apply(CC, now_nanos)
      self.car.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
      self.car.CC_prev = CC

  def step(self):
    """Execute one complete 100 Hz cycle: CAN RX -> carState -> selfdrived -> controlsd -> CAN TX."""
    # 1. CAN RX & carState publish (blocking wait on 100 Hz `can` socket)
    CS, RD = self.car.state_update()
    self.car.state_publish(CS, RD)

    # 2. SelfdriveD step: data_sample() reads freshly published carState from car_state_sock,
    #    sets self.sd.initialized once ready, updates events/state machine/alerts, and publishes
    #    selfdriveState + onroadEvents.
    self.sd.step()

    # 3. ControlsD step (non-blocking sm.update(0) picks up freshly published selfdriveState + onroadEvents)
    self.ctrl.sm.update(0)
    if self.ctrl.sm.updated["extrinsicsCalibration"]:
      self.ctrl.pose_calibrator.feed_extrinsics_calibration(self.ctrl.sm['extrinsicsCalibration'])
    if self.ctrl.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.ctrl.sm['deviceMotion'])
      self.ctrl.calibrated_pose = self.ctrl.pose_calibrator.build_calibrated_pose(device_motion)

    CC, lac_log = self.ctrl.state_control()
    self.ctrl.publish(CC, lac_log)

    # 4. Same-tick CAN TX using THIS tick's fresh carControl (zero 1-tick bubble!)
    self.car.sm.update(0)
    initialized = (
      not any(e.name == EventName.selfdriveInitializing for e in self.car.sm['onroadEvents'])
      and self.car.sm.seen['onroadEvents']
    )
    if not self.car.CP.passive and initialized:
      cc_tx = self.car.sm['carControl'] if self.car.sm.seen['carControl'] else CC
      if self.native_subaru_cc is not None:
        self._controls_update_fast(CS, cc_tx)
      else:
        self.car.controls_update(CS, cc_tx)

    self.car.initialized_prev = initialized
    self.car.CS_prev = CS
    self.ticks += 1
    return CS, CC

  def run(self):
    evt = threading.Event()
    t_car = threading.Thread(target=self.car.params_thread, args=(evt,), daemon=True)
    t_sd = threading.Thread(target=self.sd.params_thread, args=(evt,), daemon=True)
    cloudlog.info(
      f"fused_controlsd: starting single-process 100 Hz control loop (native_engine={self.ctrl.native_engine is not None}, native_subaru_cc={self.native_subaru_cc is not None})"
    )
    try:
      t_car.start()
      t_sd.start()
      while True:
        self.step()
        self.sd.rk.monitor_time()
        self.car.rk.monitor_time()
    finally:
      evt.set()
      t_car.join(timeout=1.0)
      t_sd.join(timeout=1.0)


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  daemon = FusedControlsDaemon()
  daemon.run()


if __name__ == "__main__":
  main()
