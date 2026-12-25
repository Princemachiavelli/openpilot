#!/usr/bin/env python3
import math
import os
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())

MADS_LOW_SPEED_BLINKER_MPH = 20.0
MADS_OVERRIDE_TORQUE = 150.0
MADS_OVERRIDE_ANGLE_DEG = 10.0
MADS_OVERRIDE_BLINKER_ANGLE_DEG = 16.0
MADS_OVERRIDE_FRAMES = 15
MADS_ASSIST_OVERRIDE_ANGLE_DEG = 15.0
MADS_ASSIST_OVERRIDE_FRAMES = 20
MADS_EPS_STALL_ANGLE_DEG = 25.0
MADS_EPS_STALL_FRAMES = 40
MADS_MAX_ANGLE_PAUSE_DEG = 180.0
MADS_E2E_MAX_ANGLE_PAUSE_DEG = 360.0
MADS_E2E_STOP_SPEED_MS = 0.35
MADS_E2E_RESUME_SPEED_MS = 0.4
MADS_E2E_FAST_RESUME_FRAMES = 10
MADS_E2E_RESUME_MAX_ERR_DEG = 15.0
MADS_E2E_STALE_TURN_PROB = 0.25
MADS_RESUME_MAX_ANGLE_DEG = 60.0
MADS_RESUME_MAX_RATE_DEG = 40.0
MADS_RESUME_FRAMES = 50


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'pandaStates'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.mads_lat_paused = False
    self.mads_resume_frames = 0
    self.mads_override_frames = 0
    self.mads_assist_override_frames = 0
    self.mads_stall_frames = 0
    self.mads_override_latched = False
    self.early_e2e_nav = self.params.get_bool("EarlyE2ENavEnabled")
    self.native_engine = None

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

    if os.getenv("NIXPILOT_NATIVE_CONTROLS") == "1" and self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      try:
        from openpilot.selfdrive.controls.native_controls import NativeControlsEngine
        self.native_engine = NativeControlsEngine(
          self.CP,
          early_e2e_nav=self.early_e2e_nav,
          mads_override_torque=MADS_OVERRIDE_TORQUE,
        )
        cloudlog.info("controlsd: opt-in native Rust control engine active")
      except Exception as e:
        cloudlog.warning(f"controlsd: native Rust control engine unavailable, using Python fallback: {e}")
        self.native_engine = None

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    native = getattr(self, "native_engine", None)
    if native is not None:
      return native.step_controls(self)
    return self._state_control_python()

  def _state_control_python(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x_raw = lp.stiffnessFactor if math.isfinite(lp.stiffnessFactor) else 1.0
    sr_raw = lp.steerRatio if math.isfinite(lp.steerRatio) else self.CP.steerRatio
    x = max(x_raw, 0.1)
    sr = max(sr_raw, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    if self.CP.alternativeExperience & 4:
      blinker_on = CS.leftBlinker != CS.rightBlinker
      low_speed_blinker = (not self.early_e2e_nav) and blinker_on and CS.vEgo < MADS_LOW_SPEED_BLINKER_MPH * CV.MPH_TO_MS
      panda_controls_allowed = any(ps.controlsAllowed for ps in self.sm['pandaStates'])
      turn_prob = 0.0
      if self.sm.seen['modelV2']:
        ds = model_v2.meta.desireState
        turn_prob = max(
          ds[int(log.Desire.turnLeft)] if len(ds) > int(log.Desire.turnLeft) else 0.0,
          ds[int(log.Desire.turnRight)] if len(ds) > int(log.Desire.turnRight) else 0.0,
        )
      e2e_turn_active = self.early_e2e_nav and (
        turn_prob >= MADS_E2E_STALE_TURN_PROB or (blinker_on and CS.vEgo < MADS_LOW_SPEED_BLINKER_MPH * CV.MPH_TO_MS)
      )
      # Detect driver-vs-openpilot angle fights, heavy driver assist overrides, and non-turn
      # EPS tracking stalls before Subaru's EPS rack watchdog can latch permanent Steer_Error_1.
      opposing_override = False
      assist_override = False
      eps_stall = False
      if (CC.latActive and not self.mads_lat_paused and panda_controls_allowed and
          self.CP.steerControlType == car.CarParams.SteerControlType.angle and
          self.sm.seen['carOutput']):
        angle_err = self.sm['carOutput'].actuatorsOutput.steeringAngleDeg - CS.steeringAngleDeg
        err_thresh = MADS_OVERRIDE_BLINKER_ANGLE_DEG if blinker_on else MADS_OVERRIDE_ANGLE_DEG
        if (CS.steeringTorque * angle_err < 0) and abs(CS.steeringTorque) > MADS_OVERRIDE_TORQUE and abs(angle_err) > err_thresh:
          self.mads_override_frames += 1
        else:
          self.mads_override_frames = 0
        opposing_override = self.mads_override_frames >= MADS_OVERRIDE_FRAMES
        if CS.steeringPressed and abs(CS.steeringTorque) > MADS_OVERRIDE_TORQUE and abs(angle_err) > MADS_ASSIST_OVERRIDE_ANGLE_DEG:
          self.mads_assist_override_frames += 1
        else:
          self.mads_assist_override_frames = 0
        assist_override = self.mads_assist_override_frames >= MADS_ASSIST_OVERRIDE_FRAMES
        if (not e2e_turn_active) and abs(angle_err) > MADS_EPS_STALL_ANGLE_DEG:
          self.mads_stall_frames += 1
        else:
          self.mads_stall_frames = 0
        eps_stall = self.mads_stall_frames >= MADS_EPS_STALL_FRAMES
      else:
        self.mads_override_frames = 0
        self.mads_assist_override_frames = 0
        self.mads_stall_frames = 0
      # Latch MADS pause with hysteresis so CC.latActive never chatters faster than
      # panda's 0.144s min_valid_request_rt_interval or re-engages mid-turn/mid-unwind.
      max_angle_pause = MADS_E2E_MAX_ANGLE_PAUSE_DEG if e2e_turn_active else MADS_MAX_ANGLE_PAUSE_DEG
      excess_angle = abs(CS.steeringAngleDeg) > max_angle_pause
      low_speed_pause = (
        (not CS.cruiseState.enabled and (CS.standstill or CS.vEgo < MADS_E2E_STOP_SPEED_MS))
        if self.early_e2e_nav
        else (not CS.cruiseState.enabled and CS.vEgo < 1.5)
      )
      enter_pause = low_speed_blinker or opposing_override or assist_override or eps_stall or excess_angle or low_speed_pause
      if not CC.latActive or not panda_controls_allowed or enter_pause:
        self.mads_lat_paused = True
        self.mads_resume_frames = 0
        self.mads_override_frames = 0
        self.mads_assist_override_frames = 0
        self.mads_stall_frames = 0
        if opposing_override or assist_override or eps_stall or excess_angle:
          self.mads_override_latched = True
      elif self.mads_lat_paused:
        if self.early_e2e_nav and not self.mads_override_latched:
          safe_to_resume = (
            not CS.steeringPressed and
            (CS.cruiseState.enabled or (not CS.standstill and CS.vEgo >= MADS_E2E_RESUME_SPEED_MS))
          )
          resume_frames_req = MADS_E2E_FAST_RESUME_FRAMES
        else:
          stale_turn_desire = False
          if self.early_e2e_nav and self.mads_override_latched and self.sm.seen['modelV2']:
            if turn_prob >= MADS_E2E_STALE_TURN_PROB:
              model_angle = math.degrees(self.VM.get_steer_from_curvature(-model_v2.action.desiredCurvature, CS.vEgo, lp.roll)) + lp.angleOffsetDeg
              stale_turn_desire = (not math.isfinite(model_angle)) or abs(model_angle - CS.steeringAngleDeg) > MADS_E2E_RESUME_MAX_ERR_DEG
          safe_to_resume = (
            not CS.steeringPressed and
            not stale_turn_desire and
            abs(CS.steeringAngleDeg) < MADS_RESUME_MAX_ANGLE_DEG and
            abs(CS.steeringRateDeg) < MADS_RESUME_MAX_RATE_DEG and
            (CS.cruiseState.enabled or CS.vEgo >= 2.0)
          )
          resume_frames_req = MADS_RESUME_FRAMES
        if safe_to_resume:
          self.mads_resume_frames += 1
          if self.mads_resume_frames >= resume_frames_req:
            self.mads_lat_paused = False
            self.mads_override_latched = False
        else:
          self.mads_resume_frames = 0
      CC.latActive = CC.latActive and panda_controls_allowed and not self.mads_lat_paused
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if not math.isfinite(self.curvature):
      self.curvature = 0.0
    if not math.isfinite(self.desired_curvature):
      self.desired_curvature = self.curvature
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        if p == 'steeringAngleDeg' and self.CP.steerControlType == car.CarParams.SteerControlType.angle:
          fallback_deg = float(CS.steeringAngleDeg) if math.isfinite(CS.steeringAngleDeg) else 0.0
          setattr(actuators, p, fallback_deg)
          CC.latActive = False
        else:
          setattr(actuators, p, 0.0)
          if p in ('curvature', 'torque'):
            CC.latActive = False
          elif p in ('accel', 'gas', 'brake'):
            CC.longActive = False

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    mads_stock_long = bool(self.CP.alternativeExperience & 4) and not self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise) and not mads_stock_long
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
