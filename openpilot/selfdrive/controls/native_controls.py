"""ctypes bridge to `libnixpilot_controls.so` (opt-in Fix 4 native Rust 100 Hz control engine)."""

from __future__ import annotations

import ctypes
import os
from pathlib import Path

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
LongCtrlState = car.CarControl.Actuators.LongControlState

_LONG_STATE_MAP = {
  0: LongCtrlState.off,
  1: LongCtrlState.pid,
  2: LongCtrlState.stopping,
}


class ControlsConfigC(ctypes.Structure):
  _fields_ = [
    ("wheelbase", ctypes.c_double),
    ("center_to_front", ctypes.c_double),
    ("rotational_inertia_per_mass", ctypes.c_double),
    ("tire_stiffness_front_per_mass", ctypes.c_double),
    ("tire_stiffness_rear_per_mass", ctypes.c_double),
    ("steer_ratio", ctypes.c_double),
    ("min_steer_speed", ctypes.c_double),
    ("steer_limit_timer", ctypes.c_double),
    ("stop_accel", ctypes.c_double),
    ("steer_control_type", ctypes.c_int32),
    ("alternative_experience", ctypes.c_int32),
    ("steer_at_standstill", ctypes.c_uint8),
    ("use_steer_limited_by_safety", ctypes.c_uint8),
    ("openpilot_longitudinal", ctypes.c_uint8),
    ("early_e2e_nav", ctypes.c_uint8),
    ("long_ki_len", ctypes.c_uint32),
    ("long_ki_bp", ctypes.c_double * 8),
    ("long_ki_v", ctypes.c_double * 8),
    ("mads_override_torque", ctypes.c_double),
  ]


class ControlsInputC(ctypes.Structure):
  _fields_ = [
    ("v_ego", ctypes.c_double),
    ("a_ego", ctypes.c_double),
    ("steering_angle_deg", ctypes.c_double),
    ("steering_rate_deg", ctypes.c_double),
    ("steering_torque", ctypes.c_double),
    ("steering_pressed", ctypes.c_uint8),
    ("standstill", ctypes.c_uint8),
    ("brake_pressed", ctypes.c_uint8),
    ("cruise_enabled", ctypes.c_uint8),
    ("cruise_standstill", ctypes.c_uint8),
    ("left_blinker", ctypes.c_uint8),
    ("right_blinker", ctypes.c_uint8),
    ("steer_fault_temporary", ctypes.c_uint8),
    ("steer_fault_permanent", ctypes.c_uint8),
    ("stiffness_factor", ctypes.c_double),
    ("steer_ratio", ctypes.c_double),
    ("angle_offset_deg", ctypes.c_double),
    ("roll", ctypes.c_double),
    ("sd_enabled", ctypes.c_uint8),
    ("sd_active", ctypes.c_uint8),
    ("override_longitudinal", ctypes.c_uint8),
    ("panda_controls_allowed", ctypes.c_uint8),
    ("model_seen", ctypes.c_uint8),
    ("lat_maneuver_valid", ctypes.c_uint8),
    ("model_desired_curvature", ctypes.c_double),
    ("lat_maneuver_desired_curvature", ctypes.c_double),
    ("turn_prob", ctypes.c_double),
    ("long_a_target", ctypes.c_double),
    ("long_should_stop", ctypes.c_uint8),
    ("pid_accel_min", ctypes.c_double),
    ("pid_accel_max", ctypes.c_double),
    ("car_output_seen", ctypes.c_uint8),
    ("car_output_steering_angle_deg", ctypes.c_double),
    ("car_output_torque", ctypes.c_double),
    ("steer_limited_by_safety", ctypes.c_uint8),
  ]


class ControlsOutputC(ctypes.Structure):
  _fields_ = [
    ("enabled", ctypes.c_uint8),
    ("lat_active", ctypes.c_uint8),
    ("long_active", ctypes.c_uint8),
    ("curvature_limited", ctypes.c_uint8),
    ("saturated", ctypes.c_uint8),
    ("long_control_state", ctypes.c_int32),
    ("curvature", ctypes.c_double),
    ("desired_curvature", ctypes.c_double),
    ("steering_angle_deg", ctypes.c_double),
    ("torque", ctypes.c_double),
    ("accel", ctypes.c_double),
    ("mads_lat_paused", ctypes.c_uint8),
    ("mads_override_latched", ctypes.c_uint8),
    ("mads_resume_frames", ctypes.c_uint32),
    ("mads_override_frames", ctypes.c_uint32),
    ("mads_assist_override_frames", ctypes.c_uint32),
    ("mads_stall_frames", ctypes.c_uint32),
    ("sat_time", ctypes.c_double),
    ("nonfinite_tripped", ctypes.c_uint8),
  ]


class SubaruAngleConfigC(ctypes.Structure):
  _fields_ = [
    ("wheelbase", ctypes.c_double),
    ("center_to_front", ctypes.c_double),
    ("tire_stiffness_front_per_mass", ctypes.c_double),
    ("tire_stiffness_rear_per_mass", ctypes.c_double),
    ("steer_ratio", ctypes.c_double),
    ("steer_step", ctypes.c_uint32),
    ("is_ascent_2023", ctypes.c_uint8),
    ("steer_angle_max", ctypes.c_double),
    ("max_angle_rate", ctypes.c_double),
    ("max_active_angle_deg", ctypes.c_double),
    ("max_lateral_accel", ctypes.c_double),
    ("max_lateral_jerk", ctypes.c_double),
  ]


class SubaruAngleInputC(ctypes.Structure):
  _fields_ = [
    ("v_ego", ctypes.c_double),
    ("v_ego_raw", ctypes.c_double),
    ("steering_angle_deg", ctypes.c_double),
    ("steering_angle_des_deg", ctypes.c_double),
    ("steering_pressed", ctypes.c_uint8),
    ("lat_active", ctypes.c_uint8),
    ("suppress_lkas_alert", ctypes.c_uint8),
    ("visual_alert_is_steer_required", ctypes.c_uint8),
    ("has_es_lkas_alert", ctypes.c_uint8),
    ("es_lkas_alert_counter", ctypes.c_uint8),
    ("es_lkas_alert_signal1", ctypes.c_uint8),
    ("es_lkas_alert", ctypes.c_uint8),
    ("es_lkas_alert_msg", ctypes.c_uint8),
    ("es_lkas_hud_lights", ctypes.c_uint8),
    ("es_acc_lead_led", ctypes.c_uint8),
    ("es_lkas_alert_signal2", ctypes.c_uint16),
  ]


class SubaruAngleOutputC(ctypes.Structure):
  _fields_ = [
    ("frame", ctypes.c_uint64),
    ("apply_angle_last", ctypes.c_double),
    ("angle_filter_x", ctypes.c_double),
    ("lat_ready", ctypes.c_uint8),
    ("lat_active_last", ctypes.c_uint8),
    ("send_lkas_angle", ctypes.c_uint8),
    ("lkas_angle_counter_next", ctypes.c_uint8),
    ("lkas_angle_data", ctypes.c_uint8 * 8),
    ("send_lkas_alert", ctypes.c_uint8),
    ("lkas_alert_data", ctypes.c_uint8 * 8),
  ]


def _load_library() -> ctypes.CDLL:
  candidates: list[str] = []
  env_path = os.getenv("NIXPILOT_CONTROLS_LIB")
  if env_path:
    candidates.append(env_path)
  candidates.extend([
    "/run/current-system/sw/lib/libnixpilot_controls.so",
    "libnixpilot_controls.so",
  ])
  last_err: Exception | None = None
  for cand in candidates:
    if cand.startswith("/") and not Path(cand).is_file():
      continue
    try:
      lib = ctypes.CDLL(cand)
      lib.nixpilot_controls_new.argtypes = [ctypes.POINTER(ControlsConfigC)]
      lib.nixpilot_controls_new.restype = ctypes.c_void_p
      lib.nixpilot_controls_free.argtypes = [ctypes.c_void_p]
      lib.nixpilot_controls_free.restype = None
      lib.nixpilot_controls_step.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ControlsInputC),
        ctypes.POINTER(ControlsOutputC),
      ]
      lib.nixpilot_controls_step.restype = ctypes.c_int
      if hasattr(lib, "nixpilot_subaru_angle_new"):
        lib.nixpilot_subaru_angle_new.argtypes = [ctypes.POINTER(SubaruAngleConfigC)]
        lib.nixpilot_subaru_angle_new.restype = ctypes.c_void_p
        lib.nixpilot_subaru_angle_free.argtypes = [ctypes.c_void_p]
        lib.nixpilot_subaru_angle_free.restype = None
        lib.nixpilot_subaru_angle_step.argtypes = [
          ctypes.c_void_p,
          ctypes.POINTER(SubaruAngleInputC),
          ctypes.POINTER(SubaruAngleOutputC),
        ]
        lib.nixpilot_subaru_angle_step.restype = ctypes.c_int
      return lib
    except OSError as e:
      last_err = e
  raise RuntimeError(f"Could not load libnixpilot_controls.so (tried {candidates}): {last_err}")


class NativeControlsEngine:
  def __init__(self, CP: car.CarParams, *, early_e2e_nav: bool = False, mads_override_torque: float = 150.0) -> None:
    self._lib = _load_library()
    cfg = ControlsConfigC()
    cfg.wheelbase = float(CP.wheelbase)
    cfg.center_to_front = float(CP.centerToFront)
    cfg.rotational_inertia_per_mass = float(CP.rotationalInertiaPerMass)
    cfg.tire_stiffness_front_per_mass = float(CP.tireStiffnessFrontPerMass)
    cfg.tire_stiffness_rear_per_mass = float(CP.tireStiffnessRearPerMass)
    cfg.steer_ratio = float(CP.steerRatio)
    cfg.min_steer_speed = float(CP.minSteerSpeed)
    cfg.steer_limit_timer = float(CP.steerLimitTimer)
    cfg.stop_accel = float(CP.stopAccel)
    cfg.steer_control_type = 1 if CP.steerControlType == car.CarParams.SteerControlType.angle else 0
    cfg.alternative_experience = int(CP.alternativeExperience)
    cfg.steer_at_standstill = 1 if CP.steerAtStandstill else 0
    cfg.use_steer_limited_by_safety = 1 if CP.brand in ("tesla", "hyundai", "subaru") else 0
    cfg.openpilot_longitudinal = 1 if CP.openpilotLongitudinalControl else 0
    cfg.early_e2e_nav = 1 if early_e2e_nav else 0
    ki_bp = list(CP.longitudinalTuning.kiBP)[:8]
    ki_v = list(CP.longitudinalTuning.kiV)[:8]
    cfg.long_ki_len = min(len(ki_bp), len(ki_v))
    for i in range(cfg.long_ki_len):
      cfg.long_ki_bp[i] = float(ki_bp[i])
      cfg.long_ki_v[i] = float(ki_v[i])
    cfg.mads_override_torque = float(mads_override_torque)

    self._handle = self._lib.nixpilot_controls_new(ctypes.byref(cfg))
    if not self._handle:
      raise RuntimeError("nixpilot_controls_new returned NULL")
    self._inp = ControlsInputC()
    self._out = ControlsOutputC()
    self._turn_left_idx = int(log.Desire.turnLeft)
    self._turn_right_idx = int(log.Desire.turnRight)

  def __del__(self) -> None:
    h = getattr(self, "_handle", None)
    lib = getattr(self, "_lib", None)
    if h and lib:
      lib.nixpilot_controls_free(h)
      self._handle = None

  def step_controls(self, ctrl):
    sm = ctrl.sm
    CS = sm['carState']
    lp = sm['vehicleParameters']
    long_plan = sm['longitudinalPlan']
    model_v2 = sm['modelV2']
    sd = sm['selfdriveState']

    inp = self._inp
    inp.v_ego = float(CS.vEgo)
    inp.a_ego = float(CS.aEgo)
    inp.steering_angle_deg = float(CS.steeringAngleDeg)
    inp.steering_rate_deg = float(CS.steeringRateDeg)
    inp.steering_torque = float(CS.steeringTorque)
    inp.steering_pressed = 1 if CS.steeringPressed else 0
    inp.standstill = 1 if CS.standstill else 0
    inp.brake_pressed = 1 if CS.brakePressed else 0
    inp.cruise_enabled = 1 if CS.cruiseState.enabled else 0
    inp.cruise_standstill = 1 if CS.cruiseState.standstill else 0
    inp.left_blinker = 1 if CS.leftBlinker else 0
    inp.right_blinker = 1 if CS.rightBlinker else 0
    inp.steer_fault_temporary = 1 if CS.steerFaultTemporary else 0
    inp.steer_fault_permanent = 1 if CS.steerFaultPermanent else 0

    inp.stiffness_factor = float(lp.stiffnessFactor)
    inp.steer_ratio = float(lp.steerRatio)
    inp.angle_offset_deg = float(lp.angleOffsetDeg)
    inp.roll = float(lp.roll)

    inp.sd_enabled = 1 if sd.enabled else 0
    inp.sd_active = 1 if sd.active else 0
    inp.override_longitudinal = 1 if any(e.overrideLongitudinal for e in sm['onroadEvents']) else 0
    inp.panda_controls_allowed = 1 if any(ps.controlsAllowed for ps in sm['pandaStates']) else 0

    model_seen = bool(sm.seen['modelV2'])
    inp.model_seen = 1 if model_seen else 0
    inp.lat_maneuver_valid = 1 if sm.valid['lateralManeuverPlan'] else 0
    inp.model_desired_curvature = float(model_v2.action.desiredCurvature)
    inp.lat_maneuver_desired_curvature = float(sm['lateralManeuverPlan'].desiredCurvature) if inp.lat_maneuver_valid else 0.0
    if model_seen:
      ds = model_v2.meta.desireState
      tl = ds[self._turn_left_idx] if len(ds) > self._turn_left_idx else 0.0
      tr = ds[self._turn_right_idx] if len(ds) > self._turn_right_idx else 0.0
      inp.turn_prob = float(max(tl, tr))
    else:
      inp.turn_prob = 0.0

    pid_limits = ctrl.CI.get_pid_accel_limits(ctrl.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    inp.long_a_target = float(long_plan.aTarget)
    inp.long_should_stop = 1 if long_plan.shouldStop else 0
    inp.pid_accel_min = float(pid_limits[0])
    inp.pid_accel_max = float(pid_limits[1])

    car_output_seen = bool(sm.seen['carOutput'])
    inp.car_output_seen = 1 if car_output_seen else 0
    if car_output_seen:
      co_act = sm['carOutput'].actuatorsOutput
      inp.car_output_steering_angle_deg = float(co_act.steeringAngleDeg)
      inp.car_output_torque = float(co_act.torque)
    else:
      inp.car_output_steering_angle_deg = 0.0
      inp.car_output_torque = 0.0
    inp.steer_limited_by_safety = 1 if ctrl.steer_limited_by_safety else 0

    rc = self._lib.nixpilot_controls_step(self._handle, ctypes.byref(inp), ctypes.byref(self._out))
    if rc != 0:
      return ctrl._state_control_python()

    out = self._out
    # Mirror state fields back onto `Controls` so external inspectors and tests see identical state.
    ctrl.curvature = float(out.curvature)
    ctrl.desired_curvature = float(out.desired_curvature)
    ctrl.mads_lat_paused = bool(out.mads_lat_paused)
    ctrl.mads_override_latched = bool(out.mads_override_latched)
    ctrl.mads_resume_frames = int(out.mads_resume_frames)
    ctrl.mads_override_frames = int(out.mads_override_frames)
    ctrl.mads_assist_override_frames = int(out.mads_assist_override_frames)
    ctrl.mads_stall_frames = int(out.mads_stall_frames)
    ctrl.LaC.sat_time = float(out.sat_time)
    ctrl.LoC.long_control_state = _LONG_STATE_MAP.get(int(out.long_control_state), LongCtrlState.off)

    CC = car.CarControl.new_message()
    CC.enabled = bool(out.enabled)
    CC.latActive = bool(out.lat_active)
    CC.longActive = bool(out.long_active)
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    actuators = CC.actuators
    actuators.longControlState = ctrl.LoC.long_control_state
    actuators.accel = float(out.accel)
    actuators.curvature = float(out.desired_curvature)
    actuators.torque = float(out.torque)
    actuators.steeringAngleDeg = float(out.steering_angle_deg)

    angle_log = log.ControlsState.LateralAngleState.new_message()
    angle_log.active = bool(out.lat_active)
    angle_log.saturated = bool(out.saturated)
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = float(out.steering_angle_deg)
    return CC, angle_log


class NativeSubaruAngleController:
  """Zero-alloc Rust fast path for Subaru Global Gen2 `LKAS_ANGLE` 100 Hz CAN TX (`0x124` + `0x3C4`).

  Mirrors `opendbc/car/subaru/carcontroller.py` bit-for-bit on the 50/100 Hz steering & alert frames
  and delegates 10 Hz dash/infotainment/Dashlights-cancel/SNG messages to `subarucan`.
  """

  def __init__(self, CI) -> None:
    from opendbc.car import structs
    from opendbc.car.subaru import subarucan
    from opendbc.car.subaru.carcontroller import MAX_ACTIVE_ANGLE_DEG
    from opendbc.car.subaru.values import CAR, CanBus, SubaruFlags

    self._CI = CI
    self._CC = CI.CC
    self._CP = CI.CP
    self._subarucan = subarucan
    self._CanBus = CanBus
    self._SubaruFlags = SubaruFlags
    self._gear_drive = structs.CarState.GearShifter.drive
    self._visual_steer_req = car.CarControl.HUDControl.VisualAlert.steerRequired
    self._lib = _load_library()
    if not hasattr(self._lib, "nixpilot_subaru_angle_new"):
      raise RuntimeError("libnixpilot_controls.so missing nixpilot_subaru_angle_new")

    vm = self._CC.VM
    p = self._CC.p
    cfg = SubaruAngleConfigC()
    cfg.wheelbase = float(vm.l)
    cfg.center_to_front = float(vm.aF)
    cfg.tire_stiffness_front_per_mass = float(vm.cF_orig)
    cfg.tire_stiffness_rear_per_mass = float(vm.cR_orig)
    cfg.steer_ratio = float(vm.sR)
    cfg.steer_step = int(p.STEER_STEP)
    cfg.is_ascent_2023 = 1 if self._CP.carFingerprint == CAR.SUBARU_ASCENT_2023 else 0
    cfg.steer_angle_max = float(p.ANGLE_LIMITS.STEER_ANGLE_MAX)
    cfg.max_angle_rate = float(p.ANGLE_LIMITS.MAX_ANGLE_RATE)
    cfg.max_active_angle_deg = float(MAX_ACTIVE_ANGLE_DEG)
    cfg.max_lateral_accel = float(p.ANGLE_LIMITS.MAX_LATERAL_ACCEL)
    cfg.max_lateral_jerk = float(p.ANGLE_LIMITS.MAX_LATERAL_JERK)

    self._handle = self._lib.nixpilot_subaru_angle_new(ctypes.byref(cfg))
    if not self._handle:
      raise RuntimeError("nixpilot_subaru_angle_new returned NULL")
    self._inp = SubaruAngleInputC()
    self._out = SubaruAngleOutputC()
    self._ascent_lkas_alert = bool(self._CP.flags & SubaruFlags.ASCENT_LKAS_ALERT)
    self._send_infotainment = bool(self._CP.flags & SubaruFlags.SEND_INFOTAINMENT)
    self._hybrid = bool(self._CP.flags & SubaruFlags.HYBRID)
    self._gen2 = bool(self._CP.flags & SubaruFlags.GLOBAL_GEN2)
    sng_flag = getattr(SubaruFlags, "SNG", 0)
    self._sng = bool(sng_flag and (self._CP.flags & sng_flag) and hasattr(self._CC, "sng_burst"))

  def __del__(self) -> None:
    h = getattr(self, "_handle", None)
    lib = getattr(self, "_lib", None)
    if h and lib:
      lib.nixpilot_subaru_angle_free(h)
      self._handle = None

  @staticmethod
  def is_supported(CP: car.CarParams, CC) -> bool:
    if CP.brand != "subaru" or CC is None or CP.openpilotLongitudinalControl:
      return False
    try:
      from opendbc.car.subaru.values import SubaruFlags
    except Exception:
      return False
    flags = int(CP.flags)
    return bool(flags & SubaruFlags.LKAS_ANGLE) and not bool(flags & SubaruFlags.PREGLOBAL) and not bool(flags & SubaruFlags.DISABLE_EYESIGHT)

  def apply(self, CC: car.CarControl, now_nanos: int):
    CS_obj = self._CI.CS
    CS_out = CS_obj.out
    actuators = CC.actuators
    hud_control = CC.hudControl

    inp = self._inp
    inp.v_ego = float(CS_out.vEgo)
    inp.v_ego_raw = float(CS_out.vEgoRaw)
    inp.steering_angle_deg = float(CS_out.steeringAngleDeg)
    inp.steering_angle_des_deg = float(actuators.steeringAngleDeg)
    inp.steering_pressed = 1 if CS_out.steeringPressed else 0
    inp.lat_active = 1 if CC.latActive else 0
    inp.suppress_lkas_alert = 1 if CC.enabled else 0
    inp.visual_alert_is_steer_required = 1 if hud_control.visualAlert == self._visual_steer_req else 0

    alert_msg = CS_obj.es_lkas_alert_msg if self._ascent_lkas_alert else None
    if alert_msg is not None:
      inp.has_es_lkas_alert = 1
      inp.es_lkas_alert_counter = int(alert_msg["COUNTER"]) & 0x0F
      inp.es_lkas_alert_signal1 = int(alert_msg["Signal1"]) & 0x0F
      inp.es_lkas_alert = int(alert_msg["LKAS_Alert"]) & 0xFF
      inp.es_lkas_alert_msg = int(alert_msg["LKAS_Alert_Msg"]) & 0xFF
      inp.es_lkas_hud_lights = int(alert_msg["LKAS_HUD_Lights"]) & 0xFF
      inp.es_acc_lead_led = int(alert_msg["ACC_Lead_LED"]) & 0xFF
      inp.es_lkas_alert_signal2 = int(alert_msg["Signal2"]) & 0xFFFF
    else:
      inp.has_es_lkas_alert = 0

    rc = self._lib.nixpilot_subaru_angle_step(self._handle, ctypes.byref(inp), ctypes.byref(self._out))
    if rc != 0:
      return self._CI.apply(CC, now_nanos)

    out = self._out
    frame = int(out.frame)
    # Mirror state back onto Python CarController so diagnostics & fallback remain 100% synchronized.
    self._CC.apply_angle_last = float(out.apply_angle_last)
    self._CC.angle_filter.x = float(out.angle_filter_x)
    self._CC.lat_ready = bool(out.lat_ready)
    self._CC.lat_active_last = bool(out.lat_active_last)
    self._CC.frame = frame + 1
    if out.send_lkas_angle:
      self._CC.packer.counters[0x124] = int(out.lkas_angle_counter_next)

    can_sends = []
    if out.send_lkas_angle:
      can_sends.append((0x124, bytes(out.lkas_angle_data), 0))
    if out.send_lkas_alert:
      can_sends.append((0x3C4, bytes(out.lkas_alert_data), 0))

    # Slow 10 Hz EyeSight dash/infotainment/Dashlights-cancel/SNG frames
    if frame % 10 == 0:
      can_sends.append(self._subarucan.create_es_dashstatus(
        self._CC.packer, frame // 10, CS_obj.es_dashstatus_msg, CC.enabled,
        self._CP.openpilotLongitudinalControl, CC.longActive, hud_control.leadVisible))
      can_sends.append(self._subarucan.create_es_lkas_state(
        self._CC.packer, frame // 10, CS_obj.es_lkas_state_msg, CC.enabled, hud_control.visualAlert,
        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
        hud_control.leftLaneDepart, hud_control.rightLaneDepart))
      if self._send_infotainment:
        can_sends.append(self._subarucan.create_es_infotainment(
          self._CC.packer, frame // 10, CS_obj.es_infotainment_msg, hud_control.visualAlert))

    # Upstream #4277: relay Dashlights (0x390) to camera bus with SEATBELT_FL=1 to cancel ACC cleanly
    for msg in getattr(CS_obj, "dashlights_msgs", ()):
      can_sends.append(self._subarucan.create_dashlights(
        self._CC.packer, msg, CC.cruiseControl.cancel and not (CS_out.brakePressed or CS_out.stockAeb)))

    if self._sng:
      if self._CC.sng_cooldown > 0:
        self._CC.sng_cooldown -= 1
      sng_armed = (
        CC.enabled and CS_out.cruiseState.enabled and CS_out.standstill and
        not CS_out.gasPressed and not CS_out.brakePressed and
        CS_out.gearShifter == self._gear_drive and
        CS_obj.es_dashstatus_msg.get("Cruise_State") == 3
      )
      close_dist = float(CS_obj.es_distance_msg.get("Close_Distance", 0.0))
      if not sng_armed:
        self._CC.sng_burst = 0
        self._CC.sng_prev_close_dist = 0.0
      else:
        if (self._CC.sng_burst == 0 and self._CC.sng_cooldown == 0 and
            0.5 < self._CC.sng_prev_close_dist < close_dist - 0.04 and 2.5 < close_dist < 4.7):
          self._CC.sng_burst = 15
          self._CC.sng_cooldown = 300
        self._CC.sng_prev_close_dist = close_dist
        if self._CC.sng_burst > 0:
          can_sends.append(self._subarucan.create_sng_throttle(self._CC.packer, CS_obj.throttle_msg, 15))
          self._CC.sng_burst -= 1

    new_actuators = actuators.as_builder() if hasattr(actuators, "as_builder") else actuators
    new_actuators.steeringAngleDeg = float(out.apply_angle_last)
    new_actuators.torque = self._CC.apply_torque_last / self._CC.p.STEER_MAX
    new_actuators.torqueOutputCan = self._CC.apply_torque_last
    return new_actuators, can_sends
