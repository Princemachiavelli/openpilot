"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Ported from sunnypilot (openpilot/sunnypilot/modeld_v2/blendful.py and
camera_offset_helper.py, MIT License) with configurable parameters and
Early E2E desire gating for openpilot-nix.
"""
from dataclasses import dataclass
import os
import numpy as np

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants

LANE_WIDTH_DEFAULT = 3.6  # m
LANE_WIDTH_CLIP = (2.8, 4.5)  # m
LOOKAHEAD_TIME = 1.5  # s
MIN_LOOKAHEAD = 10.0  # m
MIN_SPEED = 5.0  # m/s
LINE_STD = (0.2, 0.6)
POINT_STD = 0.1
YIELD = (0.2, 0.45)
BUILD_RATE = 0.5  # m/s^2 per s
RELEASE_RATE = 2.0  # m/s^2 per s
MAX_CAMERA_OFFSET = 0.35  # m
X_IDXS = np.array(ModelConstants.X_IDXS)


def _env_float(name: str, default: float) -> float:
  raw = os.getenv(name)
  if raw is None or raw == "":
    return default
  try:
    val = float(raw)
    return val if np.isfinite(val) else default
  except ValueError:
    return default


@dataclass(frozen=True)
class BlendfulConfig:
  lane_width_default: float = LANE_WIDTH_DEFAULT
  lane_width_min: float = LANE_WIDTH_CLIP[0]
  lane_width_max: float = LANE_WIDTH_CLIP[1]
  lookahead_time: float = LOOKAHEAD_TIME
  min_lookahead: float = MIN_LOOKAHEAD
  min_speed: float = MIN_SPEED
  line_std_min: float = LINE_STD[0]
  line_std_max: float = LINE_STD[1]
  point_std: float = POINT_STD
  yield_min: float = YIELD[0]
  yield_max: float = YIELD[1]
  build_rate: float = BUILD_RATE
  release_rate: float = RELEASE_RATE

  @classmethod
  def from_env(cls) -> "BlendfulConfig":
    return cls(
      lane_width_default=_env_float("NIXPILOT_BLENDFUL_LANE_WIDTH_DEFAULT", LANE_WIDTH_DEFAULT),
      lane_width_min=_env_float("NIXPILOT_BLENDFUL_LANE_WIDTH_MIN", LANE_WIDTH_CLIP[0]),
      lane_width_max=_env_float("NIXPILOT_BLENDFUL_LANE_WIDTH_MAX", LANE_WIDTH_CLIP[1]),
      lookahead_time=_env_float("NIXPILOT_BLENDFUL_LOOKAHEAD_TIME", LOOKAHEAD_TIME),
      min_lookahead=_env_float("NIXPILOT_BLENDFUL_MIN_LOOKAHEAD", MIN_LOOKAHEAD),
      min_speed=_env_float("NIXPILOT_BLENDFUL_MIN_SPEED", MIN_SPEED),
      line_std_min=_env_float("NIXPILOT_BLENDFUL_LINE_STD_MIN", LINE_STD[0]),
      line_std_max=_env_float("NIXPILOT_BLENDFUL_LINE_STD_MAX", LINE_STD[1]),
      point_std=_env_float("NIXPILOT_BLENDFUL_POINT_STD", POINT_STD),
      yield_min=_env_float("NIXPILOT_BLENDFUL_YIELD_MIN", YIELD[0]),
      yield_max=_env_float("NIXPILOT_BLENDFUL_YIELD_MAX", YIELD[1]),
      build_rate=_env_float("NIXPILOT_BLENDFUL_BUILD_RATE", BUILD_RATE),
      release_rate=_env_float("NIXPILOT_BLENDFUL_RELEASE_RATE", RELEASE_RATE),
    )


def get_v_horizon(intrinsics: np.ndarray, rpy_calib) -> float:
  cy = intrinsics[1, 2]
  if len(rpy_calib) == 3 and np.isfinite(rpy_calib).all():
    fy = intrinsics[1, 1]
    pitch = rpy_calib[1]
    return float(cy - fy * np.tan(pitch))
  return float(cy)


def apply_camera_offset(model_transform: np.ndarray, height: float, offset_param: float, v_horizon: float) -> np.ndarray:
  if not np.isfinite(offset_param) or abs(offset_param) <= 1e-6 or not np.isfinite(height) or height <= 0.1:
    return model_transform
  offset_clamped = float(np.clip(offset_param, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))
  shear = np.eye(3, dtype=np.float32)
  shear[0, 1] = offset_clamped / height
  shear[0, 2] = -offset_clamped / height * v_horizon
  return (shear @ model_transform).astype(np.float32)


def camera_offset_from_env() -> float:
  val = _env_float("NIXPILOT_CAMERA_OFFSET", 0.0)
  return float(np.clip(val, -MAX_CAMERA_OFFSET, MAX_CAMERA_OFFSET))


class Blendful:
  def __init__(self, config: BlendfulConfig | None = None):
    self.config = config if config is not None else BlendfulConfig()
    self._reset()

  def _reset(self) -> None:
    self.lane_width = FirstOrderFilter(self.config.lane_width_default, 10.0, DT_MDL, initialized=False)
    self.line_gone = FirstOrderFilter(np.zeros(2), 2.0, DT_MDL)
    self.line_probs_slow = FirstOrderFilter(np.zeros(2), 3.0, DT_MDL)
    self.line_probs = FirstOrderFilter(np.zeros(2), 0.5, DT_MDL)
    self.usual_offset = FirstOrderFilter(0.0, 10.0, DT_MDL, initialized=False)
    self.going_around = False
    self.since_turning = 0.0
    self.trust = 0.0
    self.line_trust = 0.0
    self.dk = 0.0  # delta kappa; difference between lane center and model plan
    self.l_prob = 0.0
    self.r_prob = 0.0
    self.model_curvature = 0.0
    self.smooth = 0.0  # smooths the correction target below .53 lat accel
    self.curvature = 0.0

  def update(self, model_output: dict[str, np.ndarray], v_ego: float, active: bool, model_curvature: float, enabled: bool = True) -> float:
    self.l_prob = self.r_prob = 0.0
    if not enabled:
      if self.curvature or self.trust or not (np.isfinite(self.curvature) and np.isfinite(self.smooth)):
        self._reset()
      self.model_curvature = 0.0
      return 0.0
    if not (np.isfinite(model_curvature) and np.isfinite(v_ego) and np.isfinite(self.smooth) and np.isfinite(self.curvature)):
      self._reset()
      return 0.0
    self.model_curvature = model_curvature
    fading = not active or v_ego < self.config.min_speed
    if fading:
      self.trust = self.line_trust = 0.0
      self.usual_offset.initialized = False
      self.lane_width.initialized = False
      self.going_around = False
    target = 0.0 if fading else self._target(model_output, v_ego, model_curvature)
    target = self.smooth = self.smooth + (target - self.smooth) * DT_MDL / (
      DT_MDL + np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 0.0])
    )
    build = self.config.build_rate / max(v_ego, 1.0) ** 2 * DT_MDL  # jerk over 1 second
    release = (self.config.build_rate if fading else self.config.release_rate) / max(v_ego, 1.0) ** 2 * DT_MDL
    k = self.curvature
    self.curvature = float(np.clip(target, max(k - release, -build) if k > 0 else k - build, min(k + release, build) if k < 0 else k + build))
    if not (np.isfinite(self.smooth) and np.isfinite(self.curvature)):
      self._reset()
      return 0.0
    return self.curvature

  def _target(self, model_output: dict[str, np.ndarray], v_ego: float, model_curvature: float) -> float:
    cfg = self.config
    lane_width_clip = (cfg.lane_width_min, cfg.lane_width_max)
    line_std = (cfg.line_std_min, cfg.line_std_max)
    yield_range = (cfg.yield_min, cfg.yield_max)

    lookahead = max(v_ego * cfg.lookahead_time, cfg.min_lookahead)
    lines = model_output['lane_lines'][0, :, :, 0]
    stds = model_output['lane_lines_stds'][0, :, :, 0]
    probs_raw = model_output['lane_lines_prob'][0, 1::2][1:3]
    plan = model_output['plan'][0]
    if not (np.all(np.isfinite(lines[1:3])) and np.all(np.isfinite(stds[1:3])) and
            np.all(np.isfinite(probs_raw)) and np.all(np.isfinite(plan[:, :2]))):
      return float('nan')

    lone_weight = np.interp(abs(model_curvature) * v_ego ** 2, [0.18, 0.53], [0.5, 1.0])  # 0.5 on straights, 1.0 in curves
    probs = self.line_probs.update(probs_raw)
    absent = (probs < 0.3) & (lone_weight > 0.5)
    gone = self.line_gone.update((probs_raw < 0.3).astype(float))
    missing = np.where(absent, 1.0, gone)
    dropping = bool(np.any((probs < 0.6 * self.line_probs_slow.update(probs_raw)) & ~absent))
    l_prob = float(probs[0] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[1]), line_std, [1.0, 0.0]))
    r_prob = float(probs[1] * np.interp(np.interp(0.5 * lookahead, X_IDXS, stds[2]), line_std, [1.0, 0.0]))
    self.l_prob, self.r_prob = l_prob, r_prob
    # one line steadily on its own still centers at lone_weight. a line that is disappearing gives control back to laneless
    if missing[1] > 0.8 and l_prob > 0.5:
      lane_trust = l_prob * lone_weight
    elif missing[0] > 0.8 and r_prob > 0.5:
      lane_trust = r_prob * lone_weight
    elif dropping:
      lane_trust = min(l_prob, r_prob)
    else:
      lane_trust = l_prob + r_prob - l_prob * r_prob
    if lone_weight > 0.5 and lane_trust < self.line_trust:
      lane_trust = self.line_trust + (lane_trust - self.line_trust) * DT_MDL / (lone_weight - 0.5 + DT_MDL)
    self.line_trust = lane_trust
    if lane_trust <= 0.0:
      self.trust = 0.0
      return 0.0
    if l_prob + r_prob <= 0.0:  # keep the last fit while trust lets go
      self.trust = min(self.trust, lane_trust)
      return float(self.trust * self.dk)

    win = (X_IDXS >= 0.5 * lookahead) & (X_IDXS <= 1.5 * lookahead)
    x = X_IDXS[win]
    half_width = self.lane_width.x / 2
    if l_prob * r_prob > 0.5:
      width = np.interp(lookahead, X_IDXS, lines[2]) - np.interp(lookahead, X_IDXS, lines[1])
      self.lane_width.update(float(np.clip(width, *lane_width_clip)))
      half_width = np.clip(lines[2, win] - lines[1, win], *lane_width_clip) / 2
    l_var = stds[1, win] ** 2 / max(l_prob, 1e-4)
    r_var = stds[2, win] ** 2 / max(r_prob, 1e-4)
    center = (r_var * (lines[1, win] + half_width) + l_var * (lines[2, win] - half_width)) / (l_var + r_var)
    weight = 1.0 / (l_var * r_var / (l_var + r_var) + cfg.point_std ** 2)

    # Fit curvature to place the plant in center: e ~ dk x^2 / 2
    plan_x = np.interp(x, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    plan_share = np.interp(abs(model_curvature) * lookahead ** 2 / 2, [0.5, 2.0], [0.3, 0.5])  # up to 50% plan y vs curvature parabola in sharp curves
    error = np.clip(center - ((1 - plan_share) * model_curvature * x ** 2 / 2 + plan_share * plan_x), -1.0, 1.0)
    dk = 2.0 * np.sum(weight * error * x ** 2) / np.sum(weight * x ** 4)

    # A model planning to end up further from its usual spot in the lane than the plant is now is likely going around something
    hw_now = np.clip(lines[2, 0] - lines[1, 0], *lane_width_clip) / 2 if l_prob * r_prob > 0.5 else self.lane_width.x / 2
    center_now = (l_prob * (lines[1, 0] + hw_now) + r_prob * (lines[2, 0] - hw_now)) / (l_prob + r_prob)
    plan_y = np.interp(lookahead, model_output['plan'][0, :, 0], model_output['plan'][0, :, 1])
    offset = plan_y - np.interp(lookahead, x, center)
    if min(gone) > 0.5:  # both lines gone: turns, intersections, relearn ideal model position
      self.usual_offset.initialized = False
    usual = self.usual_offset.x if self.usual_offset.initialized else offset
    swerve = abs(offset - usual) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2
    away = swerve - abs(-center_now - usual)
    lane_curvature = 2.0 * np.polyfit(x, center, 2)[0]
    inside_curve = abs(lane_curvature) * lookahead ** 2 / 2 > 0.1 and (offset - usual) * lane_curvature > 0
    self.since_turning = 0.0 if abs(model_curvature) * lookahead ** 2 / 2 > 0.5 else self.since_turning + DT_MDL
    if inside_curve:
      self.going_around = False
    elif away > yield_range[0] and self.since_turning > 2.0:
      self.going_around = True
    elif swerve < yield_range[0] / 2:
      self.going_around = False
    self.usual_offset.update_alpha(20.0 if self.going_around else 10.0)
    self.usual_offset.update(offset)

    if inside_curve:
      lane_trust *= np.interp(abs(offset) - abs(center_now) - 0.25 * abs(model_curvature) * lookahead ** 2 / 2, (0.5, 1.0), [1.0, 0.0])
    else:
      lane_trust *= np.interp(swerve, (yield_range[0] / 2, yield_range[0]), [1.0, 0.0]) if self.going_around else np.interp(away, yield_range, [1.0, 0.0])

    if lane_trust < self.trust:
      dk = float(np.clip(dk, min(self.dk, 0.0), max(self.dk, 0.0)))
    self.trust = lane_trust if lane_trust < self.trust else self.trust + (lane_trust - self.trust) * DT_MDL / (1.5 + DT_MDL)
    self.dk = dk
    return float(self.trust * dk)
