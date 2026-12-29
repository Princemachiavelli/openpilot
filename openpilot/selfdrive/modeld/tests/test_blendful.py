"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Ported from sunnypilot (openpilot/sunnypilot/modeld_v2/tests/test_blendful.py,
MIT License) with additional tests for configurable parameters and camera offset.
"""
import os
import unittest
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.blendful import (
  Blendful,
  BlendfulConfig,
  apply_camera_offset,
  camera_offset_from_env,
  get_v_horizon,
)
from openpilot.selfdrive.modeld.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
BUILD, RELEASE = 0.5, 2.0


def frame(center=0.0, plan=0.0, k=0.0, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.5):
  road = k * X ** 2 / 2
  lines = np.zeros((1, 4, 33, 2))
  lane_stds = np.ones((1, 4, 33, 2))
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = road + center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8))
  lane_probs[0, 3], lane_probs[0, 5] = probs
  path = np.zeros((1, 33, 3))
  path[0, :, 0] = X
  path[0, :, 1] = road + plan * np.clip(X / 10, 0, 1)
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': path}


def drive(bf, seconds, v=20.0, k=0.0, **kw):
  out = [bf.update(frame(k=k, **kw), v, True, k) for _ in range(int(seconds / DT_MDL))]
  return np.array(out) * v ** 2  # m/s^2


class TestBlendful(unittest.TestCase):
  def setUp(self):
    self.bf = Blendful()

  def test_centered_adds_nothing(self):
    push = drive(self.bf, 5.0)
    assert self.bf.trust > 0.9
    assert np.abs(push).max() < 1e-3

  def test_pulls_toward_lane_center(self):
    push = drive(self.bf, 5.0, center=0.5)
    assert push[-1] > 0.02  # + y side, where the lane center is
    assert self.bf.trust > 0.9
    assert np.all(np.diff(push) <= BUILD * DT_MDL + 1e-9)

  def test_flipping_sides_builds_slowly(self):
    k = 0.002  # 0.8 m/s^2 at 20 m/s
    drive(self.bf, 5.0, k=k, center=0.5)
    push = drive(self.bf, 5.0, k=k, center=-0.5)
    rate = np.diff(push) / DT_MDL
    assert push[-1] < 0
    assert np.all(rate >= -RELEASE - 1e-6)
    assert np.all(rate[push[:-1] <= 0] >= -BUILD - 1e-6)  # once past zero it builds
    crossing = push[1:][(push[:-1] > 0) & (push[1:] <= 0)]
    assert len(crossing) and np.all(crossing >= -BUILD * DT_MDL - 1e-9)

  def test_weak_lines_drive_laneless(self):
    clear = drive(Blendful(), 5.0, center=0.5)[-1]
    faint = Blendful()
    push = drive(faint, 5.0, center=0.5, probs=(0.1, 0.1))
    assert faint.trust < 0.25 and abs(push[-1]) < 0.25 * clear  # faint lines = trust and push scale down
    blurry = Blendful()
    push = drive(blurry, 5.0, center=0.5, stds=(0.8, 0.8))
    assert blurry.trust == 0.0 and np.abs(push).max() < 1e-6  # lines too uncertain = laneless

  def test_lone_line_holds_through_a_blink_in_a_curve(self):
    k, v = 1 / 20, 6.0
    drive(self.bf, 6.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    before = self.bf.trust
    drive(self.bf, 0.25, v=v, k=k, plan=0.4, probs=(0.1, 0.05), stds=(1.0, 0.1))
    bottom = self.bf.trust
    drive(self.bf, 2.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    assert before > 0.5
    assert bottom > 0.5 * before  # keeps latched through flicker
    assert self.bf.trust > 0.85 * before

  def test_yields_when_the_model_goes_around(self):
    drive(self.bf, 6.0)
    push = drive(self.bf, 3.0, plan=0.8)
    assert self.bf.going_around
    assert self.bf.trust < 0.05
    assert abs(push[-1]) < 0.01

  def test_resists_inside_curve_cutting(self):
    # Right curve (k > 0) where model plan cuts inside (+y = right)
    k = 0.008  # 1.8 m/s^2 at 15 m/s
    push = drive(self.bf, 5.0, v=15.0, k=k, center=0.0, plan=0.5)
    assert not self.bf.going_around
    assert self.bf.trust > 0.7
    assert push[-1] < -0.05  # pushes LEFT (negative curvature) away from inside edge

  def test_fit_does_not_grow_while_trust_falls(self):
    drive(self.bf, 5.0, center=0.3)
    for i in range(40):
      dk, trust = self.bf.dk, self.bf.trust
      p = 0.9 - 0.02 * i
      self.bf.update(frame(center=0.3, plan=-0.02 * i, probs=(p, p)), 20.0, True, 0.0)
      if self.bf.trust < trust:
        assert abs(self.bf.dk) <= abs(dk) + 1e-12

  def test_toggle_off_returns_zero_and_resets(self):
    drive(self.bf, 5.0, center=0.5)
    assert self.bf.curvature != 0.0
    assert self.bf.update(frame(center=0.5), 20.0, True, 0.0, enabled=False) == 0.0
    assert self.bf.curvature == 0.0 and self.bf.trust == 0.0

  def test_fades_below_min_speed(self):
    drive(self.bf, 5.0, v=10.0, center=0.5)
    start = self.bf.curvature
    out = np.array([self.bf.update(frame(center=0.5), 4.0, True, 0.0) for _ in range(100)])
    assert self.bf.trust == 0.0
    assert abs(out[0]) < abs(start)
    assert abs(out[-1]) < 1e-6

  def test_fades_when_inactive(self):
    drive(self.bf, 5.0, v=15.0, center=0.5)
    start = self.bf.curvature
    out = np.array([self.bf.update(frame(center=0.5), 15.0, False, 0.0) for _ in range(100)])
    assert self.bf.trust == 0.0
    assert abs(out[0]) < abs(start)
    assert abs(out[-1]) < 1e-6

  def test_config_from_env_and_camera_offset(self):
    old = {k: os.environ.get(k) for k in ("NIXPILOT_BLENDFUL_LOOKAHEAD_TIME", "NIXPILOT_CAMERA_OFFSET")}
    try:
      os.environ["NIXPILOT_BLENDFUL_LOOKAHEAD_TIME"] = "1.8"
      os.environ["NIXPILOT_CAMERA_OFFSET"] = "0.5"  # clamped to 0.35
      cfg = BlendfulConfig.from_env()
      assert cfg.lookahead_time == 1.8
      assert camera_offset_from_env() == 0.35

      intrinsics = np.array([[1000.0, 0.0, 500.0], [0.0, 1000.0, 300.0], [0.0, 0.0, 1.0]])
      vh = get_v_horizon(intrinsics, [0.0, 0.0, 0.0])
      assert vh == 300.0
      eye = np.eye(3, dtype=np.float32)
      # Zero offset is exact no-op
      np.testing.assert_array_equal(apply_camera_offset(eye, 1.22, 0.0, vh), eye)
      # Non-zero offset produces expected shear
      res = apply_camera_offset(eye, 1.22, 0.1, vh)
      np.testing.assert_almost_equal(res[0, 1], 0.1 / 1.22, decimal=5)
      np.testing.assert_almost_equal(res[0, 2], -0.1 / 1.22 * vh, decimal=4)
    finally:
      for k, v in old.items():
        if v is None:
          os.environ.pop(k, None)
        else:
          os.environ[k] = v


  def test_nonfinite_input_resets_and_recovers(self):
    drive(self.bf, 5.0, center=0.5)
    assert self.bf.curvature > 0.0
    # Single NaN model_curvature must reset instead of permanently latching NaN
    assert self.bf.update(frame(center=0.5), 20.0, True, float('nan')) == 0.0
    assert np.isfinite(self.bf.smooth) and np.isfinite(self.bf.curvature)
    # Recovers cleanly on subsequent valid frames
    recovered = drive(self.bf, 5.0, center=0.5)
    assert np.all(np.isfinite(recovered))
    assert recovered[-1] > 0.02
    # Single NaN lane line frame also resets and recovers without poisoning filters
    bad = frame(center=0.5)
    bad['lane_lines'][0, 1, 5, 0] = float('nan')
    assert self.bf.update(bad, 20.0, True, 0.0) == 0.0
    recovered2 = drive(self.bf, 5.0, center=0.5)
    assert np.all(np.isfinite(recovered2))
    assert recovered2[-1] > 0.02


if __name__ == "__main__":
  unittest.main()
