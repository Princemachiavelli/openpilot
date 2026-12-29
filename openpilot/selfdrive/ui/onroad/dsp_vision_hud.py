"""HUD overlay for standalone Hexagon v65 DSP V-ASM blind-spot warnings and Vision Speed/STOP signs."""

from __future__ import annotations

import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.system.ui.lib.text_measure import measure_text_cached


class DspVisionHud:
  def __init__(self) -> None:
    self.vasm_left: bool = False
    self.vasm_right: bool = False
    self.speed_limit: float = 0.0
    self.stop_detected: bool = False
    self.used_dsp: bool = False

  def update(self, ui_state) -> None:
    sm = ui_state.sm
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH

    if ui_state.received_since_started("nixpilotVasmState") and sm.alive.get("nixpilotVasmState", False):
      vasm = sm["nixpilotVasmState"]
      self.vasm_left = bool(vasm.active and vasm.leftWarning)
      self.vasm_right = bool(vasm.active and vasm.rightWarning)
    else:
      self.vasm_left = False
      self.vasm_right = False

    if ui_state.received_since_started("nixpilotVisionSigns") and sm.alive.get("nixpilotVisionSigns", False):
      vs = sm["nixpilotVisionSigns"]
      self.used_dsp = bool(vs.usedDsp)
      if vs.active and vs.speedLimitValid and vs.speedLimitMps > 0.0:
        self.speed_limit = float(vs.speedLimitMps) * speed_conversion
      else:
        self.speed_limit = 0.0
      self.stop_detected = bool(vs.active and vs.stopSignDetected)
    else:
      self.speed_limit = 0.0
      self.stop_detected = False
      self.used_dsp = False

  def _draw_vasm_bars(self, rect: rl.Rectangle, *, bar_w: float, margin: float) -> None:
    color = rl.Color(255, 140, 20, 220)
    bar_h = rect.height * 0.44
    by = rect.y + (rect.height - bar_h) / 2.0
    if self.vasm_left:
      rl.draw_rectangle_rounded(rl.Rectangle(rect.x + margin, by, bar_w, bar_h), 0.5, 6, color)
    if self.vasm_right:
      rl.draw_rectangle_rounded(rl.Rectangle(rect.x + rect.width - bar_w - margin, by, bar_w, bar_h), 0.5, 6, color)

  def render_mici(self, rect: rl.Rectangle, font_bold: rl.Font, font_semi_bold: rl.Font, speed: float) -> None:
    self._draw_vasm_bars(rect, bar_w=8.0, margin=4.0)
    bx = rect.x + 14
    by = rect.y + rect.height - 86
    if self.speed_limit > 0.5:
      w, h = 62, 72
      over = speed > self.speed_limit + 5.0
      bg = rl.Color(255, 238, 205, 235) if over else rl.Color(245, 245, 245, 235)
      border = rl.Color(235, 90, 20, 255) if over else rl.Color(30, 110, 220, 255)
      r = rl.Rectangle(bx, by, w, h)
      rl.draw_rectangle_rounded(r, 0.18, 8, bg)
      rl.draw_rectangle_rounded_lines_ex(r, 0.18, 8, 3, border)
      hdr = "CAM"
      hsz = measure_text_cached(font_semi_bold, hdr, 14)
      rl.draw_text_ex(font_semi_bold, hdr, rl.Vector2(bx + (w - hsz.x) / 2, by + 6), 14, 0, border)
      val = str(round(self.speed_limit))
      vsz = measure_text_cached(font_bold, val, 34)
      rl.draw_text_ex(font_bold, val, rl.Vector2(bx + (w - vsz.x) / 2, by + 24), 34, 0, rl.Color(15, 15, 15, 255))
      bx += w + 8

    if self.stop_detected:
      w, h = 68, 40
      sy = rect.y + rect.height - h - 14
      r = rl.Rectangle(bx, sy, w, h)
      rl.draw_rectangle_rounded(r, 0.25, 8, rl.Color(210, 25, 25, 240))
      rl.draw_rectangle_rounded_lines_ex(r, 0.25, 8, 3, rl.Color(255, 255, 255, 245))
      lbl = "STOP"
      lsz = measure_text_cached(font_bold, lbl, 20)
      rl.draw_text_ex(font_bold, lbl, rl.Vector2(bx + (w - lsz.x) / 2, sy + (h - lsz.y) / 2), 20, 0, rl.Color(255, 255, 255, 255))

  def render_tizi(self, rect: rl.Rectangle, font_bold: rl.Font, font_semi_bold: rl.Font, speed: float) -> None:
    self._draw_vasm_bars(rect, bar_w=16.0, margin=8.0)
    bx = rect.x + 60
    by = rect.y + rect.height - 190
    if self.speed_limit > 0.5:
      w, h = 136, 160
      over = speed > self.speed_limit + 5.0
      bg = rl.Color(255, 238, 205, 235) if over else rl.Color(245, 245, 245, 235)
      border = rl.Color(235, 90, 20, 255) if over else rl.Color(30, 110, 220, 255)
      r = rl.Rectangle(bx, by, w, h)
      rl.draw_rectangle_rounded(r, 0.18, 10, bg)
      rl.draw_rectangle_rounded_lines_ex(r, 0.18, 10, 5, border)
      hdr = "CAM"
      hsz = measure_text_cached(font_semi_bold, hdr, 28)
      rl.draw_text_ex(font_semi_bold, hdr, rl.Vector2(bx + (w - hsz.x) / 2, by + 14), 28, 0, border)
      val = str(round(self.speed_limit))
      vsz = measure_text_cached(font_bold, val, 72)
      rl.draw_text_ex(font_bold, val, rl.Vector2(bx + (w - vsz.x) / 2, by + 56), 72, 0, rl.Color(15, 15, 15, 255))
      bx += w + 18

    if self.stop_detected:
      w, h = 148, 86
      sy = rect.y + rect.height - h - 30
      r = rl.Rectangle(bx, sy, w, h)
      rl.draw_rectangle_rounded(r, 0.25, 10, rl.Color(210, 25, 25, 240))
      rl.draw_rectangle_rounded_lines_ex(r, 0.25, 10, 5, rl.Color(255, 255, 255, 245))
      lbl = "STOP"
      lsz = measure_text_cached(font_bold, lbl, 42)
      rl.draw_text_ex(font_bold, lbl, rl.Vector2(bx + (w - lsz.x) / 2, sy + (h - lsz.y) / 2), 42, 0, rl.Color(255, 255, 255, 255))
