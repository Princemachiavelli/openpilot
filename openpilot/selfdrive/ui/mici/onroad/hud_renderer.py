import math
import time
import numpy as np
import raylib_nb as rl
from dataclasses import dataclass
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import (
  BLINKER_TURN_MAX_SPEED,
  NAV_TURN_MODS,
  NAV_TURN_TYPES,
  advise_lane_prep,
  classify_nav_maneuver,
  has_active_nav_route,
)
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, glow_highlight_texture
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import SHADOW_ALPHA, SHADOW_OFFSET, SHADOW_SIGMA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade, lerp_color
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.onroad.dsp_vision_hud import DspVisionHud
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus, ChestnutState
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter


# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds
WHEEL_PERSISTENCE = 3.0  # seconds
WHEEL_SIZE = 52
WHEEL_WHITE = rl.Color(255, 255, 255, 255)
WHEEL_GREEN = rl.Color(0, 255, 64, 255)
WHEEL_ORANGE = rl.Color(255, 115, 0, 255)


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112
  personality: int = 72


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()
SHADOW_PAD = 3 * SHADOW_SIGMA
_text_shadows: dict[tuple, np.ndarray] = {}


def _text_shadow(font: rl.Font, text: str, size: int, clip: rl.Rectangle) -> np.ndarray:
  """Blurred alpha of the text at 1x, outside the text. Read back from the screen, which is then restored"""
  rl.cpu.target_raylib()
  screen = rl.cpu.screen()
  k = screen.shape[1] // gui_app.width
  text_size = measure_text_cached(font, text, size)
  w, h = min(int(text_size.x) + 1, gui_app.width), min(int(text_size.y) + 1, gui_app.height)
  region = screen[screen.shape[0] - h * k:, :w * k]
  saved = region.copy()
  region[:] = 0
  rl.begin_scissor_mode(0, 0, w, h)
  rl.draw_text_ex(font, text, rl.Vector2(0, 0), size, 0, rl.WHITE)
  rl.cpu.target_raylib()
  rl.begin_scissor_mode(int(clip.x), int(clip.y), int(clip.width), int(clip.height))
  alpha = np.pad(region[::-1, :, 0].reshape(h, k, w, k).mean(axis=(1, 3)) / 255, SHADOW_PAD)
  region[:] = saved

  ys, xs = (np.arange(n) for n in alpha.shape)
  shadow = np.exp(-np.subtract.outer(ys, ys) ** 2 / (2 * SHADOW_SIGMA ** 2)) @ alpha @ np.exp(-np.subtract.outer(xs, xs) ** 2 / (2 * SHADOW_SIGMA ** 2))
  shadow *= (1 - np.roll(alpha, -SHADOW_OFFSET, axis=0)) / (2 * math.pi * SHADOW_SIGMA ** 2)
  return np.ascontiguousarray(np.rint(255 * shadow), dtype=np.uint8)


def _draw_text(font: rl.Font, text: str, pos: rl.Vector2, size: int, alpha: float, clip: rl.Rectangle) -> None:
  key = (font.texture.id, text, size)
  if key not in _text_shadows:
    _text_shadows[key] = _text_shadow(font, text, size, clip)
  shadow = _text_shadows[key]
  h, w = shadow.shape
  rl.cpu.target_raylib()
  rl.cpu.blit(shadow, w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(pos.x - SHADOW_PAD, pos.y - SHADOW_PAD + SHADOW_OFFSET, w, h),
              rl.Vector2(0, 0), 0.0, rl.Color(0, 0, 0, int(255 * SHADOW_ALPHA * alpha)), True)
  rl.draw_text_ex(font, text, pos, size, 0, rl.Color(255, 255, 255, int(255 * 0.9 * alpha)))


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self._personality = ''
    self._show_personality = False
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._chestnut_fade_time: float = 0
    self._mapd_speed_limit: float = 0.0
    self._mapd_next_limit: float = 0.0
    self._mapd_next_limit_dist: float = 0.0
    self._mapd_curve_speed: float = 0.0
    self._mapd_road_name: str = ''
    self._early_e2e_nav: bool = False
    self._confirm_nav_turns: bool = False
    self._e2e_param_frame: int = -1
    self._lane_prep_side: str = ""
    self._lane_prep_cand: str = ""
    self._lane_prep_cand_since: float = 0.0
    self._lane_prep_clear_since: float = 0.0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False
    self._wheel_changed_time: float = 0.0
    self._wheel_state_key: tuple | None = None
    self._right_bottom_y: float = 0.0

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._torque_bar = TorqueBar()
    self._dsp_vision_hud = DspVisionHud()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', WHEEL_SIZE, WHEEL_SIZE)
    self._txt_wheel_highlight = glow_highlight_texture('icons_mici/wheel.png', WHEEL_SIZE)
    self._txt_chestnut: rl.Texture = gui_app.texture('icons_mici/chestnut.png', 48, 36)
    self._txt_chestnut_green: rl.Texture = gui_app.texture('icons_mici/chestnut_green.png', 48, 36)
    self._txt_chestnut_orange: rl.Texture = gui_app.texture('icons_mici/chestnut_orange.png', 61, 36)
    self._chestnut_icon: rl.Texture | None = None
    self._status = StatusFade(0.1)
    self._wheel_critical_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_angle_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._set_speed_alpha = 0.0
    self._personality_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._chestnut_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_torque_bar_hidden(self, hidden: bool):
    self._torque_bar.set_hidden(hidden)

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(self._set_speed_alpha > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    personality = str(sm['selfdriveState'].personality) if ui_state.received_since_started("selfdriveState") else ''
    if self._personality and personality != self._personality:
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = True
    self._personality = personality
    self._dsp_vision_hud.update(ui_state)
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    set_speed = car_state.vCruiseCluster
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = False
    if self._engaged and not engaged:
      self._set_speed_changed_time = 0
    if engaged != self._engaged:
      self._chestnut_fade_time = rl.get_time() if engaged else 0
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

    if ui_state.received_since_started("mapdOut") and sm.alive["mapdOut"]:
      mapd = sm["mapdOut"]
      if mapd.tileLoaded:
        self._mapd_speed_limit = float(mapd.speedLimit) * speed_conversion if mapd.speedLimit > 0 else 0.0
        self._mapd_next_limit = float(mapd.nextSpeedLimit) * speed_conversion if mapd.nextSpeedLimit > 0 else 0.0
        self._mapd_next_limit_dist = float(mapd.nextSpeedLimitDistance) if mapd.nextSpeedLimitDistance > 0 else 0.0
        self._mapd_curve_speed = float(mapd.mapCurveSpeed) * speed_conversion if mapd.mapCurveSpeed > 0 else 0.0
        self._mapd_road_name = str(mapd.roadName or mapd.wayName or "")
      else:
        self._mapd_speed_limit = 0.0
        self._mapd_next_limit = 0.0
        self._mapd_next_limit_dist = 0.0
        self._mapd_curve_speed = 0.0
        self._mapd_road_name = ""
    else:
      self._mapd_speed_limit = 0.0
      self._mapd_next_limit = 0.0
      self._mapd_next_limit_dist = 0.0
      self._mapd_curve_speed = 0.0
      self._mapd_road_name = ""

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""

    self._torque_bar.render(rect)
    self._dsp_vision_hud.render_mici(rect, self._font_bold, self._font_semi_bold, self.speed)

    if self.is_cruise_set:
      self._draw_set_speed(rect)

    self._right_bottom_y = rect.y + rect.height - 12
    self._draw_mapd_hud(rect)
    self._draw_mads_badge(rect)
    self._draw_e2e_badge(rect)
    self._draw_model_source(rect)

  def render_steering_wheel(self, rect: rl.Rectangle) -> None:
    """Draw the steering wheel centered at the bottom of rect, after render() has updated state."""
    self._draw_steering_wheel(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    loading = ui_state.chestnut_state == ChestnutState.LOADING
    if loading:
      icon = self._txt_chestnut
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif ui_state.chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon = self._txt_chestnut_orange
      opacity = 1.0
    elif ui_state.chestnut_state == ChestnutState.ACTIVE:
      icon = self._txt_chestnut_green
      opacity = 1.0
    else:
      return

    if icon is not self._chestnut_icon:
      self._chestnut_fade_time = rl.get_time()
      self._chestnut_icon = icon
    visible = loading or rl.get_time() - self._chestnut_fade_time < SET_SPEED_PERSISTENCE
    alpha = self._chestnut_alpha_filter.update(visible)
    if alpha < 1e-2:
      return

    pos = rl.Vector2(rect.x + 14, rect.y + rect.height - 10 - icon.height)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    lat_active = ui_state.received_since_started('carControl') and bool(ui_state.sm['carControl'].latActive)
    state_key = (ui_state.status, lat_active, self._show_wheel_critical)
    if state_key != self._wheel_state_key:
      self._wheel_state_key = state_key
      self._wheel_changed_time = rl.get_time()

    visible = self._show_wheel_critical or (0 < rl.get_time() - self._wheel_changed_time < WHEEL_PERSISTENCE)
    fade = self._wheel_alpha_filter.update(1.0 if visible else 0.0)
    if fade < 1e-2:
      return

    engaged = self._status.weight(UIStatus.ENGAGED)
    critical = self._wheel_critical_filter.update(self._show_wheel_critical) * engaged
    status_color = self._status.color({UIStatus.ENGAGED: WHEEL_GREEN, UIStatus.OVERRIDE: WHEEL_WHITE, UIStatus.DISENGAGED: WHEEL_WHITE})
    wheel_color = lerp_color(status_color, WHEEL_ORANGE, critical)
    wheel_txt = self._txt_wheel

    # pos
    pos_x = int(rect.x + rect.width / 2)
    pos_y = int(rect.y + rect.height - 10 - wheel_txt.height / 2)
    # ease between the live angle and rest on ignition changes; carState keeps its last angle once stopped
    rotation = -ui_state.sm['carState'].steeringAngleDeg * self._wheel_angle_filter.update(ui_state.started and ui_state.received_since_started('carState'))

    alpha = 255 * (1 - (1 - DIMMED_ICON_ALPHA) * self._status.weight(UIStatus.DISENGAGED)) * fade
    rl.draw_texture_pro(wheel_txt, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(wheel_color.r, wheel_color.g, wheel_color.b, int(alpha)))
    rl.draw_texture_pro(self._txt_wheel_highlight, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(255, 255, 255, int(alpha * engaged)))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    visible = 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and self._can_draw_top_icons
    engaged = 1 - self._status.weight(UIStatus.DISENGAGED)
    alpha = self._set_speed_alpha_filter.update(visible and not self._show_personality) * engaged
    personality_alpha = self._personality_alpha_filter.update(visible and self._show_personality)
    self._set_speed_alpha = max(alpha, personality_alpha)

    if personality_alpha > 1e-2:
      _draw_text(self._font_bold, tr(self._personality), rl.Vector2(rect.x + 17, rect.y + 6), FONT_SIZES.personality, personality_alpha, rect)
      _draw_text(self._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), FONT_SIZES.max_speed, personality_alpha, rect)
    if alpha < 1e-2:
      return

    x = rect.x
    y = rect.y

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    _draw_text(self._font_display, set_speed_text, rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4), FONT_SIZES.set_speed, alpha, rect)
    _draw_text(self._font_semi_bold, tr("MAX"), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4), FONT_SIZES.max_speed, alpha, rect)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)

  def _draw_mapd_hud(self, rect: rl.Rectangle) -> None:
    sign_w, sign_h = 68, 82
    sx = rect.x + rect.width - sign_w - 14
    sy = rect.y + 12

    if self._mapd_speed_limit > 0.5:
      over = self.speed > self._mapd_speed_limit + 5.0
      bg = rl.Color(255, 240, 210, 235) if over else rl.Color(245, 245, 245, 235)
      border = rl.Color(235, 90, 20, 255) if over else rl.Color(25, 25, 25, 255)
      sign_rect = rl.Rectangle(sx, sy, sign_w, sign_h)
      rl.draw_rectangle_rounded(sign_rect, 0.18, 8, bg)
      rl.draw_rectangle_rounded_lines_ex(sign_rect, 0.18, 8, 3, border)
      hdr = "LIMIT"
      hdr_sz = measure_text_cached(self._font_semi_bold, hdr, 16)
      rl.draw_text_ex(self._font_semi_bold, hdr, rl.Vector2(sx + (sign_w - hdr_sz.x) / 2, sy + 7), 16, 0, rl.Color(30, 30, 30, 255))
      val = str(round(self._mapd_speed_limit))
      val_sz = measure_text_cached(self._font_bold, val, 40)
      rl.draw_text_ex(self._font_bold, val, rl.Vector2(sx + (sign_w - val_sz.x) / 2, sy + 28), 40, 0, rl.Color(15, 15, 15, 255))

      # Upcoming speed limit preview badge left of the current LIMIT sign
      if self._mapd_next_limit > 0.5 and abs(self._mapd_next_limit - self._mapd_speed_limit) >= 3.0 and 0.0 < self._mapd_next_limit_dist < 300.0:
        nw, nh = 54, 58
        nx, ny = sx - nw - 8, sy + 12
        dropping = self._mapd_next_limit < self._mapd_speed_limit
        nborder = rl.Color(245, 155, 25, 255) if dropping else rl.Color(90, 180, 255, 255)
        nrect = rl.Rectangle(nx, ny, nw, nh)
        rl.draw_rectangle_rounded(nrect, 0.22, 8, rl.Color(20, 20, 20, 195))
        rl.draw_rectangle_rounded_lines_ex(nrect, 0.22, 8, 2, nborder)
        nhdr = "NEXT"
        nhdr_sz = measure_text_cached(self._font_semi_bold, nhdr, 13)
        rl.draw_text_ex(self._font_semi_bold, nhdr, rl.Vector2(nx + (nw - nhdr_sz.x) / 2, ny + 5), 13, 0, nborder)
        nval = str(round(self._mapd_next_limit))
        nval_sz = measure_text_cached(self._font_bold, nval, 28)
        rl.draw_text_ex(self._font_bold, nval, rl.Vector2(nx + (nw - nval_sz.x) / 2, ny + 22), 28, 0, rl.Color(255, 255, 255, 240))

    # Upcoming curve speed advisory badge below the LIMIT sign (only when openpilot controls longitudinal)
    ref_speed = self._mapd_speed_limit if self._mapd_speed_limit > 0.5 else self.speed
    if ui_state.has_longitudinal_control and self._mapd_curve_speed > 0.5 and self._mapd_curve_speed < ref_speed - 4.0:
      clabel = f"CRV {round(self._mapd_curve_speed)}"
      csz = measure_text_cached(self._font_bold, clabel, 16)
      cw, ch = max(sign_w, csz.x + 14), 28
      cx = rect.x + rect.width - cw - 14
      cy = sy + (sign_h + 6 if self._mapd_speed_limit > 0.5 else 0)
      rl.draw_rectangle_rounded(rl.Rectangle(cx, cy, cw, ch), 0.35, 8, rl.Color(245, 185, 25, 235))
      rl.draw_text_ex(self._font_bold, clabel, rl.Vector2(cx + (cw - csz.x) / 2, cy + 5), 16, 0, rl.Color(20, 20, 20, 255))

    if self._mapd_road_name:
      label = self._mapd_road_name[:22]
      sz = measure_text_cached(self._font_semi_bold, label, 20)
      pw, ph = sz.x + 18, 28
      px = rect.x + rect.width - pw - 12
      py = self._right_bottom_y - ph
      self._right_bottom_y = py - 6
      rl.draw_rectangle_rounded(rl.Rectangle(px, py, pw, ph), 0.45, 8, rl.Color(0, 0, 0, 150))
      rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(px + 9, py + 4), 20, 0, rl.Color(255, 255, 255, 225))

  def _draw_mads_badge(self, rect: rl.Rectangle) -> None:
    if ui_state.CP is None or not (ui_state.CP.alternativeExperience & 4):
      return
    sm = ui_state.sm
    if not ui_state.received_since_started("carControl"):
      return
    cc = sm["carControl"]
    if not cc.enabled:
      return
    lat_active = bool(cc.latActive)
    acc_active = bool(sm["carState"].cruiseState.enabled) if ui_state.received_since_started("carState") else False
    label = "MADS+ACC" if (lat_active and acc_active) else ("MADS" if lat_active else "MADS PAUSE")
    bg = rl.Color(25, 165, 70, 210) if lat_active else rl.Color(45, 45, 45, 195)
    fg = rl.Color(255, 255, 255, 240) if lat_active else rl.Color(210, 210, 210, 220)
    sz = measure_text_cached(self._font_semi_bold, label, 16)
    pw, ph = sz.x + 16, 26
    px = rect.x + rect.width - pw - 12
    py = self._right_bottom_y - ph
    self._right_bottom_y = py - 6
    rl.draw_rectangle_rounded(rl.Rectangle(px, py, pw, ph), 0.45, 8, bg)
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(px + 8, py + 5), 16, 0, fg)

  def _draw_e2e_badge(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    if self._e2e_param_frame < 0 or sm.frame - self._e2e_param_frame >= 60:
      self._early_e2e_nav = ui_state.params.get_bool("EarlyE2ENavEnabled")
      self._confirm_nav_turns = ui_state.params.get_bool("EarlyE2EConfirmTurns")
      self._e2e_param_frame = sm.frame
    if not self._early_e2e_nav:
      return
    label = "E2E"
    bg = rl.Color(30, 85, 130, 200)
    fg = rl.Color(235, 245, 255, 235)
    lat_active = ui_state.received_since_started("carControl") and bool(sm["carControl"].latActive)
    if lat_active and ui_state.received_since_started("modelV2"):
      ds = sm["modelV2"].meta.desireState
      turn_l = len(ds) > int(log.Desire.turnLeft) and ds[int(log.Desire.turnLeft)] >= 0.1
      turn_r = len(ds) > int(log.Desire.turnRight) and ds[int(log.Desire.turnRight)] >= 0.1
      keep_l = len(ds) > int(log.Desire.keepLeft) and ds[int(log.Desire.keepLeft)] >= 0.1
      keep_r = len(ds) > int(log.Desire.keepRight) and ds[int(log.Desire.keepRight)] >= 0.1
      if turn_l:
        label = "TURN L"
        bg = rl.Color(25, 165, 70, 225)
      elif turn_r:
        label = "TURN R"
        bg = rl.Color(25, 165, 70, 225)
      elif keep_l:
        label = "KEEP L"
        bg = rl.Color(20, 150, 120, 225)
      elif keep_r:
        label = "KEEP R"
        bg = rl.Color(20, 150, 120, 225)
      elif ui_state.received_since_started("carState"):
        cs = sm["carState"]
        nav_valid = sm.valid["navInstruction"] and sm.alive["navInstruction"]
        ni = sm["navInstruction"] if nav_valid else None
        if has_active_nav_route(ni):
          nav_desire, is_turn = classify_nav_maneuver(ni.maneuverType, ni.maneuverModifier, ni.maneuverDistance, cs.vEgo)
          dist_m = max(0.0, float(ni.maneuverDistance))
          if ui_state.is_metric:
            dist_str = f"{round(dist_m / 50) * 50}m" if dist_m >= 200.0 else f"{round(dist_m)}m"
          else:
            dist_ft = dist_m * CV.METER_TO_FOOT
            dist_str = f"{dist_m * CV.METER_TO_MILE:.1f}mi" if dist_ft >= 1000.0 else f"{round(dist_ft / 10) * 10}ft"
          if nav_desire != log.Desire.none:
            self._lane_prep_side = ""
            self._lane_prep_cand = ""
            side = "L" if nav_desire in (log.Desire.turnLeft, log.Desire.keepLeft) else "R"
            matching = (side == "L" and cs.leftBlinker and not cs.rightBlinker) or \
                       (side == "R" and cs.rightBlinker and not cs.leftBlinker)
            prefix = "SIG" if (is_turn and self._confirm_nav_turns and not matching) else ("NAV" if is_turn else "KEEP")
            label = f"{prefix} {side} {dist_str}"
            bg = rl.Color(225, 150, 20, 225) if is_turn else rl.Color(20, 130, 150, 220)
            fg = rl.Color(20, 20, 20, 255) if is_turn else rl.Color(240, 250, 255, 240)
          elif (cs.leftBlinker != cs.rightBlinker) and cs.vEgo < 20.0 * CV.MPH_TO_MS and 0.0 < dist_m < 400.0:
            self._lane_prep_side = ""
            self._lane_prep_cand = ""
            mtype = (ni.maneuverType or "").strip().lower()
            mmod = (ni.maneuverModifier or "").strip().lower()
            if mtype in NAV_TURN_TYPES and mmod in NAV_TURN_MODS:
              wants_left = "left" in mmod
              if (wants_left and cs.leftBlinker) or ((not wants_left) and cs.rightBlinker):
                label = f"WAIT {'L' if wants_left else 'R'} {dist_str}"
                bg = rl.Color(45, 110, 165, 220)
                fg = rl.Color(240, 248, 255, 245)
          else:
            now = time.monotonic()
            raw_side, _ = advise_lane_prep(ni, sm["modelV2"], cs)
            if raw_side:
              self._lane_prep_clear_since = 0.0
              if raw_side != self._lane_prep_cand:
                self._lane_prep_cand = raw_side
                self._lane_prep_cand_since = now
              elif now - self._lane_prep_cand_since >= 0.7:
                self._lane_prep_side = raw_side
            else:
              self._lane_prep_cand = ""
              if cs.leftBlinker != cs.rightBlinker:
                self._lane_prep_side = ""
              elif self._lane_prep_side:
                if self._lane_prep_clear_since == 0.0:
                  self._lane_prep_clear_since = now
                elif now - self._lane_prep_clear_since >= 0.5:
                  self._lane_prep_side = ""
                  self._lane_prep_clear_since = 0.0
            if self._lane_prep_side:
              label = f"MOVE {self._lane_prep_side} {dist_str}"
              bg = rl.Color(65, 115, 185, 225)
              fg = rl.Color(245, 250, 255, 250)
        elif (cs.leftBlinker != cs.rightBlinker) and cs.vEgo < BLINKER_TURN_MAX_SPEED:
          self._lane_prep_side = ""
          self._lane_prep_cand = ""
          label = "ARM L" if cs.leftBlinker else "ARM R"
          bg = rl.Color(225, 150, 20, 225)
          fg = rl.Color(20, 20, 20, 255)
        else:
          self._lane_prep_side = ""
          self._lane_prep_cand = ""
    sz = measure_text_cached(self._font_semi_bold, label, 16)
    pw, ph = sz.x + 16, 26
    px = rect.x + rect.width - pw - 12
    py = self._right_bottom_y - ph
    self._right_bottom_y = py - 6
    rl.draw_rectangle_rounded(rl.Rectangle(px, py, pw, ph), 0.45, 8, bg)
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(px + 8, py + 5), 16, 0, fg)
