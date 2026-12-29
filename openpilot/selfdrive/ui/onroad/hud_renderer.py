import raylib_nb as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.dsp_vision_hud import DspVisionHud
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._mapd_speed_limit: float = 0.0
    self._mapd_next_limit: float = 0.0
    self._mapd_next_limit_dist: float = 0.0
    self._mapd_curve_speed: float = 0.0
    self._mapd_road_name: str = ''

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._dsp_vision_hud = DspVisionHud()

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    self._dsp_vision_hud.update(ui_state)
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    self.set_speed = car_state.vCruiseCluster
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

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
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    self._dsp_vision_hud.render_tizi(rect, self._font_bold, self._font_semi_bold, self.speed)

    if self.is_cruise_available:
      self._draw_set_speed(rect)

    self._draw_current_speed(rect)
    self._draw_mapd_hud(rect)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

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
    sign_w, sign_h = 150, 180
    sx = rect.x + rect.width - sign_w - 60
    sy = rect.y + 45

    if self._mapd_speed_limit > 0.5:
      over = self.speed > self._mapd_speed_limit + 5.0
      bg = rl.Color(255, 240, 210, 235) if over else rl.Color(245, 245, 245, 235)
      border = rl.Color(235, 90, 20, 255) if over else rl.Color(25, 25, 25, 255)
      sign_rect = rl.Rectangle(sx, sy, sign_w, sign_h)
      rl.draw_rectangle_rounded(sign_rect, 0.18, 10, bg)
      rl.draw_rectangle_rounded_lines_ex(sign_rect, 0.18, 10, 6, border)
      hdr = "LIMIT"
      hdr_sz = measure_text_cached(self._font_semi_bold, hdr, 32)
      rl.draw_text_ex(self._font_semi_bold, hdr, rl.Vector2(sx + (sign_w - hdr_sz.x) / 2, sy + 18), 32, 0, rl.Color(30, 30, 30, 255))
      val = str(round(self._mapd_speed_limit))
      val_sz = measure_text_cached(self._font_bold, val, 84)
      rl.draw_text_ex(self._font_bold, val, rl.Vector2(sx + (sign_w - val_sz.x) / 2, sy + 64), 84, 0, rl.Color(15, 15, 15, 255))

      if self._mapd_next_limit > 0.5 and abs(self._mapd_next_limit - self._mapd_speed_limit) >= 3.0 and 0.0 < self._mapd_next_limit_dist < 300.0:
        nw, nh = 120, 128
        nx, ny = sx - nw - 16, sy + 26
        dropping = self._mapd_next_limit < self._mapd_speed_limit
        nborder = rl.Color(245, 155, 25, 255) if dropping else rl.Color(90, 180, 255, 255)
        nrect = rl.Rectangle(nx, ny, nw, nh)
        rl.draw_rectangle_rounded(nrect, 0.22, 10, rl.Color(20, 20, 20, 195))
        rl.draw_rectangle_rounded_lines_ex(nrect, 0.22, 10, 4, nborder)
        nhdr = "NEXT"
        nhdr_sz = measure_text_cached(self._font_semi_bold, nhdr, 26)
        rl.draw_text_ex(self._font_semi_bold, nhdr, rl.Vector2(nx + (nw - nhdr_sz.x) / 2, ny + 12), 26, 0, nborder)
        nval = str(round(self._mapd_next_limit))
        nval_sz = measure_text_cached(self._font_bold, nval, 60)
        rl.draw_text_ex(self._font_bold, nval, rl.Vector2(nx + (nw - nval_sz.x) / 2, ny + 48), 60, 0, rl.Color(255, 255, 255, 240))

    ref_speed = self._mapd_speed_limit if self._mapd_speed_limit > 0.5 else self.speed
    if self._mapd_curve_speed > 0.5 and self._mapd_curve_speed < ref_speed - 4.0:
      clabel = f"CURVE {round(self._mapd_curve_speed)}"
      csz = measure_text_cached(self._font_bold, clabel, 32)
      cw, ch = max(sign_w, csz.x + 28), 54
      cx = rect.x + rect.width - cw - 60
      cy = sy + (sign_h + 14 if self._mapd_speed_limit > 0.5 else 0)
      rl.draw_rectangle_rounded(rl.Rectangle(cx, cy, cw, ch), 0.35, 10, rl.Color(245, 185, 25, 235))
      rl.draw_text_ex(self._font_bold, clabel, rl.Vector2(cx + (cw - csz.x) / 2, cy + 10), 32, 0, rl.Color(20, 20, 20, 255))

    if self._mapd_road_name:
      label = self._mapd_road_name[:36]
      sz = measure_text_cached(self._font_semi_bold, label, 36)
      pw, ph = sz.x + 36, 52
      px = rect.x + (rect.width - pw) / 2
      py = rect.y + rect.height - ph - 24
      rl.draw_rectangle_rounded(rl.Rectangle(px, py, pw, ph), 0.45, 10, rl.Color(0, 0, 0, 166))
      rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(px + 18, py + 8), 36, 0, rl.Color(255, 255, 255, 230))
