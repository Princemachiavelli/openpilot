import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
BLINKER_TURN_MAX_SPEED = 20 * CV.MPH_TO_MS
LANE_CHANGE_ABORT_SPEED = 8 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
TURN_DESIRE_MIN_SPEED = 0.3
TURN_DESIRE_REPULSE_TIME = 1.2
TURN_PROB_ACTIVE = 0.05
TURN_EXECUTED_STEER_DEG = 45.0
STOP_PAUSE_MAX_SPEED = 0.8
OPPOSING_STEER_TIME = 0.25
OPPOSING_STEER_TORQUE_MIN = 80.0
OPPOSITE_CURVE_STEER_DEG = 18.0
OPPOSITE_CURVE_ABORT_STEER_DEG = 25.0

NAV_TURN_MAX_SPEED = 25 * CV.MPH_TO_MS
NAV_KEEP_MAX_SPEED = 75 * CV.MPH_TO_MS
NAV_TURN_DIST_MIN = 15.0
NAV_LEFT_TURN_DIST_MIN = 18.0
NAV_RIGHT_TURN_DIST_MIN = 15.0
NAV_RIGHT_TURN_BLINKER_DIST_MIN = 20.0
NAV_RIGHT_TURN_BLINKER_DIST_TIME = 2.0
NAV_RIGHT_TURN_BLINKER_MIN_SPEED = 1.5
NAV_TURN_DIST_MAX = 32.0
NAV_TURN_DIST_TIME = 1.6
NAV_LEFT_TURN_DIST_TIME = 2.0
NAV_RIGHT_TURN_DIST_TIME = 1.6
RIGHT_APPROACH_DIST_MIN = 15.0
RIGHT_APPROACH_DIST_MAX = 55.0
RIGHT_APPROACH_MIN_SPEED = 2.2
NAV_TURN_PRELANE_SUPPRESS_DIST = 35.0
NAV_DIST_EXTRAP_MAX_S = 1.1
NAV_KEEP_DIST_MIN = 60.0
NAV_KEEP_DIST_MAX = 300.0
NAV_KEEP_DIST_TIME = 8.0
NAV_PAST_MANEUVER_MIN = -15.0
NAV_STEP_JUMP_DIST = 15.0

NAV_TURN_TYPES = frozenset({"turn", "end of road", "continue"})
NAV_TURN_MODS = frozenset({"left", "sharp left", "right", "sharp right"})
NAV_KEEP_TYPES = frozenset({"off ramp", "fork", "on ramp", "merge"})
NAV_KEEP_MODS = frozenset({"slight left", "slight right"})

LANE_PREP_HIGHWAY_TYPES = frozenset({"off ramp", "fork"})
LANE_PREP_HIGHWAY_MIN_SPEED = 10 * CV.MPH_TO_MS
LANE_PREP_HIGHWAY_DIST_MIN = 650.0
LANE_PREP_HIGHWAY_DIST_MAX = 1000.0
LANE_PREP_HIGHWAY_DIST_TIME = 30.0
LANE_PREP_TURN_MIN_SPEED = 10 * CV.MPH_TO_MS
LANE_PREP_TURN_DIST_MIN = 120.0
LANE_PREP_TURN_DIST_MAX = 350.0
LANE_PREP_TURN_DIST_TIME = 18.0
LANE_PREP_LANE_WIDTH_M = 3.5
LANE_PREP_RIGHT_STD_MAX = 3.0
LANE_PREP_LEFT_STD_MAX = 2.5
LANE_PREP_ADJ_LINE_PROB_MIN = 0.45


def has_active_nav_route(nav_instruction) -> bool:
  if nav_instruction is None:
    return False
  mtype = (str(getattr(nav_instruction, "maneuverType", "") or "")).strip()
  if not mtype:
    return False
  dist = float(getattr(nav_instruction, "maneuverDistance", float("nan")))
  return math.isfinite(dist)


def classify_nav_maneuver(maneuver_type: str, maneuver_modifier: str, maneuver_distance: float,
                          v_ego: float, right_blinker: bool = False) -> tuple[int, bool]:
  """Map Mapbox navInstruction fields + ego speed into (log.Desire, is_90deg_turn).

  Returns (Desire.none, False) when out of range, straight/uturn, too fast for a 90-deg turn,
  or invalid.
  """
  if not math.isfinite(maneuver_distance) or maneuver_distance < NAV_PAST_MANEUVER_MIN:
    return log.Desire.none, False

  mtype = (maneuver_type or "").strip().lower()
  mmod = (maneuver_modifier or "").strip().lower()
  if "uturn" in mmod:
    return log.Desire.none, False

  is_left = "left" in mmod
  is_right = "right" in mmod
  if is_left == is_right:
    return log.Desire.none, False

  if mtype in NAV_TURN_TYPES and mmod in NAV_TURN_MODS:
    if is_left:
      dist_min = NAV_LEFT_TURN_DIST_MIN
      dist_time = NAV_LEFT_TURN_DIST_TIME
    elif right_blinker and v_ego >= NAV_RIGHT_TURN_BLINKER_MIN_SPEED:
      dist_min = NAV_RIGHT_TURN_BLINKER_DIST_MIN
      dist_time = NAV_RIGHT_TURN_BLINKER_DIST_TIME
    else:
      dist_min = NAV_RIGHT_TURN_DIST_MIN
      dist_time = NAV_RIGHT_TURN_DIST_TIME
    turn_window = max(dist_min, min(NAV_TURN_DIST_MAX, v_ego * dist_time))
    if maneuver_distance <= turn_window and v_ego <= NAV_TURN_MAX_SPEED:
      return (log.Desire.turnLeft if is_left else log.Desire.turnRight), True
    return log.Desire.none, False

  if mtype in NAV_KEEP_TYPES or mmod in NAV_KEEP_MODS:
    keep_window = max(NAV_KEEP_DIST_MIN, min(NAV_KEEP_DIST_MAX, v_ego * NAV_KEEP_DIST_TIME))
    if maneuver_distance <= keep_window and v_ego <= NAV_KEEP_MAX_SPEED:
      return (log.Desire.keepLeft if is_left else log.Desire.keepRight), False

  return log.Desire.none, False


def right_turn_approach_distance(nav_instruction, carstate, desire: int, lane_change_state: int,
                                 lat_active: bool, early_e2e_nav: bool) -> float | None:
  """Return remaining distance (m) when approaching a blinker-confirmed nav right turn before turn-in.

  Used by modeld to apply a gentle, bounded left-of-lane pre-positioning bias on wide intersections
  so tighter right turns open their arc radius closer to the vehicle EPS limit.
  """
  if not early_e2e_nav or not lat_active:
    return None
  if desire != log.Desire.none or lane_change_state != LaneChangeState.off:
    return None
  if not has_active_nav_route(nav_instruction):
    return None
  if not bool(getattr(carstate, "rightBlinker", False)) or bool(getattr(carstate, "leftBlinker", False)):
    return None
  if bool(getattr(carstate, "leftBlindspot", False)) or bool(getattr(carstate, "steeringPressed", False)):
    return None
  v_ego = float(getattr(carstate, "vEgo", 0.0))
  if v_ego < RIGHT_APPROACH_MIN_SPEED or v_ego > NAV_TURN_MAX_SPEED:
    return None
  mtype = (str(getattr(nav_instruction, "maneuverType", "") or "")).strip().lower()
  mmod = (str(getattr(nav_instruction, "maneuverModifier", "") or "")).strip().lower()
  if mtype not in NAV_TURN_TYPES or mmod not in ("right", "sharp right"):
    return None
  dist = float(getattr(nav_instruction, "maneuverDistance", float("nan")))
  if not math.isfinite(dist) or not (RIGHT_APPROACH_DIST_MIN <= dist <= RIGHT_APPROACH_DIST_MAX):
    return None
  return dist


def _active_edge_lanes(lanes, side: str) -> int | None:
  """Count active lanes on the target edge ('L' or 'R') from NavInstruction.lanes.

  Returns None if all lanes are active (no lane change needed) or int >= 1 for how many
  edge lanes are valid for the upcoming maneuver.
  """
  if not lanes:
    return 1
  flags = [bool(getattr(lane, "active", False)) for lane in lanes]
  if not any(flags):
    return 1
  if all(flags):
    return None
  seq = flags if side == "L" else reversed(flags)
  edge_count = 0
  for active in seq:
    if active:
      edge_count += 1
    else:
      break
  return max(1, edge_count)


def advise_lane_prep(nav_instruction, model_v2, carstate) -> tuple[str, float]:
  """Stateless, advisory-only freeway/turn lane-prep recommendation.

  Returns ('L' | 'R', dist_m) when vision road edges + adjacent lane lines suggest the vehicle
  is outside the target exit/turn lanes well ahead of the maneuver; otherwise ('', 0.0).
  Never injects a model desire or interferes with driver steering.
  """
  if not has_active_nav_route(nav_instruction) or model_v2 is None or carstate is None:
    return "", 0.0

  mtype = (str(getattr(nav_instruction, "maneuverType", "") or "")).strip().lower()
  mmod = (str(getattr(nav_instruction, "maneuverModifier", "") or "")).strip().lower()
  dist = float(getattr(nav_instruction, "maneuverDistance", float("nan")))
  v_ego = float(getattr(carstate, "vEgo", 0.0))
  if not math.isfinite(dist) or dist <= 0.0 or "uturn" in mmod:
    return "", 0.0

  is_left = "left" in mmod
  is_right = "right" in mmod
  if is_left == is_right:
    return "", 0.0
  side = "L" if is_left else "R"

  # Stay quiet once inside the active maneuver window (KEEP / NAV / TURN takes over)
  active_desire, _ = classify_nav_maneuver(mtype, mmod, dist, v_ego)
  if active_desire != log.Desire.none:
    return "", 0.0

  # Stay quiet while driver is already signaling in the target direction
  if (side == "L" and carstate.leftBlinker and not carstate.rightBlinker) or \
     (side == "R" and carstate.rightBlinker and not carstate.leftBlinker):
    return "", 0.0

  # Check speed-scaled advisory lookahead window
  if mtype in LANE_PREP_HIGHWAY_TYPES or mmod in NAV_KEEP_MODS:
    if v_ego < LANE_PREP_HIGHWAY_MIN_SPEED:
      return "", 0.0
    prep_window = max(LANE_PREP_HIGHWAY_DIST_MIN, min(LANE_PREP_HIGHWAY_DIST_MAX, v_ego * LANE_PREP_HIGHWAY_DIST_TIME))
    if dist > prep_window:
      return "", 0.0
  elif mtype in NAV_TURN_TYPES and mmod in NAV_TURN_MODS:
    if v_ego < LANE_PREP_TURN_MIN_SPEED:
      return "", 0.0
    prep_window = max(LANE_PREP_TURN_DIST_MIN, min(LANE_PREP_TURN_DIST_MAX, v_ego * LANE_PREP_TURN_DIST_TIME))
    if dist > prep_window:
      return "", 0.0
  else:
    return "", 0.0

  active_lanes = _active_edge_lanes(getattr(nav_instruction, "lanes", None), side)
  if active_lanes is None:
    return "", 0.0

  road_edges = getattr(model_v2, "roadEdges", None)
  road_edge_stds = getattr(model_v2, "roadEdgeStds", None)
  lane_line_probs = getattr(model_v2, "laneLineProbs", None)
  if not road_edges or len(road_edges) < 2 or not road_edge_stds or len(road_edge_stds) < 2:
    return "", 0.0
  if not lane_line_probs or len(lane_line_probs) < 4:
    return "", 0.0

  if side == "R":
    re_y = getattr(road_edges[1], "y", None)
    if not re_y:
      return "", 0.0
    re_dist = float(re_y[0])
    re_std = float(road_edge_stds[1])
    far_right_p = float(lane_line_probs[3])
    if re_std >= LANE_PREP_RIGHT_STD_MAX:
      return "", 0.0
    if active_lanes == 1:
      if re_dist >= 5.2 or (re_dist >= 4.5 and far_right_p >= LANE_PREP_ADJ_LINE_PROB_MIN):
        return "R", dist
    else:
      thresh = 2.2 + LANE_PREP_LANE_WIDTH_M * active_lanes
      if re_dist >= thresh and far_right_p >= LANE_PREP_ADJ_LINE_PROB_MIN:
        return "R", dist
  else:
    le_y = getattr(road_edges[0], "y", None)
    if not le_y:
      return "", 0.0
    le_dist = -float(le_y[0])
    le_std = float(road_edge_stds[0])
    far_left_p = float(lane_line_probs[0])
    if le_std >= LANE_PREP_LEFT_STD_MAX or far_left_p < LANE_PREP_ADJ_LINE_PROB_MIN:
      return "", 0.0
    thresh = 2.0 + LANE_PREP_LANE_WIDTH_M * active_lanes
    if le_dist >= thresh:
      return "L", dist

  return "", 0.0


def _is_opposing_steer(carstate, target_desire: int) -> bool:
  if not carstate.steeringPressed:
    return False
  torque = float(getattr(carstate, "steeringTorque", 0.0))
  if target_desire in (log.Desire.turnLeft, log.Desire.keepLeft):
    return torque <= -OPPOSING_STEER_TORQUE_MIN
  if target_desire in (log.Desire.turnRight, log.Desire.keepRight):
    return torque >= OPPOSING_STEER_TORQUE_MIN
  return False


def _is_opposite_blinker(carstate, target_desire: int) -> bool:
  if target_desire in (log.Desire.turnLeft, log.Desire.keepLeft):
    return bool(carstate.rightBlinker and not carstate.leftBlinker)
  if target_desire in (log.Desire.turnRight, log.Desire.keepRight):
    return bool(carstate.leftBlinker and not carstate.rightBlinker)
  return False


def _is_matching_blinker(carstate, target_desire: int) -> bool:
  if target_desire in (log.Desire.turnLeft, log.Desire.keepLeft):
    return bool(carstate.leftBlinker and not carstate.rightBlinker)
  if target_desire in (log.Desire.turnRight, log.Desire.keepRight):
    return bool(carstate.rightBlinker and not carstate.leftBlinker)
  return False


def _desire_prob(desire_state, target_desire: int, fallback_prob: float) -> float:
  if desire_state is not None:
    idx = int(target_desire)
    if 0 <= idx < len(desire_state):
      return float(desire_state[idx])
  return float(fallback_prob)


def _is_stopped(carstate) -> bool:
  return bool(getattr(carstate, "standstill", False)) or carstate.vEgo < STOP_PAUSE_MAX_SPEED


class DesireHelper:
  def __init__(self, early_e2e_nav: bool = False, confirm_nav_turns: bool = False):
    self.early_e2e_nav = early_e2e_nav
    self.confirm_nav_turns = confirm_nav_turns
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.turn_desire = log.Desire.none
    self.turn_repulse_timer = 0.0
    self.turn_in_progress = False
    self.turn_executed = False
    self.blinker_turn_dir = LaneChangeDirection.none
    self.blinker_turn_suppressed = False
    self.blinker_opposing_timer = 0.0
    self.lane_change_blocked_turn = False
    self.nav_desire = log.Desire.none
    self.nav_step_key: tuple[str, str, str] | None = None
    self.prev_nav_distance: float | None = None
    self.nav_dist_extrap_t = 0.0
    self.nav_suppressed = False
    self.nav_opposing_timer = 0.0
    self.nav_repulse_timer = 0.0
    self.nav_turn_in_progress = False
    self.nav_turn_executed = False
    self.nav_turn_done = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def _reset_blinker_turn(self, clear_suppression: bool = False):
    self.turn_desire = log.Desire.none
    self.turn_repulse_timer = 0.0
    self.blinker_opposing_timer = 0.0
    self.turn_in_progress = False
    self.turn_executed = False
    if clear_suppression:
      self.blinker_turn_suppressed = False
      self.lane_change_blocked_turn = False

  def _reset_nav_state(self):
    self.nav_desire = log.Desire.none
    self.nav_step_key = None
    self.prev_nav_distance = None
    self.nav_dist_extrap_t = 0.0
    self.nav_suppressed = False
    self.nav_opposing_timer = 0.0
    self.nav_repulse_timer = 0.0
    self.nav_turn_in_progress = False
    self.nav_turn_executed = False
    self.nav_turn_done = False

  def _sync_nav_step(self, nav_instruction, v_ego: float = 0.0) -> tuple[str, str, float] | None:
    if not has_active_nav_route(nav_instruction):
      self._reset_nav_state()
      return None

    mtype = str(getattr(nav_instruction, "maneuverType", "") or "")
    mmod = str(getattr(nav_instruction, "maneuverModifier", "") or "")
    ptext = str(getattr(nav_instruction, "maneuverPrimaryText", "") or "")
    raw_dist = float(getattr(nav_instruction, "maneuverDistance", float("inf")))
    step_key = (mtype.strip().lower(), mmod.strip().lower(), ptext.strip().lower())

    new_step = (
      self.nav_step_key != step_key or
      (self.prev_nav_distance is not None and raw_dist > self.prev_nav_distance + NAV_STEP_JUMP_DIST)
    )
    if new_step:
      self.nav_step_key = step_key
      self.nav_suppressed = False
      self.nav_opposing_timer = 0.0
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_dist_extrap_t = 0.0
      self.nav_turn_in_progress = False
      self.nav_turn_executed = False
      self.nav_turn_done = False
    elif self.prev_nav_distance is not None and abs(raw_dist - self.prev_nav_distance) < 1e-6:
      if v_ego > STOP_PAUSE_MAX_SPEED and raw_dist > NAV_PAST_MANEUVER_MIN:
        self.nav_dist_extrap_t = min(self.nav_dist_extrap_t + DT_MDL, NAV_DIST_EXTRAP_MAX_S)
    else:
      self.nav_dist_extrap_t = 0.0
    self.prev_nav_distance = raw_dist
    est_dist = raw_dist - max(v_ego, 0.0) * self.nav_dist_extrap_t
    return mtype, mmod, est_dist

  def _update_nav_desire(self, carstate, lateral_active, turn_prob, keep_prob, step, desire_state=None) -> int:
    if step is None:
      return log.Desire.none
    mtype, mmod, dist = step

    if self.nav_suppressed or self.nav_turn_done:
      self.nav_desire = log.Desire.none
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    # Mid-maneuver driver takeover (sustained opposing torque or moving MADS pause) suppresses this step.
    # Clean stops at red lights/stop signs (v < STOP_PAUSE_MAX_SPEED) pause without suppressing,
    # and upstream steering before the maneuver window never suppresses it.
    if self.nav_desire != log.Desire.none:
      if not lateral_active:
        self.nav_desire = log.Desire.none
        self.nav_repulse_timer = 0.0
        self.nav_opposing_timer = 0.0
        if _is_stopped(carstate):
          if not self.nav_turn_executed:
            self.nav_turn_in_progress = False
        else:
          self.nav_suppressed = True
        return log.Desire.none
      if _is_opposing_steer(carstate, self.nav_desire):
        self.nav_opposing_timer += DT_MDL
        if self.nav_opposing_timer >= OPPOSING_STEER_TIME - 1e-6:
          self.nav_suppressed = True
          self.nav_desire = log.Desire.none
          self.nav_repulse_timer = 0.0
          self.nav_opposing_timer = 0.0
          return log.Desire.none
      else:
        self.nav_opposing_timer = 0.0

    if not lateral_active:
      # If the driver completes the upcoming 90-deg turn manually while lateral is paused,
      # mark the step executed so resuming latActive never emits a stale 1-frame re-pulse.
      target_paused, is_turn_paused = classify_nav_maneuver(
        mtype, mmod, dist, carstate.vEgo, right_blinker=bool(getattr(carstate, "rightBlinker", False))
      )
      if is_turn_paused:
        steer_deg = float(getattr(carstate, "steeringAngleDeg", 0.0))
        matched_manual_turn = (
          (target_paused == log.Desire.turnLeft and steer_deg >= TURN_EXECUTED_STEER_DEG)
          or (target_paused == log.Desire.turnRight and steer_deg <= -TURN_EXECUTED_STEER_DEG)
        )
        if matched_manual_turn:
          self.nav_turn_executed = True
      self.nav_desire = log.Desire.none
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    target, is_turn = classify_nav_maneuver(
      mtype, mmod, dist, carstate.vEgo, right_blinker=bool(getattr(carstate, "rightBlinker", False))
    )
    if target == log.Desire.none:
      if self.nav_turn_executed:
        self.nav_turn_done = True
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    # Opposite driver blinker suppresses nav maneuver for this step
    if _is_opposite_blinker(carstate, target):
      self.nav_suppressed = True
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    # Do not activate a new nav desire while driver is actively steering away from it
    if self.nav_desire == log.Desire.none and _is_opposing_steer(carstate, target):
      return log.Desire.none

    # Optional blinker-confirm gate for 90-deg turns (highway forks/exits stay automatic).
    # Once confirmed and the model has latched onto the turn (nav_turn_in_progress), a stalk
    # auto-cancel on a curved approach will not drop or double-pulse the turn; opposite blinker
    # or sustained opposing steering still aborts cleanly.
    if is_turn and self.confirm_nav_turns and not self.nav_turn_in_progress and not _is_matching_blinker(carstate, target):
      if self.nav_turn_executed:
        self.nav_turn_done = True
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    active_prob = _desire_prob(desire_state, target, turn_prob if is_turn else keep_prob)
    # If this nav turn already executed and either the model has finished the turn or
    # lateral resumed past the intersection with the blinker cancelled, retire the step cleanly
    # instead of emitting a stale 1-frame re-pulse that re-latches Springbock's recurrent turn state.
    if is_turn and self.nav_turn_executed and (
      active_prob < TURN_PROB_ACTIVE
      or (dist < 0.0 and not _is_matching_blinker(carstate, target))
    ):
      self.nav_turn_done = True
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    if self.nav_desire != target:
      self.nav_desire = target
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      if not is_turn:
        self.nav_turn_in_progress = False
        self.nav_turn_executed = False
      return target

    if active_prob >= TURN_PROB_ACTIVE:
      if is_turn:
        self.nav_turn_in_progress = True
        steer_deg = abs(float(getattr(carstate, "steeringAngleDeg", 0.0)))
        if steer_deg >= TURN_EXECUTED_STEER_DEG or dist < 0.0:
          self.nav_turn_executed = True
      self.nav_repulse_timer = 0.0
      return target

    if is_turn and self.nav_turn_executed:
      self.nav_turn_done = True
      self.nav_desire = log.Desire.none
      self.nav_repulse_timer = 0.0
      self.nav_opposing_timer = 0.0
      return log.Desire.none

    self.nav_repulse_timer += DT_MDL
    can_repulse = (not is_turn) or (not self.nav_turn_executed)
    if can_repulse and carstate.vEgo >= TURN_DESIRE_MIN_SPEED and self.nav_repulse_timer >= TURN_DESIRE_REPULSE_TIME - 1e-6:
      self.nav_repulse_timer = 0.0
      return log.Desire.none
    return target

  def _update_blinker_turn(self, carstate, lateral_active, turn_prob, desire_state=None) -> int:
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_turn_speed = carstate.vEgo < BLINKER_TURN_MAX_SPEED

    if not one_blinker or not below_turn_speed or self.blinker_turn_suppressed or self.lane_change_blocked_turn:
      self._reset_blinker_turn()
      return log.Desire.none

    target = log.Desire.turnLeft if carstate.leftBlinker else log.Desire.turnRight

    if self.turn_desire != log.Desire.none:
      if not lateral_active:
        self.turn_desire = log.Desire.none
        self.turn_repulse_timer = 0.0
        self.blinker_opposing_timer = 0.0
        if _is_stopped(carstate):
          if not self.turn_executed:
            self.turn_in_progress = False
        else:
          self.blinker_turn_suppressed = True
        return log.Desire.none
      if _is_opposing_steer(carstate, target):
        self.blinker_opposing_timer += DT_MDL
        if self.blinker_opposing_timer >= OPPOSING_STEER_TIME - 1e-6:
          self.blinker_turn_suppressed = True
          self._reset_blinker_turn()
          return log.Desire.none
      else:
        self.blinker_opposing_timer = 0.0

    if not lateral_active or (self.turn_desire == log.Desire.none and _is_opposing_steer(carstate, target)):
      self.turn_desire = log.Desire.none
      self.turn_repulse_timer = 0.0
      return log.Desire.none

    active_prob = _desire_prob(desire_state, target, turn_prob)
    if self.turn_desire != target:
      self.turn_desire = target
      self.turn_repulse_timer = 0.0
      self.blinker_opposing_timer = 0.0
      self.turn_in_progress = False
      self.turn_executed = False
      return target

    if active_prob >= TURN_PROB_ACTIVE:
      self.turn_in_progress = True
      steer_deg = abs(float(getattr(carstate, "steeringAngleDeg", 0.0)))
      if steer_deg >= TURN_EXECUTED_STEER_DEG:
        self.turn_executed = True
      self.turn_repulse_timer = 0.0
      return target

    if self.turn_executed:
      # Turn completed; do not trigger a second turn on the same blinker activation
      self.blinker_turn_suppressed = True
      self._reset_blinker_turn()
      return log.Desire.none

    self.turn_repulse_timer += DT_MDL
    # If blinker was armed while stopped/approaching and the causal window forgot the pulse,
    # drop desire to none for 1 frame so modeld sees a clean rising-edge re-pulse on roll-in.
    if carstate.vEgo >= TURN_DESIRE_MIN_SPEED and self.turn_repulse_timer >= TURN_DESIRE_REPULSE_TIME - 1e-6:
      self.turn_repulse_timer = 0.0
      return log.Desire.none
    return target

  def update(self, carstate, lateral_active, lane_change_prob, turn_prob=0.0, keep_prob=0.0,
             nav_instruction=None, desire_state=None):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # Track blinker edge so override/lane-change suppression clears only when blinker resets or flips
    cur_blinker_dir = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
    if cur_blinker_dir != self.blinker_turn_dir:
      self.blinker_turn_dir = cur_blinker_dir
      self._reset_blinker_turn(clear_suppression=True)

    # Sync active navigation step once per frame so preLaneChange suppression, lane-change handoff,
    # and nav turn triggering share the exact same dead-reckoned maneuver distance.
    nav_step = None
    nav_target = log.Desire.none
    nav_is_turn = False
    same_dir_nav_turn = False
    if self.early_e2e_nav and has_active_nav_route(nav_instruction):
      nav_step = self._sync_nav_step(nav_instruction, v_ego)
      if nav_step is not None:
        mtype, mmod, est_dist = nav_step
        nav_target, nav_is_turn = classify_nav_maneuver(mtype, mmod, est_dist, v_ego)
        mtype_l = mtype.strip().lower()
        mmod_l = mmod.strip().lower()
        step_is_turn_type = mtype_l in NAV_TURN_TYPES and mmod_l in NAV_TURN_MODS
        same_dir_step = step_is_turn_type and (
          ("left" in mmod_l and cur_blinker_dir == LaneChangeDirection.left) or
          ("right" in mmod_l and cur_blinker_dir == LaneChangeDirection.right)
        )
        same_dir_nav_turn = (
          (nav_is_turn and (
            (nav_target == log.Desire.turnLeft and cur_blinker_dir == LaneChangeDirection.left) or
            (nav_target == log.Desire.turnRight and cur_blinker_dir == LaneChangeDirection.right)
          ))
          or (
            same_dir_step
            and v_ego <= NAV_TURN_MAX_SPEED
            and NAV_PAST_MANEUVER_MIN <= est_dist <= NAV_TURN_PRELANE_SUPPRESS_DIST
          )
          or (self.nav_turn_in_progress and same_dir_step)
        )
    else:
      self._reset_nav_state()

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if (self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker
          and not below_lane_change_speed and not same_dir_nav_turn):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        steer_deg = float(getattr(carstate, "steeringAngleDeg", 0.0))
        opposite_curve = (
          (self.lane_change_direction == LaneChangeDirection.right and steer_deg >= OPPOSITE_CURVE_STEER_DEG) or
          (self.lane_change_direction == LaneChangeDirection.left and steer_deg <= -OPPOSITE_CURVE_STEER_DEG)
        )

        if not one_blinker or below_lane_change_speed or same_dir_nav_turn:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif torque_applied and not blindspot_detected and not opposite_curve:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        steer_deg = float(getattr(carstate, "steeringAngleDeg", 0.0))
        opposite_curve_abort = (
          (self.lane_change_direction == LaneChangeDirection.right and steer_deg >= OPPOSITE_CURVE_ABORT_STEER_DEG) or
          (self.lane_change_direction == LaneChangeDirection.left and steer_deg <= -OPPOSITE_CURVE_ABORT_STEER_DEG)
        )
        nav_turn_handoff = False
        if nav_step is not None and nav_is_turn:
          est_dist = nav_step[2]
          same_dir = (
            (nav_target == log.Desire.turnLeft and self.lane_change_direction == LaneChangeDirection.left) or
            (nav_target == log.Desire.turnRight and self.lane_change_direction == LaneChangeDirection.right)
          )
          handoff_dist = NAV_LEFT_TURN_DIST_MIN if nav_target == log.Desire.turnLeft else NAV_RIGHT_TURN_DIST_MIN
          if same_dir and (lane_change_prob < 0.50 or est_dist <= handoff_dist):
            nav_turn_handoff = True

        if nav_turn_handoff or (self.early_e2e_nav and v_ego < LANE_CHANGE_ABORT_SPEED and lane_change_prob < 0.10):
          # Braking into a matching nav turn or low-speed corner/stop after a >20 mph lane change: exit cleanly
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif opposite_curve_abort or (lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME):
          self.lane_change_timer = 0.0
          if one_blinker and not same_dir_nav_turn:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    # Once a >20 mph lane change has finished and the car has slowed below 8 mph into a corner
    # with the blinker still on, re-allow non-nav low-speed blinker turns (driver-override
    # suppression in blinker_turn_suppressed remains latched until the blinker resets).
    if self.lane_change_state == LaneChangeState.off and v_ego < LANE_CHANGE_ABORT_SPEED:
      self.lane_change_blocked_turn = False

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      # Never let a high-speed lane change morph into a 90-deg turn if traffic slows < 20 mph
      self._reset_blinker_turn()
      self.lane_change_blocked_turn = True
      self.nav_desire = log.Desire.none
      if nav_target != log.Desire.none and _is_opposite_blinker(carstate, nav_target):
        self.nav_suppressed = True
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
    elif self.early_e2e_nav:
      if nav_step is not None:
        nav_out = self._update_nav_desire(carstate, lateral_active, turn_prob, keep_prob, nav_step, desire_state)
        est_dist = nav_step[2]
        # Blinker-as-final-say fallback: if nav is still stuck on a just-passed step (est_dist <= 0 or
        # nav_turn_done) during back-to-back turns and the driver signals in the opposite direction below
        # BLINKER_TURN_MAX_SPEED, let the blinker fire the turn instead of locking it out.
        stale_nav_step = (est_dist <= 0.0) or self.nav_turn_done
        blinker_fallback = (
          nav_out == log.Desire.none
          and stale_nav_step
          and one_blinker
          and v_ego < BLINKER_TURN_MAX_SPEED
          and not same_dir_nav_turn
        )
        if blinker_fallback:
          self.desire = self._update_blinker_turn(carstate, lateral_active, turn_prob, desire_state)
        else:
          self._reset_blinker_turn()
          self.desire = nav_out
      else:
        self.desire = self._update_blinker_turn(carstate, lateral_active, turn_prob, desire_state)
    else:
      self._reset_blinker_turn(clear_suppression=True)
      self._reset_nav_state()
