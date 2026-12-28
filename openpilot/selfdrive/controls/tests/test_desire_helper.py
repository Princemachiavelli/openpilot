from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper,
  advise_lane_prep,
  classify_nav_maneuver,
  has_active_nav_route,
)


def _cs(v_mph=10.0, left=False, right=False, pressed=False, torque=0.0, steer_deg=0.0, standstill=False):
  return SimpleNamespace(
    vEgo=v_mph * CV.MPH_TO_MS,
    leftBlinker=left,
    rightBlinker=right,
    steeringPressed=pressed,
    steeringTorque=torque,
    steeringAngleDeg=steer_deg,
    standstill=standstill,
    leftBlindspot=False,
    rightBlindspot=False,
  )


def _nav(mtype="turn", mmod="right", dist=40.0, text="Main St", lanes=None):
  return SimpleNamespace(
    maneuverType=mtype,
    maneuverModifier=mmod,
    maneuverDistance=dist,
    maneuverPrimaryText=text,
    lanes=lanes or [],
  )


def _model(ledge=-8.0, redge=8.0, lstd=0.5, rstd=0.5, ll_p=(0.8, 0.98, 0.98, 0.8)):
  return SimpleNamespace(
    roadEdges=[SimpleNamespace(y=[ledge]), SimpleNamespace(y=[redge])],
    roadEdgeStds=[lstd, rstd],
    laneLineProbs=list(ll_p),
  )


def _ds(**probs):
  vec = [0.0] * 8
  for k, v in probs.items():
    vec[int(getattr(log.Desire, k))] = v
  return vec


class TestDesireHelper:
  def test_default_mode_ignores_low_speed_blinker_and_nav(self):
    dh = DesireHelper(early_e2e_nav=False)
    dh.update(_cs(v_mph=10.0, left=True), True, 0.0, nav_instruction=_nav("turn", "right", 20.0))
    assert dh.desire == log.Desire.none

  def test_early_e2e_no_nav_blinker_emits_turn_desire(self):
    dh = DesireHelper(early_e2e_nav=True)
    dh.update(_cs(v_mph=10.0, left=True), True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.turnLeft

    dh.update(_cs(v_mph=10.0, right=True), True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.turnRight

    dh.update(_cs(v_mph=10.0, right=False), True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.none

  def test_early_e2e_no_nav_repulses_on_wait_and_completes_after_executed_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    cs_stop = _cs(v_mph=0.0, right=True, standstill=True)
    for _ in range(60):  # 3s stopped at stop sign
      dh.update(cs_stop, True, 0.0, turn_prob=0.0)
      assert dh.desire == log.Desire.turnRight

    # Rolling forward triggers a single-frame drop to none so modeld sees a fresh rising edge
    cs_roll = _cs(v_mph=5.0, right=True)
    dh.update(cs_roll, True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.none
    dh.update(cs_roll, True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.turnRight

    # Once model reports turn active AND steering confirms actual turn (>45 deg), do not repulse;
    # once model finishes (turn_prob -> 0), suppress until blinker cycles.
    dh.update(_cs(v_mph=8.0, right=True, steer_deg=-80.0), True, 0.0, turn_prob=0.8)
    assert dh.desire == log.Desire.turnRight
    dh.update(_cs(v_mph=10.0, right=True, steer_deg=-10.0), True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.none
    # Stays suppressed while blinker remains on
    dh.update(_cs(v_mph=10.0, right=True, steer_deg=0.0), True, 0.0, turn_prob=0.0)
    assert dh.desire == log.Desire.none

  def test_early_e2e_no_nav_override_suppresses_until_blinker_cycles(self):
    dh = DesireHelper(early_e2e_nav=True)
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0)
    assert dh.desire == log.Desire.turnLeft

    # Assisting left touch (positive torque) does NOT drop or suppress
    dh.update(_cs(v_mph=12.0, left=True, pressed=True, torque=120.0), True, 0.0)
    assert dh.desire == log.Desire.turnLeft

    # Brief opposing nudge (<0.25s) does NOT suppress; sustained opposing torque (>=0.25s) suppresses until blinker cycles
    for _ in range(3):
      dh.update(_cs(v_mph=12.0, left=True, pressed=True, torque=-150.0), True, 0.0)
      assert dh.desire == log.Desire.turnLeft
    for _ in range(2):
      dh.update(_cs(v_mph=12.0, left=True, pressed=True, torque=-150.0), True, 0.0)
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=12.0, left=True, pressed=False), True, 0.0)
    assert dh.desire == log.Desire.none

    # Turning blinker off and back on re-enables
    dh.update(_cs(v_mph=12.0, left=False), True, 0.0)
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0)
    assert dh.desire == log.Desire.turnLeft

  def test_high_speed_lane_change_slowing_below_20mph_never_morphs_into_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Enter preLaneChange -> laneChangeStarting at 28 mph
    dh.update(_cs(v_mph=28.0, left=True), True, 0.0)
    dh.update(_cs(v_mph=28.0, left=True, pressed=True, torque=120.0), True, 0.0)
    assert dh.desire == log.Desire.laneChangeLeft

    # MADS pauses / lane change exits and speed drops to 14 mph while blinker stays on
    dh.update(_cs(v_mph=14.0, left=True), False, 0.0)
    dh.update(_cs(v_mph=14.0, left=True), True, 0.0)
    assert dh.desire == log.Desire.none

  def test_classify_nav_maneuver_rules(self):
    # Urban right turn in tightened window (<= 15m at low speed, <= 25 mph)
    assert classify_nav_maneuver("turn", "right", 14.0, 12.0 * CV.MPH_TO_MS) == (log.Desire.turnRight, True)
    # Outside tightened window at low speed (e.g. 20m back at stop bar -> no early corner cutting!)
    assert classify_nav_maneuver("turn", "right", 20.0, 12.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # Faster urban approach scales up to ~17.9m at 25 mph while <= 25 mph
    assert classify_nav_maneuver("turn", "left", 16.5, 24.0 * CV.MPH_TO_MS) == (log.Desire.turnLeft, True)
    assert classify_nav_maneuver("turn", "left", 25.0, 24.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # High-speed (> 25 mph) approach to 90-deg turn no longer emits keepRight
    assert classify_nav_maneuver("turn", "right", 40.0, 35.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # Highway off-ramp / fork (8s / 300m cap so 70 mph forks arm ~250m ahead of gore split)
    assert classify_nav_maneuver("off ramp", "slight right", 140.0, 65.0 * CV.MPH_TO_MS) == (log.Desire.keepRight, False)
    assert classify_nav_maneuver("fork", "right", 170.0, 70.0 * CV.MPH_TO_MS) == (log.Desire.keepRight, False)
    assert classify_nav_maneuver("fork", "left", 90.0, 45.0 * CV.MPH_TO_MS) == (log.Desire.keepLeft, False)
    # U-turn and straight ignored
    assert classify_nav_maneuver("turn", "uturn", 20.0, 10.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    assert classify_nav_maneuver("continue", "straight", 20.0, 10.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # Active route helper
    assert has_active_nav_route(_nav("turn", "left", 200.0))
    assert not has_active_nav_route(None)
    assert not has_active_nav_route(_nav("", "", 0.0))

  def test_early_blinker_and_low_speed_lane_change_before_nav_turn(self):
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=False)
    # Exit 5B scenario: left blinker at 14 mph while 250m from South St -> MUST NOT turnLeft
    dh.update(_cs(v_mph=14.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 250.0, "South Street"))
    assert dh.desire == log.Desire.none

    # Driver steers manually to change lanes into left-turn lane at 120m (even pauses MADS)
    dh.update(_cs(v_mph=12.0, left=True, pressed=True, torque=-150.0), True, 0.0,
              nav_instruction=_nav("turn", "left", 120.0, "South Street"))
    dh.update(_cs(v_mph=12.0, left=True, pressed=True, torque=-150.0), False, 0.0,
              nav_instruction=_nav("turn", "left", 100.0, "South Street"))
    assert dh.desire == log.Desire.none

    # Still outside 15m window at 20m with blinker on -> still none (no pre-crosswalk pull)
    dh.update(_cs(v_mph=15.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 20.0, "South Street"))
    assert dh.desire == log.Desire.none

    # Enters 15m window -> turnLeft fires cleanly!
    dh.update(_cs(v_mph=13.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "South Street"))
    assert dh.desire == log.Desire.turnLeft

  def test_freeway_traffic_jam_low_speed_blinker_never_turns(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Creeping at 12 mph on highway with exit 5000m away, signaling to change lanes
    dh.update(_cs(v_mph=12.0, right=True), True, 0.0, nav_instruction=_nav("off ramp", "right", 5000.0, "Exit 8A"))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0, nav_instruction=_nav("off ramp", "right", 4990.0, "Exit 8A"))
    assert dh.desire == log.Desire.none

  def test_upstream_steering_never_suppresses_upcoming_exit_or_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Touch wheel / change lanes 1500m before off-ramp
    dh.update(_cs(v_mph=60.0, pressed=True, torque=-140.0), True, 0.0,
              nav_instruction=_nav("off ramp", "right", 1500.0, "Exit 5B"))
    assert dh.desire == log.Desire.none

    # Reach off-ramp keep window -> MUST still fire keepRight!
    dh.update(_cs(v_mph=55.0), True, 0.0, nav_instruction=_nav("off ramp", "right", 120.0, "Exit 5B"))
    assert dh.desire == log.Desire.keepRight

  def test_red_light_stop_inside_window_does_not_suppress_nav_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Braking up to red light inside 15m window
    dh.update(_cs(v_mph=5.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "Oak Ave"))
    assert dh.desire == log.Desire.turnLeft

    # Comes to full stop -> MADS pauses latActive=False while standstill
    for _ in range(40):
      dh.update(_cs(v_mph=0.0, left=True, standstill=True), False, 0.0,
                nav_instruction=_nav("turn", "left", 12.0, "Oak Ave"))
      assert dh.desire == log.Desire.none

    # Light turns green, MADS resumes -> fresh rising-edge turnLeft fires!
    dh.update(_cs(v_mph=4.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 11.0, "Oak Ave"))
    assert dh.desire == log.Desire.turnLeft

  def test_nav_auto_turn_override_suppression_and_assisting_hand(self):
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=False)
    dh.update(_cs(v_mph=15.0), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "Oak Ave"))
    assert dh.desire == log.Desire.turnLeft

    # Assisting left hand on wheel does NOT drop or suppress desire
    dh.update(_cs(v_mph=14.0, pressed=True, torque=120.0), True, 0.0, nav_instruction=_nav("turn", "left", 13.0, "Oak Ave"))
    assert dh.desire == log.Desire.turnLeft

    # Brief opposing line adjustment (<0.25s) does NOT suppress; sustained opposing steering (>=0.25s) suppresses rest of step
    for _ in range(3):
      dh.update(_cs(v_mph=15.0, pressed=True, torque=-140.0), True, 0.0, nav_instruction=_nav("turn", "left", 12.0, "Oak Ave"))
      assert dh.desire == log.Desire.turnLeft
    for _ in range(2):
      dh.update(_cs(v_mph=15.0, pressed=True, torque=-140.0), True, 0.0, nav_instruction=_nav("turn", "left", 11.0, "Oak Ave"))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=15.0, pressed=False), True, 0.0, nav_instruction=_nav("turn", "left", 9.0, "Oak Ave"))
    assert dh.desire == log.Desire.none

    # New maneuver step re-enables nav desire
    dh.update(_cs(v_mph=15.0), True, 0.0, nav_instruction=_nav("turn", "right", 14.0, "Pine St"))
    assert dh.desire == log.Desire.turnRight

  def test_nav_confirm_turns_with_early_blinker_and_auto_forks(self):
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Highway off-ramp stays automatic even with confirm_nav_turns=True
    dh.update(_cs(v_mph=60.0), True, 0.0, nav_instruction=_nav("off ramp", "right", 130.0, "Exit 12"))
    assert dh.desire == log.Desire.keepRight

    # Early blinker at 80m waits for window
    dh.update(_cs(v_mph=14.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 80.0, "Elm St"))
    assert dh.desire == log.Desire.none

    # Enters window with blinker already on -> fires immediately
    dh.update(_cs(v_mph=14.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 14.0, "Elm St"))
    assert dh.desire == log.Desire.turnRight

    # Next turn without blinker waits until driver signals
    dh.update(_cs(v_mph=14.0), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "Birch Rd"))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=14.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 12.0, "Birch Rd"))
    assert dh.desire == log.Desire.turnLeft

  def test_opposite_blinker_suppresses_nav_step(self):
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=False)
    dh.update(_cs(v_mph=12.0), True, 0.0, nav_instruction=_nav("turn", "right", 14.0, "Cedar Rd"))
    assert dh.desire == log.Desire.turnRight

    # Driver signals left instead -> suppresses nav right-turn safely to none
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0, nav_instruction=_nav("turn", "right", 12.0, "Cedar Rd"))
    assert dh.desire == log.Desire.none

    # Turning blinker off keeps suppressed nav step from grabbing the wheel right
    dh.update(_cs(v_mph=12.0, left=False), True, 0.0, nav_instruction=_nav("turn", "right", 10.0, "Cedar Rd"))
    assert dh.desire == log.Desire.none

  def test_directional_desire_state_handles_quick_s_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Finish left turn (left prob still lingering at 0.8), immediately enter right turn
    dh.update(_cs(v_mph=10.0, steer_deg=90.0), True, 0.0, nav_instruction=_nav("turn", "left", 5.0, "28th St"),
              desire_state=_ds(turnLeft=0.9))
    assert dh.desire == log.Desire.turnLeft

    # Step advances to right turn while turnLeft is still 0.85 and turnRight is 0.0
    dh.update(_cs(v_mph=8.0), True, 0.0, nav_instruction=_nav("turn", "right", 15.0, "Santa Fe"),
              desire_state=_ds(turnLeft=0.85, turnRight=0.0))
    assert dh.desire == log.Desire.turnRight

    # If turnRight stays 0.0 for 2.5s (ignoring lingering turnLeft=0.85), it repulses cleanly
    for _ in range(23):
      dh.update(_cs(v_mph=8.0), True, 0.0, nav_instruction=_nav("turn", "right", 12.0, "Santa Fe"),
                desire_state=_ds(turnLeft=0.85, turnRight=0.0))
      assert dh.desire == log.Desire.turnRight
    dh.update(_cs(v_mph=8.0), True, 0.0, nav_instruction=_nav("turn", "right", 11.0, "Santa Fe"),
              desire_state=_ds(turnLeft=0.85, turnRight=0.0))
    assert dh.desire == log.Desire.none

  def test_creeping_straight_in_queue_still_repulses_until_actual_turn(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Enter window creeping straight behind cars (steer=2 deg); model briefly acknowledges then decays
    dh.update(_cs(v_mph=3.0, steer_deg=2.0), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "Wardlow"))
    assert dh.desire == log.Desire.turnLeft
    dh.update(_cs(v_mph=3.0, steer_deg=2.0), True, 0.0, nav_instruction=_nav("turn", "left", 13.0, "Wardlow"),
              desire_state=_ds(turnLeft=0.4))
    assert dh.desire == log.Desire.turnLeft

    # Queue creeps slowly for 2.5s after model decays -> repulses cleanly since wheel never turned >=45 deg
    for _ in range(23):
      dh.update(_cs(v_mph=2.0, steer_deg=2.0), True, 0.0, nav_instruction=_nav("turn", "left", 12.0, "Wardlow"),
                desire_state=_ds(turnLeft=0.0))
      assert dh.desire == log.Desire.turnLeft
    dh.update(_cs(v_mph=2.0, steer_deg=2.0), True, 0.0, nav_instruction=_nav("turn", "left", 11.0, "Wardlow"),
              desire_state=_ds(turnLeft=0.0))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=5.0, steer_deg=5.0), True, 0.0, nav_instruction=_nav("turn", "left", 10.0, "Wardlow"),
              desire_state=_ds(turnLeft=0.0))
    assert dh.desire == log.Desire.turnLeft

  def test_same_direction_lane_change_inside_fork_preserves_keep_desire(self):
    dh = DesireHelper(early_e2e_nav=True)
    # Inside fork/left window at 45 mph -> keepLeft active
    dh.update(_cs(v_mph=45.0), True, 0.0, nav_instruction=_nav("fork", "left", 90.0, "I 710 North"))
    assert dh.desire == log.Desire.keepLeft

    # Driver initiates left lane change at 45 mph -> laneChangeLeft takes priority
    dh.update(_cs(v_mph=45.0, left=True), True, 0.0, nav_instruction=_nav("fork", "left", 80.0, "I 710 North"))
    dh.update(_cs(v_mph=45.0, left=True, pressed=True, torque=120.0), True, 0.0,
              nav_instruction=_nav("fork", "left", 75.0, "I 710 North"))
    assert dh.desire == log.Desire.laneChangeLeft

    # Lane change finishes -> keepLeft resumes seamlessly without suppression
    for _ in range(12):
      dh.update(_cs(v_mph=45.0, left=False), True, 0.0, nav_instruction=_nav("fork", "left", 60.0, "I 710 North"))
    assert dh.desire == log.Desire.keepLeft

  def test_blinker_auto_cancel_and_reengage_on_curved_ramp(self):
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Outside window: blinker ON -> ramp curve auto-cancels OFF -> driver flips back ON
    dh.update(_cs(v_mph=14.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 90.0, "South St"))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=14.0, left=False), True, 0.0, nav_instruction=_nav("turn", "left", 60.0, "South St"))
    assert dh.desire == log.Desire.none
    dh.update(_cs(v_mph=14.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 40.0, "South St"))
    assert dh.desire == log.Desire.none

    # Enters window -> fires cleanly; model locks on (nav_turn_in_progress = True)
    dh.update(_cs(v_mph=13.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 14.0, "South St"))
    assert dh.desire == log.Desire.turnLeft
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 12.0, "South St"),
              desire_state=_ds(turnLeft=0.95))
    assert dh.desire == log.Desire.turnLeft

    # Stalk auto-cancels mid-approach, then driver flips it back on -> stays steady turnLeft (no drop/re-pulse!)
    dh.update(_cs(v_mph=12.0, left=False), True, 0.0, nav_instruction=_nav("turn", "left", 10.0, "South St"),
              desire_state=_ds(turnLeft=0.98))
    assert dh.desire == log.Desire.turnLeft
    dh.update(_cs(v_mph=12.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 8.0, "South St"),
              desire_state=_ds(turnLeft=0.99))
    assert dh.desire == log.Desire.turnLeft

    # Opposite blinker still aborts immediately
    dh.update(_cs(v_mph=12.0, right=True), True, 0.0, nav_instruction=_nav("turn", "left", 6.0, "South St"),
              desire_state=_ds(turnLeft=0.99))
    assert dh.desire == log.Desire.none

  def test_advise_lane_prep_freeway_exit_single_and_multi_lane(self):
    # 60 mph, 600m before right exit, 2 lanes from right edge (Redge=8.0m) -> advises MOVE R
    side, dist = advise_lane_prep(
      _nav("off ramp", "right", 600.0, "Exit 8A"),
      _model(ledge=-10.0, redge=8.0, ll_p=(0.9, 0.99, 0.99, 0.9)),
      _cs(v_mph=60.0),
    )
    assert side == "R" and dist == 600.0

    # Already in rightmost lane (Exit 5B: Redge=3.9m, far-right prob=0.01) -> stays silent
    side, _ = advise_lane_prep(
      _nav("off ramp", "right", 500.0, "Exit 5B"),
      _model(ledge=-10.5, redge=3.9, ll_p=(0.7, 0.99, 0.99, 0.01)),
      _cs(v_mph=60.0),
    )
    assert side == ""

    # Multi-lane exit (right 2 of 4 lanes active): Redge=7.1m (lane 3 of 4) is already valid -> silent!
    lanes_2r = [SimpleNamespace(active=a) for a in (False, False, True, True)]
    side, _ = advise_lane_prep(
      _nav("off ramp", "right", 500.0, "I 605", lanes=lanes_2r),
      _model(ledge=-10.0, redge=7.1, ll_p=(0.8, 0.99, 0.99, 0.85)),
      _cs(v_mph=58.0),
    )
    assert side == ""

    # Multi-lane exit (right 2 of 4 active): Redge=10.3m (lane 1/2 of 4) -> advises MOVE R
    side, _ = advise_lane_prep(
      _nav("off ramp", "right", 600.0, "I 605", lanes=lanes_2r),
      _model(ledge=-8.0, redge=10.3, ll_p=(0.8, 0.99, 0.99, 0.7)),
      _cs(v_mph=58.0),
    )
    assert side == "R"

    # All lanes active -> never advises a lane change
    lanes_all = [SimpleNamespace(active=True) for _ in range(3)]
    side, _ = advise_lane_prep(
      _nav("fork", "right", 500.0, "I 605", lanes=lanes_all),
      _model(ledge=-5.0, redge=10.0, ll_p=(0.8, 0.99, 0.99, 0.8)),
      _cs(v_mph=60.0),
    )
    assert side == ""

  def test_advise_lane_prep_graceful_blinker_city_and_undivided_left(self):
    # City right turn at 28 mph, 220m out, middle lane (Redge=5.4m) -> advises MOVE R
    side, _ = advise_lane_prep(
      _nav("turn", "right", 220.0, "South St"),
      _model(ledge=-6.0, redge=5.4, ll_p=(0.1, 0.95, 0.95, 0.1)),
      _cs(v_mph=28.0),
    )
    assert side == "R"

    # Driver turns right blinker on to move over -> clears immediately (no nagging)
    side, _ = advise_lane_prep(
      _nav("turn", "right", 210.0, "South St"),
      _model(ledge=-6.0, redge=5.4, ll_p=(0.1, 0.95, 0.95, 0.1)),
      _cs(v_mph=28.0, right=True),
    )
    assert side == ""

    # Driver moves into right lane (Redge=2.4m) -> silent
    side, _ = advise_lane_prep(
      _nav("turn", "right", 180.0, "South St"),
      _model(ledge=-7.5, redge=2.4, ll_p=(0.3, 0.95, 0.2, 0.0)),
      _cs(v_mph=28.0),
    )
    assert side == ""

    # Undivided city left turn (Wardlow Rd): Ledge=-6.8m sees oncoming lanes, but far-left prob=0.1 -> NO false nag!
    side, _ = advise_lane_prep(
      _nav("turn", "left", 180.0, "Wardlow Rd"),
      _model(ledge=-6.8, redge=6.7, ll_p=(0.1, 0.4, 0.95, 0.1)),
      _cs(v_mph=28.0),
    )
    assert side == ""

    # Inside active keep window (100m at 60 mph) -> silent so KEEP R takes over
    side, _ = advise_lane_prep(
      _nav("off ramp", "right", 100.0, "Exit 8A"),
      _model(ledge=-10.0, redge=8.0, ll_p=(0.9, 0.99, 0.99, 0.9)),
      _cs(v_mph=60.0),
    )
    assert side == ""

  def test_lane_change_aborts_and_allows_turn_after_braking_into_corner(self):
    """Route 00000039 seg 36: blinker on >20 mph enters laneChangeStarting, then brakes <8 mph into right turn."""
    dh = DesireHelper(early_e2e_nav=True)
    # Blinker armed at 25 mph -> preLaneChange -> laneChangeStarting
    dh.update(_cs(v_mph=25.0, right=True), True, 0.0)
    dh.update(_cs(v_mph=25.0, right=True, pressed=True, torque=-120.0), True, 0.0)
    assert dh.desire == log.Desire.laneChangeRight

    # Slowing to 15 mph while still changing lanes stays blocked from turning
    dh.update(_cs(v_mph=15.0, right=True), True, 0.30)
    assert dh.desire == log.Desire.laneChangeRight

    # Braking below 8 mph with lane_change_prob < 0.10 exits laneChangeStarting and arms turnRight
    dh.update(_cs(v_mph=6.0, right=True), True, 0.05)
    assert dh.lane_change_state == log.LaneChangeState.off
    assert dh.desire == log.Desire.turnRight

  def test_driver_override_suppression_stays_latched_below_8mph(self):
    """Explicit opposing driver override must remain suppressed even when speed drops below 8 mph."""
    dh = DesireHelper(early_e2e_nav=True)
    dh.update(_cs(v_mph=12.0, right=True), True, 0.0)
    assert dh.desire == log.Desire.turnRight

    # Driver opposes right turn with sustained positive (left) torque (>=0.25s)
    for _ in range(5):
      dh.update(_cs(v_mph=10.0, right=True, pressed=True, torque=120.0), True, 0.0)
    assert dh.desire == log.Desire.none

    # Slowing below 8 mph with the same blinker must NOT clear driver-override suppression
    dh.update(_cs(v_mph=5.0, right=True), True, 0.0)
    assert dh.desire == log.Desire.none

    # Toggling blinker off and back on re-enables turnRight
    dh.update(_cs(v_mph=5.0, right=False), True, 0.0)
    dh.update(_cs(v_mph=5.0, right=True), True, 0.0)
    assert dh.desire == log.Desire.turnRight

  def test_lane_prep_highway_slow_traffic_650m_floor(self):
    """Route 0000003c seg 29: slow 15 mph LA freeway traffic still alerts MOVE R within 650m."""
    side, _ = advise_lane_prep(
      _nav("off ramp", "right", 600.0, "Exit 32 B-C I 710 South", lanes=[(False, ["straight"]), (True, ["right"])]),
      _model(ledge=-9.0, redge=5.3, ll_p=(0.5, 0.98, 0.98, 0.1)),
      _cs(v_mph=15.0),
    )
    assert side == "R"

  def test_lane_change_hands_off_to_matching_nav_turn(self):
    """Route 00000040 seg 3 (I-710 S): >20 mph laneChangeRight hands off to nav turnRight at <=25 mph."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Enter laneChangeRight at 34 mph while 100m from right turn
    dh.update(_cs(v_mph=34.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 100.0, "I 710 South"))
    dh.update(_cs(v_mph=34.0, right=True, pressed=True, torque=-150.0), True, 0.0,
              nav_instruction=_nav("turn", "right", 100.0, "I 710 South"))
    assert dh.desire == log.Desire.laneChangeRight

    # Still above 25 mph at 14m -> stays in laneChangeRight
    dh.update(_cs(v_mph=27.0, right=True), True, 0.65, nav_instruction=_nav("turn", "right", 14.0, "I 710 South"))
    assert dh.desire == log.Desire.laneChangeRight

    # Slows to 24 mph at 14m with right blinker still on -> exits laneChangeStarting and emits turnRight
    dh.update(_cs(v_mph=24.0, right=True), True, 0.60, nav_instruction=_nav("turn", "right", 14.0, "I 710 South"))
    assert dh.lane_change_state == log.LaneChangeState.off
    assert dh.desire == log.Desire.turnRight

  def test_lane_change_does_not_handoff_to_opposite_nav_turn(self):
    """A left lane change must never hand off into a nav turnRight."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh.update(_cs(v_mph=28.0, left=True), True, 0.0, nav_instruction=_nav("turn", "right", 80.0, "Main St"))
    dh.update(_cs(v_mph=28.0, left=True, pressed=True, torque=150.0), True, 0.0,
              nav_instruction=_nav("turn", "right", 80.0, "Main St"))
    assert dh.desire == log.Desire.laneChangeLeft
    dh.update(_cs(v_mph=22.0, left=True), True, 0.30, nav_instruction=_nav("turn", "right", 12.0, "Main St"))
    assert dh.desire == log.Desire.laneChangeLeft

  def test_nav_past_maneuver_gps_overshoot_tolerance(self):
    """Route 00000040 seg 9 (W Seaside Way): GPS jump to -8m inside intersection still fires turnRight."""
    assert classify_nav_maneuver("turn", "right", -8.0, 8.0 * CV.MPH_TO_MS) == (log.Desire.turnRight, True)
    assert classify_nav_maneuver("turn", "right", -16.0, 8.0 * CV.MPH_TO_MS) == (log.Desire.none, False)

  def test_prelane_change_cleared_inside_nav_turn_window_palomar(self):
    """Route 00000048 seg 74 (Palomar Airport Rd): preLaneChange must NOT fire laneChangeLeft at 20.5 mph inside turn."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Armed left blinker at 32 mph while 60m away -> preLaneChange
    dh.update(_cs(v_mph=32.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 60.0, "Palomar Airport Rd"))
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

    # Enters nav turn window at 24 mph, 15m -> preLaneChange clears cleanly and turnLeft fires
    dh.update(_cs(v_mph=24.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 15.0, "Palomar Airport Rd"))
    assert dh.lane_change_state == log.LaneChangeState.off
    assert dh.desire == log.Desire.turnLeft

    # Model latches turnLeft; driver applies left assist torque at 20.5 mph -> MUST stay turnLeft, never laneChangeLeft!
    dh.update(_cs(v_mph=20.5, left=True, pressed=True, torque=250.0, steer_deg=95.0), True, 0.0,
              nav_instruction=_nav("turn", "left", 3.0, "Palomar Airport Rd"), desire_state=_ds(turnLeft=1.0))
    assert dh.lane_change_state == log.LaneChangeState.off
    assert dh.desire == log.Desire.turnLeft

  def test_prelane_change_blocked_on_nav_ramp_entry_i405(self):
    """Route 00000048 seg 6 (I-405 S): right blinker at 21 mph inside turn window must never inject laneChangeRight."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Blinker armed outside window at 24 mph, 44m
    dh.update(_cs(v_mph=24.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 44.0, "I 405 South"))
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange

    # Enters window at 21 mph, 15m while driver nudges right -> clears preLaneChange, emits turnRight only
    dh.update(_cs(v_mph=21.0, right=True, pressed=True, torque=-120.0), True, 0.0,
              nav_instruction=_nav("turn", "right", 15.0, "I 405 South"))
    assert dh.lane_change_state == log.LaneChangeState.off
    assert dh.desire == log.Desire.turnRight

  def test_stop_bar_does_not_cut_early_and_dead_reckons_1hz_nav(self):
    """Route 00000048 seg 6 (Wardlow Rd): 19m back at 5 mph waits until dead-reckoned <= 15m."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Rolling off red light at 19m, 5 mph (2.23 m/s) -> must NOT cut corner early
    dh.update(_cs(v_mph=5.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 19.0, "West Wardlow Road"))
    assert dh.desire == log.Desire.none

    # 1 Hz navd reports 17m while car moves at 12 mph (5.36 m/s); dead-reckoning crosses 15m within ~0.4s
    fired = False
    for _ in range(10):
      dh.update(_cs(v_mph=12.0, left=True), True, 0.0, nav_instruction=_nav("turn", "left", 17.0, "West Wardlow Road"))
      if dh.desire == log.Desire.turnLeft:
        fired = True
        break
    assert fired

  def test_non_nav_blinker_symmetry_and_15_to_20mph_deadband(self):
    """Non-nav left and right blinkers must behave identically: <15 mph turn, 15-20 mph neutral, >=20 mph lane change."""
    for is_left in (True, False):
      dh = DesireHelper(early_e2e_nav=True)
      expected_turn = log.Desire.turnLeft if is_left else log.Desire.turnRight
      # 18 mph -> clean manual turn desire (no 15-20 mph deadband)
      dh.update(_cs(v_mph=18.0, left=is_left, right=not is_left), True, 0.0)
      assert dh.desire == expected_turn
      assert dh.lane_change_state == log.LaneChangeState.off

      # Slows to 14 mph -> clean manual turn desire
      dh.update(_cs(v_mph=14.0, left=is_left, right=not is_left), True, 0.0)
      assert dh.desire == expected_turn

      # Fresh blinker at 22 mph -> preLaneChange only
      dh.update(_cs(v_mph=22.0, left=False, right=False), True, 0.0)
      dh.update(_cs(v_mph=22.0, left=is_left, right=not is_left), True, 0.0)
      assert dh.lane_change_state == log.LaneChangeState.preLaneChange
      assert dh.desire == log.Desire.none

  def test_navd_preserves_route_on_lte_drop_and_snaps_forward_step(self):
    """navd RouteEngine must preserve active route on transient LTE RequestException and snap forward steps."""
    import sys
    import numpy as np
    import requests
    from unittest.mock import MagicMock, patch

    stubs = {}
    for mod_name in ("msgq", "openpilot.cereal.messaging", "openpilot.common.params", "openpilot.common.api", "openpilot.common.swaglog"):
      if mod_name not in sys.modules:
        stubs[mod_name] = MagicMock()
    with patch.dict(sys.modules, stubs):
      from openpilot.selfdrive.navigation import navd

      sm = MagicMock()
      pm = MagicMock()
      params = MagicMock()
      params.get.side_effect = lambda k: "en" if k == "LanguageSetting" else None
      engine = navd.RouteEngine(sm, pm, params=params)
      engine.mapbox_token = "test-token"
      engine.last_position = (-118.215, 33.824)
      engine.nav_destination = (-117.323, 33.122)
      engine.route = [{"distance": 100.0, "duration": 10.0, "bannerInstructions": []}] * 2
      engine.route_geometry = [
        np.array([[-118.215, 33.824], [-118.215, 33.825]]),
        np.array([[-118.214, 33.825], [-118.213, 33.825]]),
      ]
      engine.step_idx = 0

      # Transient LTE dropout during reroute for same destination keeps existing route intact
      with patch.object(navd.requests, "get", side_effect=requests.exceptions.ConnectionError("LTE down")):
        engine.calculate_route((-117.323, 33.122))
      assert engine.route is not None
      assert engine.step_idx == 0

      # Moving onto step 1 geometry snaps step_idx forward without triggering an LTE reroute
      engine.last_position = (-118.2135, 33.825)
      assert engine.should_recompute() is False
      assert engine.step_idx == 1

      # Brand new destination failing over LTE clears stale route cleanly
      with patch.object(navd.requests, "get", side_effect=requests.exceptions.ConnectionError("LTE down")):
        engine.calculate_route((-117.999, 33.999))
      assert engine.route is None
      assert engine.step_idx is None

  def test_asymmetric_rht_left_vs_right_nav_turn_windows(self):
    """Route 0000004c seg 3 (CA-163 N) & seg 1 (Richmond St): wider RHT left window (18m) vs right (15m)."""
    # CA-163 N left turn at 17.8m, 8.4 mph -> MUST fire turnLeft before driver has to manually crank!
    assert classify_nav_maneuver("turn", "left", 17.8, 8.4 * CV.MPH_TO_MS) == (log.Desire.turnLeft, True)
    # Wardlow stop bar at 19m, 5 mph -> still stays none
    assert classify_nav_maneuver("turn", "left", 19.0, 5.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # Right turn at 16.5m, 8 mph -> stays none until closer to tight right-hand curb (<= 15m)
    assert classify_nav_maneuver("turn", "right", 16.5, 8.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    assert classify_nav_maneuver("turn", "right", 15.0, 8.0 * CV.MPH_TO_MS) == (log.Desire.turnRight, True)

  def test_post_manual_turn_resume_does_not_repulse_stale_right_turn(self):
    """Route 0000004c seg 1 (Richmond St): resuming latActive at -6.5m after manual turn must NOT pulse turnRight."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Enter right-turn window at stop bar; model latches turnRight
    dh.update(_cs(v_mph=2.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 10.5, "Richmond Street"))
    assert dh.desire == log.Desire.turnRight
    dh.update(_cs(v_mph=1.5, right=True, steer_deg=-20.0), True, 0.0,
              nav_instruction=_nav("turn", "right", 7.0, "Richmond Street"), desire_state=_ds(turnRight=1.0))
    assert dh.nav_turn_in_progress is True

    # Stop -> MADS pauses latActive=False; driver manually completes -480 deg right turn and cancels blinker
    dh.update(_cs(v_mph=0.0, right=True, standstill=True, steer_deg=-21.0), False, 0.0,
              nav_instruction=_nav("turn", "right", 6.5, "Richmond Street"), desire_state=_ds(turnRight=1.0))
    dh.update(_cs(v_mph=4.0, right=True, steer_deg=-350.0), False, 0.0,
              nav_instruction=_nav("turn", "right", 2.0, "Richmond Street"), desire_state=_ds(turnRight=0.85))
    assert dh.nav_turn_executed is True

    # Driver exits straight (+7 deg, no blinker, model tr=0.0); MADS resumes latActive=True at -6.5m
    dh.update(_cs(v_mph=6.0, right=False, steer_deg=7.0), True, 0.0,
              nav_instruction=_nav("turn", "right", -6.5, "Richmond Street"), desire_state=_ds(turnRight=0.0))
    assert dh.desire == log.Desire.none
    assert dh.nav_turn_done is True

  def test_blinker_confirmed_moving_right_turn_triggers_at_20m(self):
    """Route 00000056 seg 29 (Harbor -> South Coast Dr): moving right turn with blinker triggers at 19m."""
    # Unconfirmed right turn stays at 15m base window
    assert classify_nav_maneuver("turn", "right", 19.0, 5.0 * CV.MPH_TO_MS) == (log.Desire.none, False)
    # Slow stop-bar creep (<1.5 m/s) stays at 15m even with blinker
    assert classify_nav_maneuver("turn", "right", 19.0, 1.8 * CV.MPH_TO_MS, right_blinker=True) == (log.Desire.none, False)
    # Moving (>=1.5 m/s) with right blinker confirmed triggers up to 20m for wide multi-lane intersections
    assert classify_nav_maneuver("turn", "right", 19.0, 5.0 * CV.MPH_TO_MS, right_blinker=True) == (log.Desire.turnRight, True)
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh.update(_cs(v_mph=5.0, right=True), True, 0.0, nav_instruction=_nav("turn", "right", 19.0, "South Coast Drive"))
    assert dh.desire == log.Desire.turnRight

  def test_willow_ramp_left_curve_blocks_spurious_right_lane_change(self):
    """Route 0000006a seg 11 (Exit 3B Willow): stale right blinker must NOT fire lcR inside sharp left curve."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    # Right blinker armed at highway exit -> preLaneChange/right
    dh.update(_cs(v_mph=48.0, right=True, steer_deg=-1.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange

    # S-curve transitions hard left (+25 deg) while right blinker stays on; light hand resistance (-117 tq)
    dh.update(_cs(v_mph=31.5, right=True, steer_deg=25.0, pressed=True, torque=-117.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

    # Mirror: left blinker during sharp right curve (-22 deg) must NOT fire lcL
    dh_l = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh_l.update(_cs(v_mph=35.0, left=True, steer_deg=0.0), True, 0.0)
    assert dh_l.lane_change_state == log.LaneChangeState.preLaneChange
    dh_l.update(_cs(v_mph=30.0, left=True, steer_deg=-22.0, pressed=True, torque=120.0), True, 0.0)
    assert dh_l.lane_change_state == log.LaneChangeState.preLaneChange
    assert dh_l.desire == log.Desire.none

  def test_mild_highway_curve_still_allows_opposite_lane_change(self):
    """Normal highway curves (<= 10 deg) must still allow intentional lane changes."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh.update(_cs(v_mph=65.0, right=True, steer_deg=10.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange
    dh.update(_cs(v_mph=65.0, right=True, steer_deg=10.0, pressed=True, torque=-120.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeRight

  def test_active_lane_change_aborts_on_sharp_opposite_curve(self):
    """If laneChangeStarting began right before an S-curve reversal, abort cleanly past 25 deg opposite."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh.update(_cs(v_mph=32.0, right=True, steer_deg=5.0), True, 0.0)
    dh.update(_cs(v_mph=32.0, right=True, steer_deg=5.0, pressed=True, torque=-120.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeRight

    # Ramp bends hard left (+26 deg): aborts back to preLaneChange and stops emitting laneChangeRight
    dh.update(_cs(v_mph=30.0, right=True, steer_deg=26.0), True, 0.9)
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

    # Even with continued opposite torque while still curved left, stays parked in preLaneChange
    dh.update(_cs(v_mph=29.0, right=True, steer_deg=30.0, pressed=True, torque=-120.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

    # Once curve unwinds (< 18 deg), an intentional nudge works again
    dh.update(_cs(v_mph=35.0, right=True, steer_deg=5.0, pressed=False, torque=0.0), True, 0.0)
    dh.update(_cs(v_mph=35.0, right=True, steer_deg=5.0, pressed=True, torque=-120.0), True, 0.0)
    assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_stale_nav_step_falls_back_to_opposite_blinker_turn(self):
    """Route 00000087 seg 1: nav stuck on previous left turn (-1m) must NOT block right blinker turn."""
    dh = DesireHelper(early_e2e_nav=True, confirm_nav_turns=True)
    dh.update(_cs(v_mph=9.0, right=True), True, 0.0, nav_instruction=_nav("turn", "left", -1.0, "West 28th Street"))
    assert dh.desire == log.Desire.turnRight

  def test_navd_advances_immediately_onto_next_90deg_leg(self):
    """Route 00000087 seg 1: turning 90 deg onto leg 1 advances step_idx immediately instead of stalling at -1m."""
    import sys
    import numpy as np
    from unittest.mock import MagicMock, patch

    stubs = {}
    for mod_name in ("msgq", "openpilot.cereal.messaging", "openpilot.common.params", "openpilot.common.api", "openpilot.common.swaglog"):
      if mod_name not in sys.modules:
        stubs[mod_name] = MagicMock()
    with patch.dict(sys.modules, stubs):
      from openpilot.selfdrive.navigation import navd

      m = 1.0 / (2.0 * 3.141592653589793 * 6371008.8 / 360.0)
      engine = navd.RouteEngine(MagicMock(), MagicMock(), params=MagicMock())
      engine.route = [
        {"distance": 100.0, "duration": 10.0, "bannerInstructions": []},
        {"distance": 100.0, "duration": 10.0, "bannerInstructions": []},
      ]
      engine.route_geometry = [
        np.array([[0.0, 0.0], [0.0, 100.0 * m]]),
        np.array([[0.0, 100.0 * m], [100.0 * m, 100.0 * m]]),
      ]
      engine.step_idx = 0
      engine.last_position = (0.0, 90.0 * m)
      engine._maybe_advance_step()
      assert engine.step_idx == 0

      engine.last_position = (6.0 * m, 100.0 * m)
      engine._maybe_advance_step()
      assert engine.step_idx == 1
