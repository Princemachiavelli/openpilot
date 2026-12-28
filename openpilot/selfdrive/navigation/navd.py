#!/usr/bin/env python3
import math
import os
import time

import numpy as np
import requests

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.api import API_HOST, Api
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.route import along_path, local_meters

NAVD_RATE_HZ = 5.0
REROUTE_DISTANCE = 25
MANEUVER_TRANSITION_THRESHOLD = 10
NEXT_STEP_APPROACH_DIST = 15.0
NEXT_STEP_MIN_ALONG = 3.0
NEXT_STEP_MAX_LATERAL = 12.0
NEXT_STEP_LATERAL_MARGIN = 2.0
GPS_DEAD_RECKON_MAX_S = 0.8
REROUTE_COUNTER_MIN = int(3 * NAVD_RATE_HZ)
ROUTE_RESEND_PERIOD = int(10 * NAVD_RATE_HZ)  # updates (~10s); a restarted mapsd gets the route within this
RECOMPUTE_HOLD = int(10 * NAVD_RATE_HZ)  # updates (~10s) between route requests


LANE_DIRECTIONS = {
  'left': 'left',
  'sharp left': 'left',
  'right': 'right',
  'sharp right': 'right',
  'slight left': 'slightLeft',
  'slight right': 'slightRight',
  'straight': 'straight',
}


def _parse_lane_direction(name: str | None) -> str:
  return LANE_DIRECTIONS.get((name or '').strip().lower(), 'none')


def set_banner(instruction, banners, distance_to_maneuver):
  """Fill the banner fields from the banner to show now: the last one still ahead of the ego, else the first."""
  if not banners:
    return
  banner = next((b for b in reversed(banners) if distance_to_maneuver < b['distanceAlongGeometry']), banners[0])
  instruction.showFull = distance_to_maneuver < banner['distanceAlongGeometry']
  primary = banner['primary']
  instruction.maneuverPrimaryText = primary.get('text') or ''
  instruction.maneuverType = primary.get('type') or ''
  instruction.maneuverModifier = primary.get('modifier') or ''
  if banner.get('secondary') is not None:
    instruction.maneuverSecondaryText = banner['secondary']['text']

  # Populate lane guidance from Mapbox banner components (sub preferred, primary fallback)
  lane_components = []
  for section_key in ('sub', 'primary'):
    section = banner.get(section_key)
    if isinstance(section, dict):
      comps = [c for c in (section.get('components') or []) if isinstance(c, dict) and c.get('type') == 'lane']
      if comps:
        lane_components = comps
        break
  if lane_components:
    lanes = []
    for comp in lane_components:
      lane = log.NavInstruction.Lane.new_message()
      lane.active = bool(comp.get('active', False))
      lane.activeDirection = _parse_lane_direction(comp.get('active_direction'))
      lane.directions = [_parse_lane_direction(d) for d in (comp.get('directions') or [])]
      lanes.append(lane)
    instruction.lanes = lanes


class RouteEngine:
  def __init__(self, sm, pm, params=None):
    self.sm = sm
    self.pm = pm
    self.params = params if params is not None else Params()

    self.last_position = None  # (longitude, latitude)
    self.last_bearing = None

    self.nav_destination = None
    self.step_idx = None
    self.route = None
    self.route_geometry = None  # an (n, 2) array of (longitude, latitude) per step

    self.recompute_hold = 0
    self.reroute_counter = 0

    self.mapbox_token = os.environ.get("MAPBOX_TOKEN")
    self.api = Api(self.params.get("DongleId")) if self.mapbox_token is None else None
    self.mapbox_host = "https://api.mapbox.com" if self.mapbox_token is not None else API_HOST.rstrip('/') + '/v1/nav'

  def update(self):
    self.sm.update(0)

    source = latest_gps_source(self.sm)
    if source is not None:
      gps = self.sm[source]
      lon, lat, bearing = gps.longitude, gps.latitude, gps.bearingDeg
      recv_t = self.sm.recv_time.get(source, 0.0) if hasattr(self.sm, "recv_time") else 0.0
      dt = (time.monotonic() - recv_t) if recv_t > 0.0 else 0.0
      if 0.02 < dt <= GPS_DEAD_RECKON_MAX_S and math.isfinite(bearing):
        v_ego = float(getattr(gps, "speed", 0.0))
        if "carState" in self.sm.valid and self.sm.valid["carState"]:
          v_ego = float(self.sm["carState"].vEgo)
        if v_ego > 0.5:
          dist_m = v_ego * dt
          rad = math.radians(bearing)
          meters_per_deg = 2.0 * math.pi * 6371008.8 / 360.0
          cos_lat = max(math.cos(math.radians(lat)), 1e-4)
          lon += (dist_m * math.sin(rad)) / (meters_per_deg * cos_lat)
          lat += (dist_m * math.cos(rad)) / meters_per_deg
      self.last_position, self.last_bearing = (lon, lat), bearing
    route = self.route
    try:
      self.recompute_route(gps_ok=source is not None)
      self.send_instruction()
    except Exception:
      cloudlog.exception("navd.failed_to_compute")
    # mapsd dedupes repeats, so a periodic resend is how a restarted mapsd gets the route
    if self.route is not route or self.sm.frame % ROUTE_RESEND_PERIOD == 0:
      self.send_route()

  def recompute_route(self, gps_ok: bool):
    if self.last_position is None:
      return

    destination = self.params.get("NavDestination")
    if destination is None:
      self.clear_route()
      self.recompute_hold = 0
      return
    new_destination = (destination['longitude'], destination['latitude'])

    # Don't recompute when GPS drifts in tunnels
    if not gps_ok and self.step_idx is not None:
      return

    self.recompute_hold -= 1
    if (self.should_recompute() or new_destination != self.nav_destination) and self.recompute_hold <= 0:
      self.recompute_hold = RECOMPUTE_HOLD
      self.calculate_route(new_destination)
      self.reroute_counter = 0

  def calculate_route(self, destination):
    assert self.last_position is not None
    cloudlog.warning(f"Calculating route {self.last_position} -> {destination}")
    prev_destination = self.nav_destination
    self.nav_destination = destination

    lang = self.params.get('LanguageSetting')
    if lang is not None:
      lang = lang.replace('main_', '')

    token = self.mapbox_token
    if self.api is not None:
      token = self.api.get_token()

    params = {
      'access_token': token,
      'geometries': 'geojson',
      'overview': 'full',
      'steps': 'true',
      'banner_instructions': 'true',
      'alternatives': 'false',
      'language': lang,
    }
    if self.last_bearing is not None:
      params['bearings'] = f"{(self.last_bearing + 360) % 360:.0f},90;"

    coords_str = ';'.join(f'{lon},{lat}' for lon, lat in (self.last_position, destination))
    url = self.mapbox_host + '/directions/v5/mapbox/driving-traffic/' + coords_str
    try:
      resp = requests.get(url, params=params, timeout=10)
      if resp.status_code != 200:
        cloudlog.event("API request failed", status_code=resp.status_code, text=resp.text, error=True)
      resp.raise_for_status()

      r = resp.json()
      if len(r['routes']):
        self.route = r['routes'][0]['legs'][0]['steps']
        self.route_geometry = [np.array(step['geometry']['coordinates'], dtype=np.float64).reshape((-1, 2)) for step in self.route]
        self.step_idx = 0
      else:
        cloudlog.warning("Got empty route response")
        self.clear_route()

    except requests.exceptions.RequestException:
      cloudlog.exception("failed to get route")
      # Preserve an already-loaded route for the same destination during transient LTE dropouts
      # so E2E nav stays alive and retries cleanly on the next RECOMPUTE_HOLD window.
      if self.route is None or prev_destination != destination:
        self.clear_route()

  def _maybe_advance_step(self):
    """Advance step_idx immediately once ego has turned onto the next leg, avoiding -1m stalls on 90-deg turns."""
    while self.step_idx is not None and self.step_idx + 1 < len(self.route):
      cur_step = self.route[self.step_idx]
      cur_along, cur_lat = along_path(self.route_geometry[self.step_idx], self.last_position)
      cur_dist = cur_step['distance'] - cur_along
      if cur_dist < -MANEUVER_TRANSITION_THRESHOLD:
        self.step_idx += 1
        self.recompute_hold = 0
        continue
      if cur_dist <= NEXT_STEP_APPROACH_DIST:
        next_along, next_lat = along_path(self.route_geometry[self.step_idx + 1], self.last_position)
        if (next_along >= NEXT_STEP_MIN_ALONG and next_lat <= NEXT_STEP_MAX_LATERAL and
            (next_lat + NEXT_STEP_LATERAL_MARGIN < cur_lat or cur_dist <= 0.0)):
          self.step_idx += 1
          self.recompute_hold = 0
          continue
      break

  def send_instruction(self):
    msg = messaging.new_message('navInstruction', valid=True)

    if self.step_idx is None:
      msg.valid = False
      self.pm.send('navInstruction', msg)
      return

    assert self.route is not None and self.route_geometry is not None and self.last_position is not None
    self._maybe_advance_step()
    step = self.route[self.step_idx]
    along_geometry, _ = along_path(self.route_geometry[self.step_idx], self.last_position)
    distance_to_maneuver_along_geometry = step['distance'] - along_geometry

    # Banner instructions are for the following maneuver step, don't use empty last step
    banner_step = step
    if not len(banner_step['bannerInstructions']) and self.step_idx == len(self.route) - 1:
      banner_step = self.route[max(self.step_idx - 1, 0)]

    # Current instruction
    msg.navInstruction.maneuverDistance = distance_to_maneuver_along_geometry
    set_banner(msg.navInstruction, banner_step['bannerInstructions'], distance_to_maneuver_along_geometry)

    # Total remaining distance and time: the rest of this step, then every step after it
    remaining = 1.0 - along_geometry / max(step['distance'], 1)
    future = self.route[self.step_idx + 1:]
    msg.navInstruction.distanceRemaining = step['distance'] * remaining + sum(s['distance'] for s in future)
    msg.navInstruction.timeRemaining = step['duration'] * remaining + sum(s['duration'] for s in future)

    self.pm.send('navInstruction', msg)

    # Transition to next route segment
    if distance_to_maneuver_along_geometry < -MANEUVER_TRANSITION_THRESHOLD:
      if self.step_idx + 1 < len(self.route):
        self.step_idx += 1
        self.recompute_hold = 0
      else:
        cloudlog.warning("Destination reached")

        # Clear route if driving away from destination
        if np.linalg.norm(local_meters(self.last_position, self.nav_destination)) > REROUTE_DISTANCE:
          self.params.remove("NavDestination")
          self.clear_route()

  def send_route(self):
    coords = np.concatenate(self.route_geometry) if self.route_geometry is not None else np.empty((0, 2))
    msg = messaging.new_message('navRoute', valid=True)
    msg.navRoute.coordinates = [{'longitude': lon, 'latitude': lat} for lon, lat in coords.tolist()]
    self.pm.send('navRoute', msg)

  def clear_route(self):
    self.route = None
    self.route_geometry = None
    self.step_idx = None
    self.nav_destination = None

  def should_recompute(self):
    if self.step_idx is None:
      return True

    assert self.route is not None and self.route_geometry is not None and self.last_position is not None
    # Don't recompute in last segment, assume destination is reached
    if self.step_idx == len(self.route) - 1:
      return False

    # TODO: Check for going wrong way in segment
    if along_path(self.route_geometry[self.step_idx], self.last_position)[1] > REROUTE_DISTANCE:
      # Before hitting Mapbox over LTE, check if ego has already advanced onto an upcoming step
      # (common on short freeway interchange ramps or fast turns without needing a reroute).
      for next_idx in range(self.step_idx + 1, min(len(self.route_geometry), self.step_idx + 4)):
        if along_path(self.route_geometry[next_idx], self.last_position)[1] <= REROUTE_DISTANCE:
          self.step_idx = next_idx
          self.reroute_counter = 0
          return False
      self.reroute_counter += 1
    else:
      self.reroute_counter = 0
    return self.reroute_counter > REROUTE_COUNTER_MIN


def main():
  pm = messaging.PubMaster(['navInstruction', 'navRoute'])
  sm = messaging.SubMaster(['gpsLocation', 'gpsLocationExternal', 'carState'])

  rk = Ratekeeper(NAVD_RATE_HZ)
  route_engine = RouteEngine(sm, pm)
  while True:
    route_engine.update()
    rk.keep_time()


if __name__ == "__main__":
  main()
