#!/usr/bin/env python3
import sys
import argparse
import threading
import numpy as np

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.hardware import HARDWARE, PC
from openpilot.tools.lib.kbhit import KBHit

EXPO = 0.4


class Keyboard:
  def __init__(self):
    self.kb = KBHit()
    self.axis_increment = 0.05  # 5% of full actuation each key press
    self.axes_map = {'w': 'gb', 's': 'gb',
                     'a': 'steer', 'd': 'steer'}
    self.axes_values = {'gb': 0., 'steer': 0.}
    self.axes_order = ['gb', 'steer']
    self.cancel = False

  def update(self):
    key = self.kb.getch().lower()
    self.cancel = False
    if key == 'r':
      self.axes_values = dict.fromkeys(self.axes_values, 0.)
    elif key == 'c':
      self.cancel = True
    elif key in self.axes_map:
      axis = self.axes_map[key]
      incr = self.axis_increment if key in ['w', 'a'] else -self.axis_increment
      self.axes_values[axis] = float(np.clip(self.axes_values[axis] + incr, -1, 1))
    else:
      return False
    return True


class Joystick:
  def __init__(self):
    import evdev
    self._evdev = evdev
    self._dev = None
    self._events = None

    # This class supports a PlayStation 5 DualSense controller on the comma 3X
    self.cancel_button = 'BTN_NORTH'  # BTN_NORTH=X/triangle
    if HARDWARE.get_device_type() == 'pc':
      accel_axis = 'ABS_Z'
      steer_axis = 'ABS_RX'
      # TODO: once the longcontrol API is finalized, we can replace this with outputting gas/brake and steering
      self.flip_map = {'ABS_RZ': accel_axis}
    else:
      accel_axis = 'ABS_RX'
      steer_axis = 'ABS_Z'
      self.flip_map = {'ABS_RY': accel_axis}

    self.min_axis_value = {accel_axis: 0., steer_axis: 0.}
    self.max_axis_value = {accel_axis: 255., steer_axis: 255.}
    self.axes_values = {accel_axis: 0., steer_axis: 0.}
    self.axes_order = [accel_axis, steer_axis]
    self.cancel = False

  def _open_gamepad(self):
    ecodes = self._evdev.ecodes
    for path in self._evdev.list_devices():
      try:
        dev = self._evdev.InputDevice(path)
        caps = dev.capabilities()
        if ecodes.EV_ABS in caps and ecodes.EV_KEY in caps:
          keys = set(caps[ecodes.EV_KEY])
          if keys & {ecodes.BTN_GAMEPAD, ecodes.BTN_SOUTH, ecodes.BTN_NORTH, ecodes.BTN_TRIGGER}:
            for axis_name in self.axes_values:
              code = getattr(ecodes, axis_name, None)
              if code is not None and code in dict(caps[ecodes.EV_ABS]):
                info = dev.absinfo(code)
                self.min_axis_value[axis_name] = float(info.min)
                self.max_axis_value[axis_name] = float(info.max)
            return dev
        dev.close()
      except OSError:
        continue
    return None

  def _code_name(self, ev) -> str | None:
    ecodes = self._evdev.ecodes
    table = ecodes.ABS if ev.type == ecodes.EV_ABS else ecodes.BTN if ev.type == ecodes.EV_KEY else None
    if table is None:
      return None
    name = table.get(ev.code)
    return name[0] if isinstance(name, list) else name

  def update(self):
    ecodes = self._evdev.ecodes
    try:
      if self._dev is None:
        self._dev = self._open_gamepad()
        if self._dev is None:
          self.axes_values = dict.fromkeys(self.axes_values, 0.)
          return False
        self._events = self._dev.read_loop()
      ev = next(self._events)
    except (OSError, StopIteration):
      if self._dev is not None:
        try:
          self._dev.close()
        except OSError:
          pass
        self._dev = None
        self._events = None
      self.axes_values = dict.fromkeys(self.axes_values, 0.)
      return False

    if ev.type not in (ecodes.EV_ABS, ecodes.EV_KEY):
      return False
    code_name = self._code_name(ev)
    if code_name is None:
      return False
    event = (code_name, ev.value)

    # flip left trigger to negative accel
    if event[0] in self.flip_map:
      event = (self.flip_map[event[0]], -event[1])

    if event[0] == self.cancel_button:
      if event[1] == 1:
        self.cancel = True
      elif event[1] == 0:   # state 0 is falling edge
        self.cancel = False
    elif event[0] in self.axes_values:
      self.max_axis_value[event[0]] = max(event[1], self.max_axis_value[event[0]])
      self.min_axis_value[event[0]] = min(event[1], self.min_axis_value[event[0]])

      norm = -float(np.interp(event[1], [self.min_axis_value[event[0]], self.max_axis_value[event[0]]], [-1., 1.]))
      norm = norm if abs(norm) > 0.03 else 0.  # center can be noisy, deadzone of 3%
      self.axes_values[event[0]] = EXPO * norm ** 3 + (1 - EXPO) * norm  # less action near center for fine control
    else:
      return False
    return True


def send_thread(joystick):
  pm = messaging.PubMaster(['testJoystick'])

  rk = Ratekeeper(100, print_delay_threshold=None)

  while True:
    if rk.frame % 20 == 0:
      print('\n' + ', '.join(f'{name}: {round(v, 3)}' for name, v in joystick.axes_values.items()))

    joystick_msg = messaging.new_message('testJoystick')
    joystick_msg.valid = True
    joystick_msg.testJoystick.axes = [joystick.axes_values[ax] for ax in joystick.axes_order]

    pm.send('testJoystick', joystick_msg)

    rk.keep_time()


def joystick_control_thread(joystick):
  Params().put_bool('JoystickDebugMode', True, block=True)
  threading.Thread(target=send_thread, args=(joystick,), daemon=True).start()
  while True:
    joystick.update()


def main():
  joystick_control_thread(Joystick())


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description='Publishes events from your joystick to control your car.\n' +
                                               'openpilot must be offroad before starting joystick_control. This tool supports ' +
                                               'a PlayStation 5 DualSense controller on the comma 3X.',
                                   formatter_class=argparse.ArgumentDefaultsHelpFormatter)
  parser.add_argument('--keyboard', action='store_true', help='Use your keyboard instead of a joystick')
  args = parser.parse_args()

  if not PC and not Params().get_bool("IsOffroad"):
    print("The car must be off before running joystick_control.")
    sys.exit()

  print()
  if args.keyboard:
    print('Gas/brake control: `W` and `S` keys')
    print('Steering control: `A` and `D` keys')
    print('Buttons')
    print('- `R`: Resets axes')
    print('- `C`: Cancel cruise control')
  else:
    print('Using joystick, make sure to run openpilot/system/webrtc/bridge.py if running over the network!')
    print('If not running on a comma device, the mapping may need to be adjusted.')

  joystick = Keyboard() if args.keyboard else Joystick()
  joystick_control_thread(joystick)
