import unittest

from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import Alert, EVENTS, ET, EventName

AlertSize = log.SelfdriveState.AlertSize


class TestBsmUnavailableEvent(unittest.TestCase):
  def test_bsm_unavailable_event_defined(self):
    self.assertIn(EventName.bsmUnavailable, EVENTS)
    alert = EVENTS[EventName.bsmUnavailable][ET.WARNING]
    self.assertIsInstance(alert, Alert)
    self.assertEqual(alert.alert_size, AlertSize.mid)
    self.assertGreater(len(alert.alert_text_1), 0)
    self.assertGreater(len(alert.alert_text_2), 0)


if __name__ == "__main__":
  unittest.main()
