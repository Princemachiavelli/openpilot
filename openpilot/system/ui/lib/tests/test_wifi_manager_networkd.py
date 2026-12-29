"""Tests for WifiManager (systemd-networkd Varlink + wpa_supplicant backend)."""
import json
import os
import socket
import tempfile
import threading
from pathlib import Path

from openpilot.common.test import Mocker, OpenpilotTestCase
from openpilot.system.ui.lib.wifi_manager import (
  ConnectStatus,
  MeteredType,
  NetworkdVarlink,
  SecurityType,
  WifiManager,
  WifiState,
  decode_wpa_ssid,
  encode_wpa_ssid_hex,
  parse_scan_results,
  parse_security_type,
  rssi_to_strength,
)


def _make_wm(mocker: Mocker, connections=None):
  mocker.patch.object(WifiManager, "_initialize")
  wm = WifiManager.__new__(WifiManager)
  wm._iface = "wlan0"
  wm._exit = True
  wm._tethering_active = False
  wm._tethering_ssid = "weedle-1234"
  wm._tethering_password = "swagswagcomma"
  wm._ipv4_forward = True
  wm._connections = dict(connections or {})
  wm._explicitly_disabled = set()
  wm._wifi_state = WifiState()
  wm._user_epoch = 0
  wm._ipv4_address = ""
  wm._current_network_metered = MeteredType.UNKNOWN
  wm._pending_save_id = None
  wm._pending_save_ssid = None
  wm._switching = False
  wm._callback_queue = []
  wm._need_auth = []
  wm._activated = []
  wm._forgotten = []
  wm._networks_updated = []
  wm._disconnected = []
  wm._wpa_cmd = None
  wm._wpa_mon = None
  wm._networkd = mocker.MagicMock()
  wm._networkd.get_ipv4_address.return_value = "192.168.4.26"
  wm._wpa_request = mocker.MagicMock(return_value="OK")
  wm._parse_status = mocker.MagicMock(return_value={"wpa_state": "COMPLETED", "ssid": "Home"})
  wm._init_connections = mocker.MagicMock()
  wm._update_networks = mocker.MagicMock()
  return wm


class TestWpaParsing(OpenpilotTestCase):
  def test_decode_utf8_and_escapes(self):
    assert decode_wpa_ssid(r"Shane\xe2\x80\x99s iPhone") == "Shane\u2019s iPhone"
    assert decode_wpa_ssid(r'My\\"Net"') == 'My\\"Net"'
    assert bytes.fromhex(encode_wpa_ssid_hex("Café 🚀")).decode("utf-8") == "Café 🚀"

  def test_security_and_rssi(self):
    assert parse_security_type("[ESS]") == SecurityType.OPEN
    assert parse_security_type("[WPA2-PSK-CCMP][ESS]") == SecurityType.WPA2
    assert parse_security_type("[WPA2-PSK+SAE-CCMP][ESS]") == SecurityType.WPA3
    assert parse_security_type("[WPA2-EAP-CCMP][ESS]") == SecurityType.UNSUPPORTED
    assert rssi_to_strength(-20) == 100
    assert rssi_to_strength(-60) == 60
    assert rssi_to_strength(-100) == 20

  def test_parse_scan_results_dedup_strongest(self):
    raw = (
      "bssid / frequency / signal level / flags / ssid\n"
      "aa:bb:cc:dd:ee:01\t5180\t-75\t[WPA2-PSK-CCMP][ESS]\tHome\n"
      "aa:bb:cc:dd:ee:02\t2437\t-45\t[WPA2-PSK+SAE-CCMP][ESS]\tHome\n"
      "aa:bb:cc:dd:ee:03\t2412\t-60\t[ESS]\tGuest\n"
    )
    nets = {n.ssid: n for n in parse_scan_results(raw)}
    assert set(nets.keys()) == {"Home", "Guest"}
    assert nets["Home"].strength == rssi_to_strength(-45)
    assert nets["Home"].security_type == SecurityType.WPA3
    assert nets["Guest"].security_type == SecurityType.OPEN


class TestNetworkdVarlink(OpenpilotTestCase):
  def test_describe_link_and_ipv4(self):
    with tempfile.TemporaryDirectory() as td:
      sock_path = os.path.join(td, "io.systemd.Network")
      srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
      srv.bind(sock_path)
      srv.listen(2)

      def serve():
        conn, _ = srv.accept()
        with conn:
          req = json.loads(conn.recv(4096).split(b"\0", 1)[0].decode())
          assert req["method"] == "io.systemd.Network.Link.Describe"
          assert req["parameters"]["InterfaceName"] == "wlan0"
          resp = {
            "parameters": {
              "Interface": {
                "Name": "wlan0",
                "OperationalState": "routable",
                "Addresses": [
                  {"Family": 10, "AddressString": "fe80::1"},
                  {"Family": 2, "AddressString": "192.168.4.26"},
                ],
              }
            }
          }
          conn.sendall(json.dumps(resp).encode() + b"\0")

      t = threading.Thread(target=serve, daemon=True)
      t.start()
      try:
        client = NetworkdVarlink(socket_path=sock_path)
        assert client.get_ipv4_address("wlan0") == "192.168.4.26"
      finally:
        t.join(timeout=2.0)
        srv.close()

  def test_privileged_falls_back_to_tetherd_socket(self):
    with tempfile.TemporaryDirectory() as td:
      tetherd_sock = os.path.join(td, "tetherd.sock")
      srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
      srv.bind(tetherd_sock)
      srv.listen(2)
      received = []

      def serve():
        conn, _ = srv.accept()
        with conn:
          req = json.loads(conn.recv(4096).split(b"\n", 1)[0].decode())
          received.append(req)
          conn.sendall(b'{"ok": true}\n')

      t = threading.Thread(target=serve, daemon=True)
      t.start()
      try:
        client = NetworkdVarlink(socket_path=os.path.join(td, "missing.sock"), tetherd_socket=tetherd_sock)
        assert client.renew("wlan0") is True
      finally:
        t.join(timeout=2.0)
        srv.close()
      assert received == [{"op": "renew", "iface": "wlan0"}]


class TestWpaStateMachine(OpenpilotTestCase):
  def test_connected_persists_volatile_and_renews_dhcp(self, mocker):
    wm = _make_wm(mocker, connections={"Home": "0"})
    cb = mocker.MagicMock()
    wm.add_callbacks(activated=cb)
    wm._set_connecting("Home")
    wm._pending_save_id = "0"
    wm._pending_save_ssid = "Home"

    wm._handle_wpa_event("<3>CTRL-EVENT-CONNECTED - Connection to aa:bb:cc:dd:ee:ff completed [id=0 id_str=]")

    assert wm.wifi_state == WifiState(ssid="Home", status=ConnectStatus.CONNECTED)
    assert wm.ipv4_address == "192.168.4.26"
    wm._wpa_request.assert_any_call("SAVE_CONFIG")
    wm._networkd.renew.assert_called_once_with("wlan0")
    wm.process_callbacks()
    cb.assert_called_once()

  def test_wrong_key_fires_need_auth_and_removes_volatile(self, mocker):
    wm = _make_wm(mocker, connections={"BadNet": "1"})
    cb = mocker.MagicMock()
    wm.add_callbacks(need_auth=cb)
    wm._set_connecting("BadNet")
    wm._pending_save_id = "1"
    wm._pending_save_ssid = "BadNet"

    wm._handle_wpa_event('<3>CTRL-EVENT-SSID-TEMP-DISABLED id=1 ssid="BadNet" auth_failures=1 duration=10 reason=WRONG_KEY')

    assert wm.wifi_state == WifiState(ssid=None, status=ConnectStatus.DISCONNECTED)
    wm._wpa_request.assert_any_call("REMOVE_NETWORK 1")
    wm._wpa_request.assert_any_call("ENABLE_NETWORK all")
    wm.process_callbacks()
    cb.assert_called_once_with("BadNet")

  def test_stale_wrong_key_for_previous_ssid_ignored(self, mocker):
    wm = _make_wm(mocker, connections={"A": "0", "B": "1"})
    cb = mocker.MagicMock()
    wm.add_callbacks(need_auth=cb)
    wm._set_connecting("A")
    wm._set_connecting("B")

    wm._handle_wpa_event('<3>CTRL-EVENT-SSID-TEMP-DISABLED id=0 ssid="A" auth_failures=1 duration=10 reason=WRONG_KEY')

    assert wm.wifi_state == WifiState(ssid="B", status=ConnectStatus.CONNECTING)
    wm.process_callbacks()
    cb.assert_not_called()

  def test_disconnect_ignored_while_switching(self, mocker):
    wm = _make_wm(mocker, connections={"A": "0", "B": "1"})
    wm._set_connecting("B")
    wm._switching = True

    wm._handle_wpa_event("<3>CTRL-EVENT-DISCONNECTED bssid=aa:bb:cc:dd:ee:ff reason=3 locally_generated=1")

    assert wm.wifi_state == WifiState(ssid="B", status=ConnectStatus.CONNECTING)

  def test_connected_race_discarded_when_user_switches(self, mocker):
    wm = _make_wm(mocker, connections={"A": "0", "B": "1"})
    wm._set_connecting("A")

    def user_taps_b():
      wm._set_connecting("B")
      return {"wpa_state": "COMPLETED", "ssid": "A"}

    wm._parse_status.side_effect = user_taps_b
    wm._handle_wpa_event("<3>CTRL-EVENT-CONNECTED - Connection to aa:bb:cc:dd:ee:ff completed")

    assert wm.wifi_state == WifiState(ssid="B", status=ConnectStatus.CONNECTING)

  def test_safe_save_config_preserves_explicitly_disabled_profiles(self, mocker):
    wm = _make_wm(mocker)
    wm._wpa_request.side_effect = [
      "network id / ssid / bssid / flags\n0\tHome\tany\t[CURRENT]\n1\tDashcam\tany\t[DISABLED]\n2\tiPhone\tany\t\n",
      "OK",
      "OK",
      "OK",
      "OK",
    ]
    WifiManager._init_connections(wm, record_disabled=True)
    assert wm._explicitly_disabled == {"Dashcam"}

    wm._safe_save_config()

    calls = [c.args[0] for c in wm._wpa_request.call_args_list]
    assert "ENABLE_NETWORK 0" in calls
    assert "DISABLE_NETWORK 1" in calls
    assert "ENABLE_NETWORK 2" in calls
    assert calls[-1] == "SAVE_CONFIG"

  def test_tethering_uses_tetherd_socket_without_sudo(self, mocker):
    wm = _make_wm(mocker)
    mock_call = mocker.patch("openpilot.system.ui.lib.wifi_manager._tetherd_call", return_value={"ok": True})

    wm._start_tethering()
    assert wm.is_tethering_active() is True
    assert mock_call.call_args.args[0] == {
      "op": "start",
      "iface": "wlan0",
      "ssid": "weedle-1234",
      "password": "swagswagcomma",
      "ipv4_forward": True,
    }

    wm._stop_tethering()
    assert wm.is_tethering_active() is False
    assert mock_call.call_args.args[0] == {"op": "stop", "iface": "wlan0"}

  def test_metered_updates_id_str_and_saves(self, mocker):
    wm = _make_wm(mocker, connections={"Home": "0"})
    wm._wifi_state = WifiState(ssid="Home", status=ConnectStatus.CONNECTED)
    wm._requests = mocker.MagicMock()
    wm._requests.put.side_effect = lambda fn: fn()
    mocker.patch("openpilot.system.ui.lib.wifi_manager._load_json_dict", return_value={})
    mock_save = mocker.patch("openpilot.system.ui.lib.wifi_manager._save_json_dict")

    wm.set_current_network_metered(MeteredType.YES)

    mock_save.assert_called_once()
    wm._wpa_request.assert_any_call('SET_NETWORK 0 id_str "1"')
    wm._wpa_request.assert_any_call("SAVE_CONFIG")
    assert wm.current_network_metered == MeteredType.YES
