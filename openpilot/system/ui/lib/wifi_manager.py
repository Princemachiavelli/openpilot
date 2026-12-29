import atexit
import json
import os
import queue
import re
import socket
import subprocess
import tempfile
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import TYPE_CHECKING, Any

from openpilot.common.swaglog import cloudlog

if TYPE_CHECKING:
  from openpilot.common.params import Params
else:
  try:
    from openpilot.common.params import Params
  except (ImportError, OSError):
    Params = None

TETHERING_IP_ADDRESS = "192.168.43.1"
DEFAULT_TETHERING_PASSWORD = "swagswagcomma"
SCAN_PERIOD_SECONDS = 5
WIFI_INTERFACE = os.environ.get("OPENPILOT_WIFI_IFACE", "wlan0")
WPA_CTRL_DIR = os.environ.get("OPENPILOT_WPA_CTRL_DIR", "/run/wpa_supplicant")
NETWORKD_VARLINK_SOCK = os.environ.get("OPENPILOT_NETWORKD_VARLINK", "/run/systemd/netif/io.systemd.Network")
TETHERD_SOCK = os.environ.get("OPENPILOT_TETHERD_SOCK", "/run/nixpilot-tetherd/sock")
METERED_PATH = Path(os.environ.get("OPENPILOT_WIFI_METERED_PATH", "/data/etc/wifi_metered.json"))
TETHERING_PATH = Path(os.environ.get("OPENPILOT_WIFI_TETHERING_PATH", "/data/etc/wifi_tethering.json"))


def normalize_ssid(ssid: str) -> str:
  return ssid.replace("’", "'")  # for iPhone hotspots


class SecurityType(IntEnum):
  OPEN = 0
  WPA = 1
  WPA2 = 2
  WPA3 = 3
  UNSUPPORTED = 4


class MeteredType(IntEnum):
  UNKNOWN = 0
  YES = 1
  NO = 2


class ConnectStatus(IntEnum):
  DISCONNECTED = 0
  CONNECTING = 1
  CONNECTED = 2


@dataclass(frozen=True)
class Network:
  ssid: str
  strength: int
  security_type: SecurityType
  is_tethering: bool


@dataclass(frozen=True)
class WifiState:
  ssid: str | None = None
  status: ConnectStatus = ConnectStatus.DISCONNECTED


def decode_wpa_ssid(raw: str) -> str:
  """Decode wpa_supplicant printf-escaped SSID strings (e.g. \xe2\x80\x99) into UTF-8."""
  out = bytearray()
  i = 0
  n = len(raw)
  while i < n:
    if raw[i] == "\\" and i + 1 < n:
      nxt = raw[i + 1]
      if nxt == "x" and i + 3 < n:
        try:
          out.append(int(raw[i + 2:i + 4], 16))
          i += 4
          continue
        except ValueError:
          pass
      elif nxt == "\\":
        out.append(ord("\\"))
        i += 2
        continue
      elif nxt == '"':
        out.append(ord('"'))
        i += 2
        continue
      elif nxt == "t":
        out.append(ord("\t"))
        i += 2
        continue
      elif nxt == "n":
        out.append(ord("\n"))
        i += 2
        continue
      elif nxt == "r":
        out.append(ord("\r"))
        i += 2
        continue
    out.extend(raw[i].encode("utf-8"))
    i += 1
  return out.decode("utf-8", "replace")


def encode_wpa_ssid_hex(ssid: str) -> str:
  return ssid.encode("utf-8").hex()


def rssi_to_strength(dbm: int) -> int:
  return max(0, min(100, 120 + max(-100, min(-20, dbm))))


def parse_security_type(flags: str) -> SecurityType:
  upper = flags.upper()
  if "EAP" in upper or "802.1X" in upper:
    return SecurityType.UNSUPPORTED
  if "SAE" in upper:
    return SecurityType.WPA3
  if "WPA2-PSK" in upper or "RSN-PSK" in upper:
    return SecurityType.WPA2
  if "WPA-PSK" in upper or "WEP" in upper:
    return SecurityType.WPA
  return SecurityType.OPEN


def parse_scan_results(raw: str, tethering_ssid: str = "") -> list[Network]:
  """Parse wpa_supplicant SCAN_RESULTS output into deduplicated Network objects."""
  best: dict[str, tuple[int, SecurityType]] = {}
  for line in raw.splitlines():
    if not line or line.startswith("bssid"):
      continue
    parts = line.split("\t")
    if len(parts) < 5:
      continue
    try:
      dbm = int(parts[2])
    except ValueError:
      continue
    flags = parts[3]
    ssid = decode_wpa_ssid(parts[4])
    if not ssid or ssid.startswith("\x00"):
      continue
    strength = rssi_to_strength(dbm)
    sec = parse_security_type(flags)
    prev = best.get(ssid)
    if prev is None or strength > prev[0]:
      best[ssid] = (strength, sec)

  return [
    Network(
      ssid=ssid,
      strength=100 if ssid == tethering_ssid else strength,
      security_type=sec,
      is_tethering=ssid == tethering_ssid,
    )
    for ssid, (strength, sec) in best.items()
  ]


def _tetherd_call(payload: dict[str, Any], socket_path: str = TETHERD_SOCK, timeout: float = 10.0) -> dict[str, Any]:
  """Send a 1-line JSON request to the privileged nixpilot-tetherd Unix socket (zero sudo)."""
  try:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
      sock.settimeout(timeout)
      sock.connect(socket_path)
      sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
      buf = bytearray()
      while True:
        chunk = sock.recv(4096)
        if not chunk:
          break
        buf.extend(chunk)
        if b"\n" in chunk:
          break
    if buf:
      res = json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))
      if isinstance(res, dict):
        return res
  except (OSError, json.JSONDecodeError) as e:
    cloudlog.warning(f"nixpilot-tetherd call {payload.get('op')} failed: {e}")
  return {"ok": False}


class NetworkdVarlink:
  """Minimal zero-dependency systemd-networkd Varlink JSON client over AF_UNIX."""

  def __init__(self, socket_path: str = NETWORKD_VARLINK_SOCK, tetherd_socket: str = TETHERD_SOCK, timeout: float = 2.0):
    self._socket_path = socket_path
    self._tetherd_socket = tetherd_socket
    self._timeout = timeout

  def call(self, method: str, parameters: dict[str, Any] | None = None) -> dict[str, Any]:
    payload = json.dumps({"method": method, "parameters": parameters or {}}).encode("utf-8") + b"\0"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
      sock.settimeout(self._timeout)
      sock.connect(self._socket_path)
      sock.sendall(payload)
      buf = bytearray()
      while True:
        chunk = sock.recv(65536)
        if not chunk:
          break
        buf.extend(chunk)
        if b"\0" in chunk:
          break
    if not buf:
      raise OSError(f"Empty Varlink reply for {method}")
    reply = json.loads(buf.split(b"\0", 1)[0].decode("utf-8"))
    if "error" in reply:
      raise PermissionError(reply["error"]) if "Permission" in reply["error"] else RuntimeError(reply["error"])
    return reply.get("parameters", {})

  def describe_link(self, iface: str) -> dict[str, Any] | None:
    try:
      return self.call("io.systemd.Network.Link.Describe", {"InterfaceName": iface}).get("Interface")
    except Exception:
      return None

  def get_ipv4_address(self, iface: str) -> str:
    info = self.describe_link(iface)
    if info is not None:
      for addr in info.get("Addresses", []):
        if addr.get("Family") == 2:  # AF_INET
          ip_str = addr.get("AddressString", "")
          if ip_str and not ip_str.startswith("127."):
            return ip_str
      return ""

    # Fallback on systems without systemd-networkd (e.g. desktop dev machines)
    try:
      out = subprocess.check_output(["ip", "-j", "-4", "addr", "show", "dev", iface],
                                    text=True, stderr=subprocess.DEVNULL, timeout=1.0)
      for link in json.loads(out):
        for a in link.get("addr_info", []):
          local = a.get("local", "")
          if local and not local.startswith("127."):
            return str(local)
    except Exception:
      pass
    return ""

  def _call_privileged(self, method: str, parameters: dict[str, Any] | None, tetherd_op: str, iface: str | None = None) -> bool:
    try:
      self.call(method, parameters)
      return True
    except PermissionError:
      pass
    except Exception:
      pass
    req: dict[str, Any] = {"op": tetherd_op}
    if iface:
      req["iface"] = iface
    return bool(_tetherd_call(req, socket_path=self._tetherd_socket, timeout=5.0).get("ok", False))

  def reload(self) -> bool:
    return self._call_privileged("io.systemd.Network.Reload", {}, "reload")

  def reconfigure(self, iface: str) -> bool:
    return self._call_privileged("io.systemd.Network.Link.Reconfigure", {"InterfaceName": iface}, "reconfigure", iface)

  def renew(self, iface: str) -> bool:
    return self._call_privileged("io.systemd.Network.Link.Renew", {"InterfaceName": iface}, "renew", iface)


class WpaCtrl:
  """Direct Unix datagram control-socket client for wpa_supplicant (no D-Bus)."""

  def __init__(self, ctrl_path: str, timeout: float = 2.0):
    self._ctrl_path = ctrl_path
    self._timeout = timeout
    self._lock = threading.Lock()
    self._sock: socket.socket | None = None
    self._local_path: str | None = None

  def connect(self) -> None:
    self.close()
    fd, local_path = tempfile.mkstemp(prefix="wpa_ctrl_", dir="/tmp")
    os.close(fd)
    os.unlink(local_path)
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.settimeout(self._timeout)
    try:
      sock.bind(local_path)
      os.chmod(local_path, 0o660)
      sock.connect(self._ctrl_path)
    except Exception:
      sock.close()
      try:
        os.unlink(local_path)
      except OSError:
        pass
      raise
    self._sock = sock
    self._local_path = local_path

  def request(self, cmd: str) -> str:
    with self._lock:
      if self._sock is None:
        self.connect()
      assert self._sock is not None
      self._sock.sendall(cmd.encode("utf-8"))
      while True:
        data = self._sock.recv(16384).decode("utf-8", "replace")
        # Skip any unsolicited event prefixed with "<N>"
        if data.startswith("<") and ">" in data[:5]:
          continue
        return data

  def attach(self) -> bool:
    return self.request("ATTACH").strip() == "OK"

  def recv_event(self, timeout: float = 1.0) -> str | None:
    if self._sock is None:
      return None
    self._sock.settimeout(timeout)
    try:
      return self._sock.recv(4096).decode("utf-8", "replace").strip()
    except TimeoutError:
      return None

  def close(self) -> None:
    if self._sock is not None:
      try:
        self._sock.close()
      except OSError:
        pass
      self._sock = None
    if self._local_path is not None:
      try:
        os.unlink(self._local_path)
      except OSError:
        pass
      self._local_path = None


def _load_json_dict(path: Path) -> dict[str, Any]:
  try:
    if path.exists():
      data = json.loads(path.read_text(encoding="utf-8"))
      if isinstance(data, dict):
        return data
  except (OSError, json.JSONDecodeError):
    pass
  return {}


def _save_json_dict(path: Path, data: dict[str, Any], mode: int = 0o644, tetherd_target: str | None = None) -> None:
  content = json.dumps(data, indent=2, sort_keys=True) + "\n"
  try:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(content, encoding="utf-8")
    os.chmod(tmp, mode)
    os.replace(tmp, path)
    return
  except OSError:
    pass
  try:
    path.write_text(content, encoding="utf-8")
    return
  except OSError:
    pass
  if tetherd_target:
    if _tetherd_call({"op": "save_json", "target": tetherd_target, "data": data}, timeout=5.0).get("ok"):
      return
  cloudlog.warning(f"Failed to persist {path}")


class WifiManager:
  def __init__(self, iface: str = WIFI_INTERFACE):
    self._iface = iface
    self._ctrl_path = os.path.join(WPA_CTRL_DIR, iface)
    self._networkd = NetworkdVarlink()
    self._wpa_cmd: WpaCtrl | None = None
    self._wpa_mon: WpaCtrl | None = None

    self._networks: list[Network] = []
    self._active = True
    self._exit = False

    # Saved SSIDs -> wpa_supplicant network id (string)
    self._connections: dict[str, str] = {}
    # SSIDs explicitly configured with disabled=1 (e.g. dashcams) so SAVE_CONFIG preserves them
    self._explicitly_disabled: set[str] = set()
    self._wifi_state: WifiState = WifiState()
    self._user_epoch: int = 0
    self._ipv4_address: str = ""
    self._current_network_metered: MeteredType = MeteredType.UNKNOWN
    self._tethering_password: str = DEFAULT_TETHERING_PASSWORD
    self._ipv4_forward = False
    self._tethering_active = False

    # Volatile network id awaiting first CTRL-EVENT-CONNECTED before SAVE_CONFIG
    self._pending_save_id: str | None = None
    self._pending_save_ssid: str | None = None
    self._switching: bool = False

    self._last_network_scan: float = 0.0
    self._callback_queue: list[Callable] = []

    self._tethering_ssid = "weedle"
    if Params is not None:
      dongle_id = Params().get("DongleId")
      if dongle_id:
        self._tethering_ssid += "-" + dongle_id[:4]

    # Callbacks
    self._need_auth: list[Callable[[str], None]] = []
    self._activated: list[Callable[[], None]] = []
    self._forgotten: list[Callable[[str | None], None]] = []
    self._networks_updated: list[Callable[[list[Network]], None]] = []
    self._disconnected: list[Callable[[], None]] = []

    self._scan_lock = threading.Lock()
    self._scan_thread = threading.Thread(target=self._network_scanner, daemon=True)
    self._state_thread = threading.Thread(target=self._monitor_state, daemon=True)

    self._requests: queue.Queue[Callable[[], None]] = queue.Queue()
    threading.Thread(target=self._handle_requests, daemon=True).start()
    self._initialize()
    atexit.register(self.stop)

  def _initialize(self):
    def worker():
      self._tethering_password = self._get_tethering_password()
      self._tethering_active = self._check_tethering_unit_active()
      self._wait_for_wpa_ctrl()
      if self._exit:
        return

      self._init_connections(record_disabled=True)
      self._init_wifi_state()
      self._scan_thread.start()
      self._state_thread.start()
      cloudlog.debug("WifiManager initialized (systemd-networkd Varlink + wpa_supplicant)")

    threading.Thread(target=worker, daemon=True).start()

  def _handle_requests(self):
    while True:
      request = self._requests.get()
      try:
        request()
      except Exception:
        cloudlog.exception("WifiManager request failed")

  def _wpa_request(self, cmd: str) -> str | None:
    if self._wpa_cmd is None:
      if not os.path.exists(self._ctrl_path):
        return None
      self._wpa_cmd = WpaCtrl(self._ctrl_path)
    try:
      return self._wpa_cmd.request(cmd)
    except OSError:
      self._wpa_cmd.close()
      return None

  def _wait_for_wpa_ctrl(self):
    while not self._exit:
      if self._tethering_active:
        time.sleep(0.5)
        continue
      if os.path.exists(self._ctrl_path):
        try:
          cmd = WpaCtrl(self._ctrl_path)
          cmd.connect()
          if cmd.request("PING").strip() == "PONG":
            self._wpa_cmd = cmd
            return
          cmd.close()
        except OSError:
          pass
      time.sleep(1.0)

  def _parse_status(self) -> dict[str, str]:
    raw = self._wpa_request("STATUS")
    if not raw:
      return {}
    out: dict[str, str] = {}
    for line in raw.splitlines():
      if "=" in line:
        k, v = line.split("=", 1)
        out[k.strip()] = v.strip()
    return out

  def _init_connections(self, record_disabled: bool = False) -> None:
    raw = self._wpa_request("LIST_NETWORKS")
    if not raw:
      return
    conns: dict[str, str] = {}
    disabled: set[str] = set()
    for line in raw.splitlines():
      if not line or line.startswith("network id"):
        continue
      parts = line.split("\t")
      if len(parts) < 2:
        continue
      net_id = parts[0].strip()
      ssid = decode_wpa_ssid(parts[1])
      flags = parts[3].strip() if len(parts) >= 4 else ""
      if ssid:
        conns[ssid] = net_id
        if record_disabled and "[DISABLED]" in flags:
          disabled.add(ssid)
    self._connections = conns
    if record_disabled:
      self._explicitly_disabled = disabled
    else:
      self._explicitly_disabled.intersection_update(conns.keys())

  def _enable_autoconnect_networks(self) -> None:
    """Re-enable all saved networks except those explicitly marked disabled=1."""
    if not self._explicitly_disabled:
      self._wpa_request("ENABLE_NETWORK all")
      return
    for ssid, net_id in self._connections.items():
      if ssid in self._explicitly_disabled:
        self._wpa_request(f"DISABLE_NETWORK {net_id}")
      else:
        self._wpa_request(f"ENABLE_NETWORK {net_id}")

  def _safe_save_config(self) -> None:
    """Ensure SELECT_NETWORK never persists disabled=1 onto normal networks before SAVE_CONFIG."""
    self._enable_autoconnect_networks()
    self._wpa_request("SAVE_CONFIG")

  def _init_wifi_state(self, block: bool = True):
    def worker():
      epoch = self._user_epoch
      if self._tethering_active:
        if self._user_epoch == epoch:
          self._wifi_state = WifiState(ssid=self._tethering_ssid, status=ConnectStatus.CONNECTED)
          self._ipv4_address = self._networkd.get_ipv4_address(self._iface) or TETHERING_IP_ADDRESS
          self._current_network_metered = MeteredType.UNKNOWN
        return

      status_map = self._parse_status()
      wpa_state = status_map.get("wpa_state", "")
      ssid_raw = status_map.get("ssid", "")
      ssid = decode_wpa_ssid(ssid_raw) if ssid_raw else None

      if wpa_state == "COMPLETED" and ssid:
        status = ConnectStatus.CONNECTED
      elif wpa_state in ("ASSOCIATING", "ASSOCIATED", "4WAY_HANDSHAKE", "GROUP_HANDSHAKE", "AUTHENTICATING"):
        status = ConnectStatus.CONNECTING
      else:
        status = ConnectStatus.DISCONNECTED
        ssid = None

      if self._user_epoch != epoch:
        return

      self._wifi_state = WifiState(ssid=ssid, status=status)
      self._update_active_connection_info()

    if block:
      worker()
    else:
      self._requests.put(worker)

  def add_callbacks(self, need_auth: Callable[[str], None] | None = None,
                    activated: Callable[[], None] | None = None,
                    forgotten: Callable[[str | None], None] | None = None,
                    networks_updated: Callable[[list[Network]], None] | None = None,
                    disconnected: Callable[[], None] | None = None):
    if need_auth is not None:
      self._need_auth.append(need_auth)
    if activated is not None:
      self._activated.append(activated)
    if forgotten is not None:
      self._forgotten.append(forgotten)
    if networks_updated is not None:
      self._networks_updated.append(networks_updated)
    if disconnected is not None:
      self._disconnected.append(disconnected)

  @property
  def networks(self) -> list[Network]:
    return sorted(self._networks, key=lambda n: (n.ssid != self._wifi_state.ssid, not self.is_connection_saved(n.ssid), -n.strength, n.ssid.lower()))

  @property
  def wifi_state(self) -> WifiState:
    return self._wifi_state

  @property
  def ipv4_address(self) -> str:
    return self._ipv4_address

  @property
  def current_network_metered(self) -> MeteredType:
    return self._current_network_metered

  @property
  def connecting_to_ssid(self) -> str | None:
    wifi_state = self._wifi_state
    return wifi_state.ssid if wifi_state.status == ConnectStatus.CONNECTING else None

  @property
  def connected_ssid(self) -> str | None:
    wifi_state = self._wifi_state
    return wifi_state.ssid if wifi_state.status == ConnectStatus.CONNECTED else None

  @property
  def tethering_password(self) -> str:
    return self._tethering_password

  def _set_connecting(self, ssid: str | None):
    self._user_epoch += 1
    self._wifi_state = WifiState(ssid=ssid, status=ConnectStatus.DISCONNECTED if ssid is None else ConnectStatus.CONNECTING)

  def _enqueue_callbacks(self, cbs: list[Callable], *args):
    for cb in cbs:
      self._callback_queue.append(lambda _cb=cb: _cb(*args))

  def process_callbacks(self):
    to_run, self._callback_queue = self._callback_queue, []
    for cb in to_run:
      cb()

  def set_active(self, active: bool):
    self._active = active
    if active:
      self._init_wifi_state(block=False)
      self._update_networks(block=False)

  def _monitor_state(self):
    while not self._exit:
      if self._tethering_active or not os.path.exists(self._ctrl_path):
        if self._wpa_mon is not None:
          self._wpa_mon.close()
          self._wpa_mon = None
        time.sleep(0.5)
        continue

      if self._wpa_mon is None:
        try:
          mon = WpaCtrl(self._ctrl_path)
          mon.connect()
          if not mon.attach():
            mon.close()
            time.sleep(1.0)
            continue
          self._wpa_mon = mon
        except OSError:
          time.sleep(1.0)
          continue

      try:
        event = self._wpa_mon.recv_event(timeout=1.0)
      except OSError:
        self._wpa_mon.close()
        self._wpa_mon = None
        continue

      if event is None:
        # Refresh IPv4 periodically while connected until DHCP lease arrives
        if self._wifi_state.status == ConnectStatus.CONNECTED and not self._ipv4_address:
          self._update_active_connection_info()
        continue

      self._handle_wpa_event(event)

  def _handle_wpa_event(self, event: str):
    # Strip "<N>" log-level prefix emitted by wpa_supplicant
    if event.startswith("<") and ">" in event[:5]:
      event = event.split(">", 1)[1].strip()

    if event.startswith("CTRL-EVENT-SCAN-RESULTS"):
      self._update_networks(block=False)
      return

    if event.startswith("Trying to associate with") or event.startswith("Associated with"):
      if self._wifi_state.status == ConnectStatus.DISCONNECTED:
        m = re.search(r"SSID='([^']*)'", event)
        ssid = decode_wpa_ssid(m.group(1)) if m else self._wifi_state.ssid
        if ssid:
          self._wifi_state = WifiState(ssid=ssid, status=ConnectStatus.CONNECTING)
      return

    if event.startswith("CTRL-EVENT-CONNECTED"):
      epoch = self._user_epoch
      status_map = self._parse_status()
      ssid_raw = status_map.get("ssid", "")
      ssid = decode_wpa_ssid(ssid_raw) if ssid_raw else self._wifi_state.ssid
      if self._user_epoch != epoch:
        return

      self._switching = False
      # Persist volatile newly-added network once handshake succeeds
      if self._pending_save_id is not None and (ssid is None or ssid == self._pending_save_ssid):
        self._pending_save_id = None
        self._pending_save_ssid = None
        self._safe_save_config()
        self._init_connections()

      self._wifi_state = WifiState(ssid=ssid, status=ConnectStatus.CONNECTED)
      self._networkd.renew(self._iface)
      self._update_active_connection_info()
      self._enqueue_callbacks(self._activated)
      return

    is_wrong_key = (
      ("CTRL-EVENT-SSID-TEMP-DISABLED" in event and ("reason=WRONG_KEY" in event or "reason=AUTH_FAILED" in event))
      or "4-Way Handshake failed" in event
      or ("CTRL-EVENT-AUTH-REJECT" in event and self._wifi_state.status == ConnectStatus.CONNECTING)
    )
    if is_wrong_key:
      # Only fire wrong-password if we are actively connecting to an SSID (prevents stale signals after switch)
      if self._wifi_state.ssid and self._wifi_state.status == ConnectStatus.CONNECTING:
        failed_ssid = self._wifi_state.ssid
        m = re.search(r'ssid="([^"]*)"', event)
        if m and decode_wpa_ssid(m.group(1)) != failed_ssid:
          return
        self._switching = False
        if self._pending_save_id is not None and self._pending_save_ssid == failed_ssid:
          self._wpa_request(f"REMOVE_NETWORK {self._pending_save_id}")
          self._connections.pop(failed_ssid, None)
          self._pending_save_id = None
          self._pending_save_ssid = None
          self._enable_autoconnect_networks()
          self._init_connections()
        self._enqueue_callbacks(self._need_auth, failed_ssid)
        self._set_connecting(None)
      return

    if event.startswith("CTRL-EVENT-DISCONNECTED"):
      if self._tethering_active or self._switching:
        return
      if self._wifi_state.status == ConnectStatus.CONNECTING and self._wifi_state.ssid in self._connections:
        return
      if self._wifi_state.status != ConnectStatus.DISCONNECTED:
        self._ipv4_address = ""
        self._current_network_metered = MeteredType.UNKNOWN
        self._set_connecting(None)
        self._enqueue_callbacks(self._disconnected)

  def _network_scanner(self):
    while not self._exit:
      if self._active and not self._tethering_active:
        if time.monotonic() - self._last_network_scan > SCAN_PERIOD_SECONDS:
          self._request_scan()
          self._last_network_scan = time.monotonic()
      time.sleep(0.5)

  def _request_scan(self):
    self._wpa_request("SCAN")

  def _update_networks(self, block: bool = True):
    if not self._active:
      return

    def worker():
      with self._scan_lock:
        if self._tethering_active:
          self._networks = [Network(ssid=self._tethering_ssid, strength=100, security_type=SecurityType.WPA2, is_tethering=True)]
          self._update_active_connection_info()
          self._enqueue_callbacks(self._networks_updated, self.networks)
          return

        raw = self._wpa_request("SCAN_RESULTS")
        if raw is None:
          return
        self._networks = parse_scan_results(raw, tethering_ssid=self._tethering_ssid)
        self._update_active_connection_info()
        self._enqueue_callbacks(self._networks_updated, self.networks)

    if block:
      worker()
    else:
      self._requests.put(worker)

  def _update_active_connection_info(self):
    if self._tethering_active:
      self._ipv4_address = self._networkd.get_ipv4_address(self._iface) or TETHERING_IP_ADDRESS
      self._current_network_metered = MeteredType.UNKNOWN
      return

    if self._wifi_state.status == ConnectStatus.CONNECTED and self._wifi_state.ssid:
      self._ipv4_address = self._networkd.get_ipv4_address(self._iface)
      metered_map = _load_json_dict(METERED_PATH)
      val = metered_map.get(self._wifi_state.ssid, 0)
      if val == MeteredType.YES:
        self._current_network_metered = MeteredType.YES
      elif val == MeteredType.NO:
        self._current_network_metered = MeteredType.NO
      else:
        self._current_network_metered = MeteredType.UNKNOWN
    else:
      self._ipv4_address = ""
      self._current_network_metered = MeteredType.UNKNOWN

  def connect_to_network(self, ssid: str, password: str, hidden: bool = False):
    self._set_connecting(ssid)
    self._switching = True

    def worker():
      if self._tethering_active:
        self._stop_tethering()

      # Remove any prior saved profile for this SSID
      if ssid in self._connections:
        self.forget_connection(ssid, block=True)

      net_id_raw = self._wpa_request("ADD_NETWORK")
      if not net_id_raw or not net_id_raw.strip().isdigit():
        cloudlog.warning(f"Failed to add wpa_supplicant network for {ssid}: {net_id_raw}")
        self._switching = False
        self._init_wifi_state()
        return

      net_id = net_id_raw.strip()
      ok = self._wpa_request(f"SET_NETWORK {net_id} ssid {encode_wpa_ssid_hex(ssid)}")
      if ok is None or ok.strip() != "OK":
        self._wpa_request(f"REMOVE_NETWORK {net_id}")
        self._switching = False
        self._init_wifi_state()
        return

      if hidden:
        self._wpa_request(f"SET_NETWORK {net_id} scan_ssid 1")
      self._wpa_request(f'SET_NETWORK {net_id} id_str "0"')

      if password:
        escaped_psk = password.replace("\\", "\\\\").replace('"', '\\"')
        res_psk = self._wpa_request(f'SET_NETWORK {net_id} psk "{escaped_psk}"')
        if res_psk is None or res_psk.strip() != "OK":
          self._wpa_request(f"REMOVE_NETWORK {net_id}")
          self._switching = False
          self._enqueue_callbacks(self._need_auth, ssid)
          self._set_connecting(None)
          return
        # Prefer WPA2/WPA3 transition when supported by wpa_supplicant
        if (self._wpa_request(f"SET_NETWORK {net_id} key_mgmt WPA-PSK SAE") or "").strip() == "OK":
          self._wpa_request(f"SET_NETWORK {net_id} ieee80211w 1")
      else:
        self._wpa_request(f"SET_NETWORK {net_id} key_mgmt NONE")

      self._explicitly_disabled.discard(ssid)
      self._pending_save_id = net_id
      self._pending_save_ssid = ssid
      self._connections[ssid] = net_id
      self._wpa_request(f"SELECT_NETWORK {net_id}")

    self._requests.put(worker)

  def forget_connection(self, ssid: str, block: bool = False):
    def worker():
      net_id = self._connections.pop(ssid, None)
      self._explicitly_disabled.discard(ssid)
      if net_id is None:
        cloudlog.warning(f"Trying to forget unknown connection: {ssid}")
      else:
        if self._wifi_state.ssid == ssid and self._wifi_state.status == ConnectStatus.CONNECTED:
          self._set_connecting(None)
          self._ipv4_address = ""
        self._wpa_request(f"REMOVE_NETWORK {net_id}")
        self._safe_save_config()
        self._init_connections()

      self._enqueue_callbacks(self._forgotten, ssid)

    if block:
      worker()
    else:
      self._requests.put(worker)

  def activate_connection(self, ssid: str, block: bool = False):
    self._set_connecting(ssid)
    self._switching = True

    def worker():
      if self._tethering_active and ssid != self._tethering_ssid:
        self._stop_tethering()

      net_id = self._connections.get(ssid)
      if net_id is None:
        cloudlog.warning(f"Failed to activate unknown connection: {ssid}")
        self._switching = False
        self._init_wifi_state()
        return

      res = self._wpa_request(f"SELECT_NETWORK {net_id}")
      if res is None or res.strip() != "OK":
        cloudlog.warning(f"SELECT_NETWORK {net_id} failed for {ssid}: {res}")
        self._switching = False
        self._init_wifi_state()
        return
      # Re-enable other autoconnect saved networks after selection so fallback roaming works later
      self._enable_autoconnect_networks()

    if block:
      worker()
    else:
      self._requests.put(worker)

  def is_tethering_active(self) -> bool:
    return self._tethering_active or self._wifi_state.ssid == self._tethering_ssid

  def is_connection_saved(self, ssid: str) -> bool:
    return ssid in self._connections

  def _check_tethering_unit_active(self) -> bool:
    return bool(_tetherd_call({"op": "status", "iface": self._iface}, timeout=2.0).get("active", False))

  def _get_tethering_password(self) -> str:
    data = _load_json_dict(TETHERING_PATH)
    pw = str(data.get("password", "")).strip()
    return pw if len(pw) >= 8 else DEFAULT_TETHERING_PASSWORD

  def set_tethering_password(self, password: str):
    def worker():
      self._tethering_password = password
      _save_json_dict(TETHERING_PATH, {"password": password}, mode=0o600, tetherd_target="tethering")
      if self._tethering_active:
        self._start_tethering()

    self._requests.put(worker)

  def set_ipv4_forward(self, enabled: bool):
    self._ipv4_forward = enabled

  def _start_tethering(self) -> None:
    self._set_connecting(self._tethering_ssid)
    self._tethering_active = True
    _tetherd_call({
      "op": "start",
      "iface": self._iface,
      "ssid": self._tethering_ssid,
      "password": self._tethering_password,
      "ipv4_forward": self._ipv4_forward,
    }, timeout=15.0)
    self._wifi_state = WifiState(ssid=self._tethering_ssid, status=ConnectStatus.CONNECTED)
    self._ipv4_address = TETHERING_IP_ADDRESS
    self._enqueue_callbacks(self._activated)

  def _stop_tethering(self) -> None:
    self._tethering_active = False
    _tetherd_call({"op": "stop", "iface": self._iface}, timeout=15.0)
    self._set_connecting(None)
    self._ipv4_address = ""

  def set_tethering_active(self, active: bool):
    def worker():
      if active:
        self._start_tethering()
      else:
        self._stop_tethering()

    self._requests.put(worker)

  def set_current_network_metered(self, metered: MeteredType):
    def worker():
      if self.is_tethering_active():
        return
      ssid = self._wifi_state.ssid
      if not ssid:
        cloudlog.warning("No active WiFi connection found")
        return
      data = _load_json_dict(METERED_PATH)
      if metered == MeteredType.UNKNOWN:
        data.pop(ssid, None)
      else:
        data[ssid] = int(metered)
      _save_json_dict(METERED_PATH, data, mode=0o664, tetherd_target="metered")
      net_id = self._connections.get(ssid)
      if net_id is not None:
        self._wpa_request(f'SET_NETWORK {net_id} id_str "{int(metered)}"')
        self._safe_save_config()
      self._current_network_metered = metered

    self._requests.put(worker)

  def __del__(self):
    self.stop()

  def stop(self):
    if not self._exit:
      self._exit = True
      if self._scan_thread.is_alive():
        self._scan_thread.join(timeout=2.0)
      if self._state_thread.is_alive():
        self._state_thread.join(timeout=2.0)
      if self._wpa_cmd is not None:
        self._wpa_cmd.close()
      if self._wpa_mon is not None:
        self._wpa_mon.close()
