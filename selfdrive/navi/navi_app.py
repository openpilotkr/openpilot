"""Receive safety and signal data from the external Kisa navigation apps."""

from dataclasses import dataclass, field
from ipaddress import IPv4Address
import json
import math
import selectors
import socket
import time


DISCOVERY_PORTS = (7705, 17705, 17706)
TCP_PORT = 7712
GUIDANCE_TIMEOUT = 4.0
CONTROL_GUIDANCE_TIMEOUT = 2.0
SIGNAL_TIMEOUT = 3.0
IDLE_TIMEOUT = 12.0
MAX_LINE = 2 * 1024 * 1024  # Same limit as the C4 bridge, including route/image packets.
SOURCES = {"tmap": "tmap", "naver-map": "naver"}
CAMERA_TYPES = (0, 1, 2, 3, 4, 7, 8, 75, 76)
DIRECTIONS = ("straight", "left", "right", "uturn")
COLORS = {"RED_LIGHT_ON": "red", "GREEN_LIGHT_ON": "green", "YELLOW_LIGHT_ON": "yellow"}


def number(value, low, high):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if low <= value <= high and math.isfinite(value) else None


def positive(value, maximum):
  return number(value, 1, maximum) or 0


def position(lat, lon):
  lat, lon = number(lat, -90, 90), number(lon, -180, 180)
  return lat is not None and lon is not None and (lat != 0 or lon != 0)


def route_destination(route):
  # Kisa route points use [longitude, latitude] or objects with x/y.
  for _ in range(8):
    if not isinstance(route, dict):
      break
    keys = ("destination", "vrtx", "vertices", "vertexes", "coordinates", "coords", "points", "path", "route")
    nested = next((route[key] for key in keys if key in route and route[key] is not None), None)
    if nested is None:
      break
    route = nested
  vertices = isinstance(route, list) and any(isinstance(point, (dict, list)) for point in route)
  for point in reversed(route) if vertices else (route,):
    if isinstance(point, dict) and point.get("valid", True) is True:
      lat = point.get("y", point.get("lat", point.get("latitude")))
      lon = point.get("x", point.get("lon", point.get("longitude")))
    elif isinstance(point, list) and len(point) >= 2:
      lon, lat = point[:2]
    else:
      continue
    # iNavi accepts domestic WGS84 destinations.
    lat, lon = number(lat, 33, 43), number(lon, 124, 132)
    if lat is not None and lon is not None:
      return f"geo:{lat:.7f},{lon:.7f}"
  return ""


def safety(data):
  if not isinstance(data, dict) or not position(data.get("vpPosPointLat"), data.get("vpPosPointLon")):
    return None
  cameras, bumps = [], []
  for prefix in ("nSdi", "nSdiPlus"):
    kind = number(data.get(prefix + "Type"), 0, 1000)
    distance = positive(data.get(prefix + "Dist"), 50000)
    limit = int(positive(data.get(prefix + "SpeedLimit"), 150))
    if kind in CAMERA_TYPES and distance and limit:
      cameras.append((distance, limit, kind in (2, 3, 4)))
    if kind == 22 and 0 < distance <= 1000:
      bumps.append(distance)
    block = number(data.get(prefix + "BlockType"), 1, 3)
    block_distance = positive(data.get(prefix + "BlockDist"), 50000)
    block_limit = int(positive(data.get(prefix + "BlockSpeed"), 150))
    if block in (1, 2, 3) and block_distance and block_limit:
      cameras.append((block_distance, block_limit, True))
  distance, limit, section = min(cameras, key=lambda camera: camera[0], default=(0, 0, False))
  return dict(cameraDistance=distance, cameraSpeedLimit=limit, sectionControl=section,
              bumpDistance=min(bumps, default=0), roadLimitSpeed=int(positive(data.get("nRoadLimitSpeed"), 150)))


def signal(payload, now, previous):
  update = payload.get("signal_update")
  update = update if isinstance(update, dict) else {}
  if update.get("status") == "phase_expired":
    return None
  data = payload.get("ssinf") if "ssinf" in payload else payload.get("sinf")
  if not isinstance(data, dict):
    return None
  distance = number(data.get("distance"), 0, 1000)
  loc = data.get("location")
  loc = loc if isinstance(loc, dict) else {}
  lat, lon = data.get("lat", loc.get("latitude")), data.get("lon", loc.get("longitude"))
  if distance is None or not position(lat, lon):
    return None
  point = (round(float(lat), 5), round(float(lon), 5))
  movements = {}
  for direction in DIRECTIONS:
    if "ssinf" in payload:
      state = data.get(direction)
      seconds = data.get(direction + "_remain_time")
    else:
      key = "green" if direction == "straight" else direction
      green = data.get(key + "LightOn") is True or data.get(key + "LightOn") == 1
      red = direction == "straight" and (data.get("redLightOn") is True or data.get("redLightOn") == 1)
      state = "GREEN_LIGHT_ON" if green and not red else "RED_LIGHT_ON" if red and not green else ""
      seconds = data.get(("red" if red else key) + "LightRemainTime")
    color = COLORS.get(state) if isinstance(state, str) else None
    if color is None:
      continue
    local = update.get("kind") == "local_countdown"
    remain = positive(seconds, 300)
    if local and not remain:
      continue
    deadline = now + remain if remain else None
    if local and previous and previous[0] == point:
      past_color, past_end = previous[3].get(direction, (None, None))
      if past_color == color and past_end is not None:
        deadline = min(past_end, deadline)
    movements[direction] = (color, deadline)
  return (point, now, distance, movements) if movements else None


@dataclass
class Session:
  ip: str
  received_at: float
  buffer: bytearray = field(default_factory=bytearray)
  source: str = "unknown"
  instance: str = ""
  sequence: int = -1
  foreground: bool = False
  foreground_since: float = 0
  simulation: bool = False
  guidance_at: float = float("-inf")
  guidance: dict = field(default_factory=dict)
  signal: tuple = None
  detailed_signal_at: float = float("-inf")
  destination: str = ""

  def feed(self, payload, now):
    if not isinstance(payload, dict) or payload.get("source") not in SOURCES:
      return
    if "simulation" in payload and type(payload["simulation"]) is not bool:
      return
    source = SOURCES[payload["source"]]
    state = payload.get("navi_state")
    if isinstance(state, dict):
      instance, seq = state.get("instance_id"), state.get("sequence")
      if not isinstance(instance, str) or type(seq) is not int:
        return
      if instance != self.instance or source != self.source:
        self.guidance_at, self.signal = float("-inf"), None
        self.destination = ""
        self.detailed_signal_at = float("-inf")
      elif seq <= self.sequence:
        return
      self.instance, self.sequence = instance, seq
      self.foreground = state.get("foreground") is True
      self.foreground_since = number(state.get("foreground_since_elapsed_ms"), 0, 1e15) or 0
      active = state.get("active") is True and state.get("record_only") is not True
    else:
      active = True
      if source != self.source:
        self.destination = ""
    self.source = source
    if "simulation" in payload:
      self.simulation = payload["simulation"] is True
    if not active:
      self.guidance_at = float("-inf")
      self.destination = ""
    elif "route" in payload or "vrtx" in payload:
      self.destination = route_destination(payload.get("vrtx", payload.get("route")))
    if "rgdata" in payload:
      guidance = safety(payload["rgdata"]) if active else None
      self.guidance = guidance or {}
      self.guidance_at = now if guidance is not None else float("-inf")
    if "ssinf" in payload or ("sinf" in payload and now - self.detailed_signal_at > 1.5):
      self.signal = signal(payload, now, self.signal)
      if self.signal is not None and "ssinf" in payload:
        self.detailed_signal_at = now
    elif isinstance(payload.get("signal_update"), dict) and payload["signal_update"].get("status") == "phase_expired":
      self.signal = None

  def live_signal(self, now):
    if self.signal is None or now - self.signal[1] > SIGNAL_TIMEOUT:
      return []
    return [dict(direction=direction, state=color, remainingSec=math.ceil(end - now) if end is not None else -1)
            for direction, (color, end) in self.signal[3].items() if end is None or end > now]


def snapshot(sessions, selected, now, allow_simulation, control_addresses=()):
  sources = [source for source in sessions if allow_simulation or not source.simulation]
  selected = max((source for source in sources if now - source.guidance_at <= GUIDANCE_TIMEOUT),
                 key=lambda source: (source.foreground, source.foreground_since if source.foreground else 0,
                                     source is selected, source.guidance_at), default=None)
  if selected is None:
    return None, {}
  result = dict(source=selected.source, simulation=selected.simulation, **selected.guidance)
  result["speedControlAllowed"] = (selected.ip in control_addresses and not selected.simulation and
                                   now - selected.guidance_at <= CONTROL_GUIDANCE_TIMEOUT)
  candidate = selected
  signals = candidate.live_signal(now)
  if not signals:
    # Companion apps on the same phone can supply signal data for the active drive.
    for other in sorted((s for s in sources if s is not selected and s.ip == selected.ip and
                         s.simulation == selected.simulation and s.signal is not None),
                        key=lambda s: s.signal[1], reverse=True):
      signals = other.live_signal(now)
      if signals:
        candidate = other
        break
  if signals:
    result.update(signals=signals, signalDistance=candidate.signal[2], signalSource=candidate.source)
  return selected, result


def phone_addresses(setting):
  addresses = set()
  for part in (setting or "").split(","):
    part = part.strip()
    if not part:
      continue
    try:
      addresses.add(str(IPv4Address(part)))
    except ValueError:
      continue
  return addresses


def destination_to_publish(sessions, selected, allowed):
  if selected is None:
    selected = max((session for session in sessions if session.destination and
                    session.ip in allowed and not session.simulation),
                   key=lambda session: (session.foreground, session.received_at), default=None)
  return selected.destination if selected and selected.ip in allowed and not selected.simulation else ""


def advertise(udp, addresses, port, onroad):
  for address in addresses:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
        route.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        route.connect((address, DISCOVERY_PORTS[0]))
        local_ip = route.getsockname()[0]
      packet = json.dumps(dict(ip=local_ip, Kisa2="OPKR_C2", port=port, IsOnroad=onroad)).encode()
      for destination in DISCOVERY_PORTS:
        udp.sendto(packet, (address, destination))
    except OSError:
      # Wi-Fi can disappear and come back without restarting the receiver.
      continue


def serve(publish, settings, host="0.0.0.0", port=TCP_PORT, publish_destination=None):
  sessions = {}
  selected = None
  next_advertise = 0
  next_publish = 0
  previous_targets = None
  last_destination = ""
  with selectors.DefaultSelector() as selector, socket.socket() as server, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(8)
    server.setblocking(False)
    selector.register(server, selectors.EVENT_READ)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    def disconnect(connection):
      selector.unregister(connection)
      sessions.pop(connection)
      connection.close()

    try:
      while True:
        setting, onroad, allow_simulation = settings()
        allowed = phone_addresses(setting)
        targets = allowed or ({"255.255.255.255"} if not (setting or "").strip() else set())
        for key, _ in selector.select(.25):
          sock = key.fileobj
          now = time.monotonic()
          if sock is server:
            connection, (ip, _) = server.accept()
            if len(sessions) >= 8 or (not targets or (allowed and ip not in allowed)):
              connection.close()
              continue
            connection.setblocking(False)
            sessions[connection] = Session(ip, now)
            selector.register(connection, selectors.EVENT_READ)
            continue
          session = sessions[sock]
          try:
            data = sock.recv(65536)
          except BlockingIOError:
            continue
          except OSError:
            data = b""
          if not data:
            disconnect(sock)
            continue
          session.received_at = now
          session.buffer.extend(data)
          end = session.buffer.rfind(b"\n")
          if end < 0:
            if len(session.buffer) > MAX_LINE:
              disconnect(sock)
            continue
          frames = session.buffer[:end].split(b"\n")
          del session.buffer[:end + 1]
          if len(session.buffer) > MAX_LINE or any(len(frame) > MAX_LINE for frame in frames):
            disconnect(sock)
            continue
          for frame in frames:
            # Skip large unrelated payloads, while keeping route geometry for its endpoint.
            if len(frame) > 65536 and not any(key in frame for key in (b'"rgdata"', b'"ssinf"', b'"sinf"', b'"route"', b'"vrtx"')):
              continue
            try:
              session.feed(json.loads(frame), now)
            except (ValueError, TypeError, RecursionError):
              continue
        now = time.monotonic()
        for sock, session in list(sessions.items()):
          if now - session.received_at > IDLE_TIMEOUT or not targets or (allowed and session.ip not in allowed):
            disconnect(sock)
        if now >= next_advertise or targets != previous_targets:
          advertise(udp, targets, server.getsockname()[1], onroad)
          next_advertise, previous_targets = now + 2, targets
        if now >= next_publish:
          selected, data = snapshot(sessions.values(), selected, now, allow_simulation, allowed if onroad else ())
          publish(data)
          if publish_destination is not None:
            destination = destination_to_publish(sessions.values(), selected, allowed)
            if destination != last_destination:
              publish_destination(destination)
              last_destination = destination
          next_publish = now + .25
    finally:
      for sock in list(sessions):
        disconnect(sock)


def main():
  import cereal.messaging as messaging
  from common.params import Params

  params = Params()
  publisher = messaging.PubMaster(["externalNavi"])

  def settings():
    offroad = params.get_bool("IsOffroad")
    # Allow simulated packets only with the explicitly enabled offroad camera preview.
    preview = params.get_bool("IsOpenpilotViewEnabled")
    driving = params.get_bool("IsOnroad") and not offroad and not preview
    return params.get("ExternalDeviceIP", encoding="utf8"), driving, offroad and preview

  def publish(data):
    message = messaging.new_message("externalNavi")
    message.externalNavi = data
    publisher.send("externalNavi", message)

  params.delete("ExternalNaviDestination")

  def publish_destination(destination):
    if destination:
      params.put("ExternalNaviDestination", destination)
    else:
      params.delete("ExternalNaviDestination")

  serve(publish, settings, publish_destination=publish_destination)


if __name__ == "__main__":
  main()
