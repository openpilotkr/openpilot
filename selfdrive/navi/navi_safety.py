"""Use safety points exported from live Naver Map and TMAP guidance on C2."""
import argparse
import ipaddress
import json
import math
import select
import socket
import time
from collections import defaultdict
from pathlib import Path


DATA_PATH = Path("/data/navi_safety_points.json")
CAMERA_TYPES = (0, 1, 2, 3, 7, 8, 75, 76)
SOURCES = ("naver-map", "tmap")
METERS_PER_DEGREE = 111195
CELL = .005
EMPTY = (0, 0, 0)


def numeric(value, low, high):
  return type(value) in (int, float) and low <= value <= high


def valid_location(lat, lon):
  return numeric(lat, 32, 40) and numeric(lon, 123, 133)


def displacement(lat, lon, target_lat, target_lon):
  return ((target_lon - lon) * METERS_PER_DEGREE * math.cos(math.radians(lat)),
          (target_lat - lat) * METERS_PER_DEGREE)


def direction_difference(first, second):
  return abs((first - second + 180) % 360 - 180)


def recorded_points(packet):
  if not isinstance(packet, dict) or packet.get("source") not in SOURCES or packet.get("simulation") is True:
    return
  state, guide = packet.get("navi_state"), packet.get("rgdata")
  if not isinstance(state, dict) or state.get("active") is not True or not isinstance(guide, dict):
    return
  lat, lon, heading = (guide.get(key) for key in ("vpPosPointLat", "vpPosPointLon", "nPosAngle"))
  if not valid_location(lat, lon) or not numeric(heading, 0, 360) or not numeric(guide.get("nPosSpeed"), 8, 250):
    return

  for slot, coordinate in (("nSdi", "vpSdiPoint"), ("nSdiPlus", "vpSdiPlusPoint")):
    kind, limit, distance = (guide.get(slot + suffix) for suffix in ("Type", "SpeedLimit", "Dist"))
    if type(kind) is not int or (kind != 22 and (kind not in CAMERA_TYPES or not numeric(limit, 20, 150))):
      continue
    if not numeric(distance, 15, 220):
      continue
    target_lat, target_lon = guide.get(coordinate + "Lat"), guide.get(coordinate + "Lon")
    if not valid_location(target_lat, target_lon):
      continue
    east, north = displacement(lat, lon, target_lat, target_lon)
    direct = math.hypot(east, north)
    bearing = math.degrees(math.atan2(east, north)) % 360
    if direct < 10 or abs(direct - distance) > 20 or direction_difference(bearing, heading) > 20:
      continue
    yield {"source": packet["source"], "kind": kind, "limit": 0 if kind == 22 else int(limit),
           "lat": round(target_lat, 6), "lon": round(target_lon, 6), "heading": round(bearing) % 360}


def load_points(rows):
  grid = defaultdict(list)
  for row in rows:
    if not isinstance(row, dict) or row.get("source") not in SOURCES:
      continue
    lat, lon, heading, kind, limit = (row.get(key) for key in ("lat", "lon", "heading", "kind", "limit"))
    if not valid_location(lat, lon) or not numeric(heading, 0, 359) or type(kind) is not int:
      continue
    if kind != 22 and (kind not in CAMERA_TYPES or type(limit) is not int or not 20 <= limit <= 150):
      continue
    grid[int(lat / CELL), int(lon / CELL)].append((lat, lon, heading, kind, limit))
  return grid


def nearby(grid, lat, lon, heading, accuracy, speed):
  if not valid_location(lat, lon) or not numeric(heading, 0, 360) or not numeric(accuracy, .01, 8) or not numeric(speed, 2, 75):
    return EMPTY
  angle = math.radians(heading)
  sin_heading, cos_heading = math.sin(angle), math.cos(angle)
  i, j = int(lat / CELL), int(lon / CELL)
  camera, bump = None, None
  for x in range(i - 1, i + 2):
    for y in range(j - 1, j + 2):
      for target_lat, target_lon, approach, kind, limit in grid.get((x, y), ()):
        if direction_difference(heading, approach) > 25:
          continue
        east, north = displacement(lat, lon, target_lat, target_lon)
        forward = east * sin_heading + north * cos_heading
        lateral = east * cos_heading - north * sin_heading
        if not 4 < forward <= (100 if kind == 22 else 300) or abs(lateral) > 8:
          continue
        if kind == 22:
          bump = forward if bump is None else min(bump, forward)
        elif camera is None or forward < camera[0]:
          camera = (forward, limit)
  distance, limit = camera or (0, 0)
  return limit, distance, bump or 0


def export_points(inputs, output):
  unique = {}
  for path in inputs:
    with path.open(encoding="utf-8-sig") as file:
      for line in file:
        try:
          packet = json.loads(line)
        except ValueError:
          continue
        for point in recorded_points(packet):
          key = (point["source"], point["kind"], point["lat"], point["lon"], round(point["heading"] / 20) % 18)
          unique[key] = point
  if not unique:
    raise ValueError("No usable Naver Map or TMAP safety coordinates in the input")
  temporary = output.with_suffix(output.suffix + ".tmp")
  temporary.write_text(json.dumps(list(unique.values()), separators=(",", ":")) + "\n", encoding="utf-8")
  temporary.replace(output)
  return len(unique)


def record_phone(address, output):
  """Record compatible phone guidance on a PC, then copy the export to C2."""
  phone = str(ipaddress.IPv4Address(address))
  peer = None
  buffer = bytearray()
  try:
    with socket.socket() as server, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as discovery, output.open("ab") as capture:
      server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      server.bind(("", 7712))
      server.listen(2)
      next_discovery = 0
      while True:
        now = time.monotonic()
        if now >= next_discovery:
          next_discovery = now + 5
          for port in (7705, 17705, 17706):
            try:
              discovery.connect((phone, port))
              discovery.send(json.dumps({"ip": discovery.getsockname()[0], "navi_debug": 0}).encode("ascii"))
            except OSError:
              continue
        sockets = [server] if peer is None else [server, peer]
        readable, _, _ = select.select(sockets, [], [], .5)
        if server in readable:
          connected, endpoint = server.accept()
          if endpoint[0] == phone and peer is None:
            peer = connected
          else:
            connected.close()
        if peer not in readable:
          continue
        chunk = peer.recv(65536)
        if not chunk:
          peer.close()
          peer = None
          buffer.clear()
          continue
        buffer.extend(chunk)
        lines = buffer.split(b"\n")
        buffer = lines.pop()
        if len(buffer) > 2 * 1024 * 1024:
          peer.close()
          peer = None
          buffer.clear()
        for line in lines:
          try:
            packet = json.loads(line)
          except (ValueError, RecursionError):
            continue
          if any(recorded_points(packet)):
            guide = packet["rgdata"]
            keys = {"vpPosPointLat", "vpPosPointLon", "nPosAngle", "nPosSpeed"}
            keys.update(slot + suffix for slot in ("nSdi", "nSdiPlus") for suffix in ("Type", "Dist", "SpeedLimit"))
            keys.update(point + suffix for point in ("vpSdiPoint", "vpSdiPlusPoint") for suffix in ("Lat", "Lon"))
            compact = {"source": packet["source"], "navi_state": {"active": True},
                       "rgdata": {key: guide[key] for key in keys if key in guide}}
            capture.write((json.dumps(compact, separators=(",", ":")) + "\n").encode("utf-8"))
            capture.flush()
  except KeyboardInterrupt:
    return
  finally:
    if peer is not None:
      peer.close()


def main():
  import cereal.messaging as messaging
  from common.clock import sec_since_boot

  pm = messaging.PubMaster(["naviSafetySupplement"])
  sm = messaging.SubMaster(["gpsLocationExternal"])
  grid = {}
  previous = EMPTY
  file_version = None
  next_check = 0
  while True:
    now = sec_since_boot()
    if now >= next_check:
      next_check = now + 5
      try:
        info = DATA_PATH.stat()
        version = (info.st_mtime_ns, info.st_size)
        if version != file_version:
          if info.st_size > 20 * 1024 * 1024:
            raise ValueError("Safety database is too large")
          rows = json.loads(DATA_PATH.read_text(encoding="utf-8"))
          grid = load_points(rows if isinstance(rows, list) else [])
          file_version = version
      except (OSError, ValueError, RecursionError):
        grid, file_version = {}, None

    sm.update(0)
    now = sec_since_boot()
    name = "gpsLocationExternal"
    gps = sm[name]
    alert = EMPTY
    if grid and sm.valid[name] and 0 < sm.rcv_time[name] and 0 <= now - sm.rcv_time[name] < 2 and gps.flags & 1:
      alert = nearby(grid, gps.latitude, gps.longitude, gps.bearingDeg, gps.accuracy, gps.speed)
    if alert != EMPTY or alert != previous:
      msg = messaging.new_message("naviSafetySupplement")
      result = msg.naviSafetySupplement
      result.cameraSpeedLimit, result.cameraDistance, result.speedBumpDistance = alert
      pm.send("naviSafetySupplement", msg)
    previous = alert
    time.sleep(.2)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  mode = parser.add_mutually_exclusive_group()
  mode.add_argument("--export", type=Path, nargs="+", metavar="GUIDANCE_JSONL")
  mode.add_argument("--record-phone", metavar="PHONE_IPV4")
  parser.add_argument("--output", type=Path, default=Path("navi_safety_points.json"))
  args = parser.parse_args()
  if args.record_phone:
    if args.output.suffix != ".jsonl":
      parser.error("--record-phone requires --output <file.jsonl>")
    record_phone(args.record_phone, args.output)
  elif args.export:
    print("Exported %d safety points" % export_points(args.export, args.output))
  else:
    main()
