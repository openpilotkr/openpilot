"""Queue and send explicitly selected C2 driving segments."""
import bz2
import hashlib
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
import zipfile

from selfdrive.c2_error_report import URL, atomic_write, request_report, tail


ROOT = Path("/data/media/0/realdata")
PARAMS = Path("/data/params/d")
QUEUE = Path("/data/.opkr-c2-route-reports")
ROUTE = r"[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2}"
SEGMENT = re.compile(r"(" + ROUTE + r")--([0-9]{1,6})")
RECEIPT = re.compile(r"[a-f0-9]{12}")
EARLY_SECONDS = 12
MAX_ARCHIVE = 64 * 1024 * 1024
MAX_AGE = 24 * 60 * 60
FINISHED = {"uploaded", "uploaded_no_video", "failed", "missing", "too_large"}
FILES = ("rlog.bz2", "qlog.bz2")
# Only switches that can change control behavior, event handling or recording.
DIAGNOSTIC_SWITCHES = (
  "OpenpilotEnabledToggle", "Passive", "AutoEnable", "RadarDisable", "UFCModeEnabled",
  "NoSmartMDPS", "StockLKASEnabled", "IgnoreCANErroronISG", "ComIssueGone",
  "E2ELong", "OpkrVariableCruise", "OpkrMonitoringMode", "OpkrEnableLogger",
)
VEHICLE_SWITCHES = ("openpilotLongitudinalControl", "radarOffCan", "pcmCruise")
HYUNDAI_BUSES = ("sccBus", "mdpsBus", "sasBus", "fcaBus")
MODEL_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._()/+-]{0,95}")


def is_onroad():
  return tail(PARAMS / "IsOnroad", 4).strip() == "1"


def diagnostic_settings(data):
  """Keep the attachment manifest limited to known names and value types."""
  if not isinstance(data, dict):
    return {}
  settings = {}
  model = data.get("selected_model")
  if isinstance(model, str) and MODEL_NAME.fullmatch(model):
    settings["selected_model"] = model
  switches = data.get("configured_switches")
  if isinstance(switches, dict):
    settings["configured_switches"] = {key: switches[key] for key in DIAGNOSTIC_SWITCHES
                                       if type(switches.get(key)) is bool}
  vehicle = data.get("startup_vehicle")
  if isinstance(vehicle, dict):
    startup = {key: vehicle[key] for key in VEHICLE_SWITCHES if type(vehicle.get(key)) is bool}
    fingerprint = vehicle.get("fingerprint")
    if isinstance(fingerprint, str) and MODEL_NAME.fullmatch(fingerprint):
      startup["fingerprint"] = fingerprint
    for key in HYUNDAI_BUSES:
      bus = vehicle.get(key)
      if type(bus) is int and -1 <= bus <= 3:
        startup[key] = bus
    if startup:
      settings["startup_vehicle"] = startup
  return settings


def vehicle_settings(vehicle):
  data = {"fingerprint": vehicle.carFingerprint}
  data.update({key: getattr(vehicle, key) for key in VEHICLE_SWITCHES})
  if vehicle.carName == "hyundai":
    data.update({key: getattr(vehicle, key) for key in HYUNDAI_BUSES})
  return data


def startup_vehicle():
  try:
    with (PARAMS / "CarParams").open("rb") as stream:
      raw = stream.read(65537)
    if not raw or len(raw) > 65536:
      return {}
    from capnp import KjException
    from cereal import car
  except (OSError, ImportError):
    return {}
  try:
    return vehicle_settings(car.CarParams.from_bytes(raw))
  except (KjException, ValueError):
    return {}


def recorded_vehicle(route, segment):
  """Recover vehicle settings from the selected drive, even after a restart."""
  try:
    from capnp import KjException
    from cereal import car, log
  except ImportError:
    return {}
  # Every segment starts with initData. Segment zero can also have carParams
  # published after the logger captured its initial parameter snapshot.
  for name in dict.fromkeys((segment, f"{route}--0")):
    folder = ROOT / name
    for filename in ("qlog.bz2", "rlog.bz2"):
      if (folder / (filename + ".lock")).exists():
        continue
      try:
        with bz2.open(str(folder / filename), "rb") as stream:
          prefix = stream.read(2 * 1024 * 1024)
        for event in log.Event.read_multiple_bytes(prefix):
          if event.which() == "carParams":
            return vehicle_settings(event.carParams)
          if event.which() == "initData":
            for entry in event.initData.params.entries:
              if entry.key == "CarParams" and 0 < len(entry.value) <= 65536:
                return vehicle_settings(car.CarParams.from_bytes(entry.value))
      except (OSError, EOFError, KjException, ValueError):
        continue  # Logs can be missing, incomplete or cut off at the read limit.
  return {}


def capture_settings(onroad, route, segment):
  switches = {}
  for key in DIAGNOSTIC_SWITCHES:
    value = tail(PARAMS / key, 4).strip()
    if value in ("0", "1"):
      switches[key] = value == "1"
  data = {"selected_model": tail(PARAMS / "CarModel", 128).strip(), "configured_switches": switches}
  if onroad and is_onroad() and tail(PARAMS / "CurrentRoute", 64).strip() == route:
    data["startup_vehicle"] = startup_vehicle()
  elif not onroad:
    data["startup_vehicle"] = recorded_vehicle(route, segment)
  return diagnostic_settings(data)


def capture_route():
  if tail(PARAMS / "OpkrEnableLogger", 4).strip() != "1":
    return {}
  timestamp = time.time()
  monotonic_ns = (time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME")
                  else time.monotonic_ns())
  onroad = is_onroad()
  route = tail(PARAMS / "CurrentRoute", 64).strip()
  if onroad and not re.fullmatch(ROUTE, route):
    return {}

  candidates = []
  try:
    # On-road, the active route is unambiguous. Off-road, allow a recently finished drive.
    dirs = ROOT.glob(route + "--*") if onroad else ROOT.iterdir()
    available = set()
    for folder in dirs:
      match = SEGMENT.fullmatch(folder.name)
      if match is None or not (folder / "rlog.bz2").is_file():
        continue
      available.add(folder.name)
      lock = folder / "rlog.bz2.lock"
      try:
        start = lock.stat().st_mtime
        active = True
      except FileNotFoundError:
        start = (folder / "rlog.bz2").stat().st_mtime
        active = False
      if start <= timestamp and (onroad or (not active and timestamp - start < 30 * 60)):
        candidates.append((match[1], int(match[2]), start, active))
  except OSError:
    return {}
  if not candidates:
    return {}
  route, part, start, active = max(candidates)
  segments = [f"{route}--{part}"]
  previous = f"{route}--{part - 1}"
  if active and timestamp - start < EARLY_SECONDS and previous in available:
    segments.insert(0, previous)
  return {"segments": segments, "selected_at": int(timestamp), "log_mono_ns": monotonic_ns, "onroad": onroad,
          "diagnostic_settings": capture_settings(onroad, route, segments[-1])}


def valid_selection(selection, max_age=MAX_AGE):
  if not isinstance(selection, dict):
    return False
  segments = selection.get("segments")
  if not isinstance(segments, list) or not 1 <= len(segments) <= 2:
    return False
  matches = [SEGMENT.fullmatch(name) if isinstance(name, str) else None for name in segments]
  if not all(matches):
    return False
  if len(matches) == 2 and (matches[0][1] != matches[1][1] or int(matches[0][2]) + 1 != int(matches[1][2])):
    return False
  selected_at = selection.get("selected_at")
  return (type(selected_at) is int and -120 <= time.time() - selected_at < max_age
          and type(selection.get("log_mono_ns")) is int)


def read_job(path):
  try:
    data = json.loads(path.read_text())
    return data if isinstance(data, dict) else {}
  except (OSError, ValueError):
    return {}


def queue_available():
  return sum(read_job(path).get("state") not in FINISHED for path in QUEUE.glob("*.json")) < 5


def enqueue(receipt, selection, video):
  if not RECEIPT.fullmatch(receipt) or not valid_selection(selection):
    return False
  try:
    QUEUE.mkdir(mode=0o700, exist_ok=True)
    path = QUEUE / (receipt + ".json")
    prior_state = read_job(path).get("state")
    if prior_state is None or prior_state in {"failed", "missing", "too_large"}:
      atomic_write(path, json.dumps({"receipt": receipt, "selection": selection, "video": video,
                                     "created": time.time(), "state": "waiting"}))
    return True
  except OSError:
    return False


def update(path, job, state, **values):
  job.update(state=state, **values)
  atomic_write(path, json.dumps(job))


def archive_digest(file):
  digest = hashlib.sha256()
  with file.open("rb") as stream:
    for chunk in iter(lambda: stream.read(256 * 1024), b""):
      digest.update(chunk)
  return digest.hexdigest()


def front_video(folder, temporary, stage):
  preview, original = folder / "qcamera.ts", folder / "fcamera.hevc"
  if preview.is_file() and preview.stat().st_size > 0:
    if original.is_file() and 0 < original.stat().st_size < preview.stat().st_size:
      return original, original.name
    return preview, preview.name
  if not original.is_file() or not original.stat().st_size:
    return None, ""
  if original.stat().st_size <= 4 * 1024 * 1024:
    return original, original.name

  ffmpeg = next((p for p in (shutil.which("ffmpeg"), "/data/openpilot/third_party/ffmpeg/ffmpeg",
                             "/system/comma/usr/bin/ffmpeg") if p and os.access(p, os.X_OK)), None)
  if ffmpeg is None:
    return None, ""
  if is_onroad():
    return None, "offroad"
  encoded = temporary / "fcamera.mp4"
  stage("encoding")
  command = [ffmpeg, "-nostdin", "-v", "error", "-threads", "1", "-i", str(original),
             "-vf", "scale=480:-2,fps=15", "-an", "-c:v", "libx264", "-threads", "1",
             "-preset", "ultrafast", "-crf", "28", "-y", str(encoded)]
  try:
    encoder = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  except OSError:
    return None, ""
  with encoder as process:
    deadline = time.monotonic() + 600
    while True:
      try:
        code = process.wait(timeout=1)
        break
      except subprocess.TimeoutExpired:
        if is_onroad() or time.monotonic() >= deadline:
          process.kill()
          return None, "offroad" if is_onroad() else ""
  if code == 0 and encoded.is_file() and 0 < encoded.stat().st_size < original.stat().st_size:
    return encoded, encoded.name
  return None, ""


def build_archive(job, archive, stage=lambda _: None):
  selection = job["selection"]
  folders = [ROOT / name for name in selection["segments"]]
  if any(not folder.is_dir() for folder in folders):
    return "missing", None
  if any(any(folder.glob(pattern)) for folder in folders
         for pattern in ("rlog.bz2.lock", "fcamera.hevc.lock", "qcamera.ts.lock")):
    return ("missing" if time.time() - job["created"] > 5 * 60 else "waiting"), None
  if any(not (folder / FILES[0]).is_file() or not (folder / FILES[0]).stat().st_size for folder in folders):
    return "missing", None

  stage("preparing")
  with tempfile.TemporaryDirectory(prefix=archive.stem + "-", dir=str(QUEUE)) as directory:
    temporary = Path(directory)
    files, video_files = [], []
    for folder in folders:
      for log in FILES:
        source = folder / log
        if source.is_file():
          files.append((source, folder.name + "/" + log))
      if job["video"]:
        segment_temp = temporary / folder.name
        segment_temp.mkdir()
        source, name = front_video(folder, segment_temp, stage)
        if name == "offroad":
          return "offroad", None
        if source is not None:
          video_files.append((source, folder.name + "/" + name))

    if sum(source.stat().st_size for source, _ in files) > MAX_ARCHIVE - 4096:
      return "too_large", None
    video_status = "uploaded"
    if job["video"] and (len(video_files) < len(folders) or
                         sum(source.stat().st_size for source, _ in files + video_files) > MAX_ARCHIVE - 4096):
      video_status = "uploaded_no_video"
    if sum(source.stat().st_size for source, _ in files + video_files) <= MAX_ARCHIVE - 4096:
      files.extend(video_files)
    manifest = {key: selection[key] for key in ("segments", "selected_at", "log_mono_ns", "onroad") if key in selection}
    settings = diagnostic_settings(selection.get("diagnostic_settings"))
    if settings:
      manifest["diagnostic_settings"] = settings
    manifest.update(video_requested=job["video"], files=[name for _, name in files])
    stage("preparing")
    staging = temporary / archive.name
    with zipfile.ZipFile(str(staging), "w", compression=zipfile.ZIP_STORED) as bundle:
      bundle.writestr("report.json", json.dumps(manifest, indent=2))
      for source, name in files:
        bundle.write(str(source), name)
    if staging.stat().st_size > MAX_ARCHIVE:
      return "too_large", None
    digest = archive_digest(staging)
    os.replace(str(staging), str(archive))
  return video_status, digest


class UploadProgress(io.BufferedReader):
  def __init__(self, archive, path, job):
    super().__init__(archive.open("rb", buffering=0))
    self.path = path
    self.job = job
    self.size = archive.stat().st_size
    self.last_update = 0

  def read(self, size=-1):
    data = super().read(size)
    sent = self.tell()
    now = time.monotonic()
    if data and (now - self.last_update >= 1 or (sent == self.size and self.job.get("sent") != sent)):
      update(self.path, self.job, "uploading", sent=sent, total=self.size)
      self.last_update = now
    return data


def advance(path, job):
  import requests

  archive = path.with_suffix(".zip")
  if job.get("state") in FINISHED or time.time() - job.get("created", 0) > MAX_AGE:
    if archive.exists():
      archive.unlink()
    if time.time() - job.get("created", 0) > MAX_AGE:
      path.unlink()
    return
  if not valid_selection(job.get("selection")):
    update(path, job, "missing")
    return
  if time.time() < job.get("retry_at", 0):
    return
  if not archive.is_file() or not job.get("digest"):
    completion, digest = build_archive(job, archive, lambda state: update(path, job, state))
    if digest is None:
      if completion != job["state"]:
        update(path, job, completion)
      return
    update(path, job, "uploading", digest=digest, completion=completion)
  url = URL.rsplit("/", 1)[0] + "/drive-logs/" + path.stem
  digest = job["digest"]
  try:
    update(path, job, "uploading", sent=0, total=archive.stat().st_size)
    with UploadProgress(archive, path, job) as stream:
      response = request_report("PUT", url, stream, (5, 60), signed_payload=digest.encode("ascii"),
                                extra={"Content-Type": "application/zip", "X-OPKR-Archive-SHA256": digest})
      if response is None:
        code = 401
      else:
        with response:
          code = response.status_code
  except requests.exceptions.RequestException:
    code = 503
  if code in (200, 201):
    update(path, job, job["completion"])
    archive.unlink()
  elif code in (401, 403, 404, 409, 413, 415, 422):
    update(path, job, "too_large" if code == 413 else "failed")
  else:
    update(path, job, "retry", retry_at=time.time() + 60)


def main():
  os.nice(10)
  # A hard power loss can leave a staging directory behind. Ready ZIPs are retried as-is.
  for directory in QUEUE.glob("*-*"):
    if directory.is_dir() and RECEIPT.fullmatch(directory.name.split("-", 1)[0]):
      shutil.rmtree(str(directory), ignore_errors=True)
  while True:
    for path in sorted(QUEUE.glob("*.json")):
      if not RECEIPT.fullmatch(path.stem):
        continue
      job = read_job(path)
      try:
        advance(path, job)
      except OSError:
        if job and job.get("state") not in FINISHED:
          try:
            update(path, job, "retry", retry_at=time.time() + 60)
          except OSError:
            # A full or unavailable data partition can also prevent saving the retry state.
            pass
    time.sleep(3)
