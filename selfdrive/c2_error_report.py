"""Prepare a C2 diagnostic excerpt and send it only after an explicit user action."""

import getpass
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


URL = "https://opkr.o-r.kr/c2/error-logs/upload"
PRESET_URL = "https://opkr.o-r.kr/c2/error-logs/preset"
NOTICE_URL = "https://opkr.o-r.kr/c2/error-logs/notices"
TOKEN_FILE = Path("/data/.opkr-c2-report-token")
PRESET_PATH = Path(__file__).parent / "assets/addon/script/param_init_value"
MAX_BODY = 24 * 1024
MAX_LOG = 12 * 1024
KINDS = {"controls", "process", "build"}
TOKEN_PATTERN = re.compile(r"[a-f0-9]{24}")
DONGLE_PATTERN = re.compile(r"[A-Za-z0-9_-]{6,64}")
PARAM_VALUE = re.compile(r"[-0-9., ]{1,160}")
ERROR = re.compile(r"traceback|error[: ]|exception|failed|fatal|segfault|unresponsive|cannot |scons: \*\*\*", re.I)
PRIVATE = re.compile(r"authorization|bearer\s|password|passwd|private.?key|secret|token|cookie|ssid|"
                     r"dongle.?id|hardware.?serial|externaldeviceip|ipaddress|\bvin\b|longitude|latitude|\blat\b|\blon\b|"
                     r"destination|gpslocation|reg_srch|https?://[^\s]+@", re.I)
IDENTIFIERS = re.compile(r"\b(?:[0-9]{1,3}\.){3}[0-9]{1,3}\b|"
                         r"\b(?:[0-9a-f]{2}:){5}[0-9a-f]{2}\b|\b[A-HJ-NPR-Z0-9]{17}\b|"
                         r"\b01[016789][ -]?\d{3,4}[ -]?\d{4}\b|[\w.+-]+@[\w.-]+\.[a-z]{2,}", re.I)
ESCAPES = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]|[\x00-\x08\x0b-\x1f\x7f]")


def redact(text, limit):
  text = re.sub(r"-----BEGIN [^-]+-----.*?-----END [^-]+-----", "[redacted key block]", text, flags=re.S)
  lines = []
  for line in ESCAPES.sub("", text).splitlines():
    if PRIVATE.search(line) or re.fullmatch(r"[A-Za-z0-9+/=_-]{48,}", line.strip()):
      lines.append("[redacted sensitive line]")
    else:
      lines.append(IDENTIFIERS.sub("[redacted]", line)[:350])
  return "\n".join(lines).encode("utf-8")[-limit:].decode("utf-8", errors="ignore").strip()


def tail(path, size=32768):
  try:
    with Path(path).open("rb") as stream:
      stream.seek(max(stream.seek(0, os.SEEK_END) - size, 0))
      return stream.read(size).decode("utf-8", errors="replace")
  except OSError:
    return ""


def collect(kind, message):
  if kind not in KINDS:
    raise ValueError("unknown error kind")
  error_log = tail("/data/log/error.txt")
  if not error_log or kind == "build":
    try:
      result = subprocess.run(["tmux", "capture-pane", "-p", "-S", "-120"],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=2)
      tmux = result.stdout[-32768:].decode("utf-8", errors="replace")
    except (OSError, subprocess.SubprocessError):
      tmux = ""
    lines = (tmux or tail("/tmp/launch_log")).splitlines()
    selected = set()
    for index, line in enumerate(lines):
      if ERROR.search(line):
        selected.update(range(max(0, index - 1), min(len(lines), index + 5)))
    diagnostics = "\n".join(lines[index] for index in sorted(selected)[-50:])
    if diagnostics:
      error_log = diagnostics if kind == "build" else error_log or diagnostics
  return {"kind": kind, "revision": revision(),
          "message": redact(message, 768), "log": redact(error_log, MAX_LOG)}


def revision():
  value = tail("/data/params/d/GitCommit", 64).strip()
  return value if re.fullmatch(r"[0-9a-f]{7,40}", value) else ""


def preset_keys():
  return {key for key, _, value in (line.partition(":") for line in PRESET_PATH.read_text().splitlines())
          if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,63}", key) and not PRIVATE.search(key) and PARAM_VALUE.fullmatch(value)}


def preset():
  values = {}
  for key in sorted(preset_keys()):
    value = tail(Path("/data/params/d") / key, 161).strip()
    if PARAM_VALUE.fullmatch(value):
      values[key] = value
  return {"kind": "preset", "revision": revision(), "parameters": values}


def read_token():
  value = tail(TOKEN_FILE, 64).strip()
  return value if TOKEN_PATTERN.fullmatch(value) else ""


def device_identity():
  dongle = tail("/data/params/d/DongleId", 65).strip()
  return dongle if DONGLE_PATTERN.fullmatch(dongle) and dongle.lower() not in ("maintenance", "unregistered", "unknown") else ""


def remember_token(token):
  atomic_write(TOKEN_FILE, token + "\n")


def atomic_write(destination, text):
  # NamedTemporaryFile creates a private file; replacing it is safe across interrupted saves.
  with tempfile.NamedTemporaryFile(mode="w", dir=str(destination.parent), delete=False) as stream:
    path = Path(stream.name)
    try:
      stream.write(text)
      stream.flush()
      os.fsync(stream.fileno())
      os.replace(str(path), str(destination))
    finally:
      if path.exists():
        path.unlink()


def transfer(report, entered_token="", view=False):
  import requests

  preset_request = view or report.get("kind") == "preset"
  headers = {"Content-Type": "application/json"}
  if not preset_request:
    dongle = device_identity()
    if not dongle:
      return {"status": "registration"}
    headers["X-OPKR-Dongle"] = dongle
  token = (entered_token if preset_request else entered_token or read_token()).lower()
  if not TOKEN_PATTERN.fullmatch(token):
    return {"status": "token"}
  headers["Authorization"] = "Bearer " + token
  payload = None if view else json.dumps(report, ensure_ascii=False).encode("utf-8")
  if not view and (len(payload) > MAX_BODY or not (report.get("message") or report.get("log") or report.get("parameters"))):
    return {"status": "empty"}
  method = "GET" if view else "PUT" if preset_request else "POST"
  try:
    with requests.request(method, PRESET_URL if preset_request else URL, data=payload, headers=headers,
                          timeout=(5, 12), allow_redirects=False, stream=True) as response:
      if response.status_code in (200, 201):
        result = json.loads(response.raw.read(MAX_BODY if view else 1024).decode("utf-8"))
        if not isinstance(result, dict):
          return {"status": "server"}
        if view:
          return {"status": "loaded", "parameters": result.get("parameters", {}), "revision": result.get("revision", "")}
        receipt = result.get("receipt", "")
        if not isinstance(receipt, str) or not re.fullmatch(r"[a-f0-9]{12}", receipt):
          return {"status": "server"}
        if entered_token and not preset_request:
          try:
            remember_token(token)
          except OSError:
            pass
        return {"status": "sent", "receipt": receipt}
      if response.status_code == 429:
        return {"status": "limited"}
      if response.status_code in (401, 403):
        return {"status": "token"}
      if view and response.status_code == 404:
        return {"status": "missing"}
      return {"status": "server"}
  except (ValueError, OSError, requests.exceptions.RequestException):
    return {"status": "network"}


def import_preset(slot, values):
  if slot not in ("1", "2") or tail("/data/params/d/IsOffroad", 4).strip() != "1":
    return {"status": "offroad"}
  if not isinstance(values, dict):
    return {"status": "empty"}
  lines = [f"{key}:{values[key]}\n" for key in sorted(values.keys() & preset_keys())
           if isinstance(values[key], str) and PARAM_VALUE.fullmatch(values[key])]
  if not lines:
    return {"status": "empty"}
  try:
    atomic_write(Path("/data/preset" + slot), "".join(lines))
    return {"status": "imported", "count": len(lines)}
  except OSError:
    return {"status": "local"}


def notices(ack=None):
  import requests

  dongle, token = device_identity(), read_token()
  if not dongle or not token:
    return {"status": "inactive"}
  url, method = NOTICE_URL, "GET"
  if ack is not None:
    receipt, version = ack.get("id", ""), ack.get("notice", "")
    if not isinstance(receipt, str) or not re.fullmatch(r"[a-f0-9]{12}", receipt):
      return {"status": "invalid"}
    if not isinstance(version, str) or not re.fullmatch(r"[a-f0-9]{16}", version):
      return {"status": "invalid"}
    url, method = NOTICE_URL + "/" + receipt, "POST"
    ack = {"notice": version}
  try:
    with requests.request(method, url, json=ack, headers={"Authorization": "Bearer " + token, "X-OPKR-Dongle": dongle},
                          timeout=(3, 6), stream=True, allow_redirects=False) as response:
      if response.status_code in (401, 403):
        return {"status": "inactive"}
      if response.status_code == 200:
        result = json.loads(response.raw.read(MAX_BODY).decode("utf-8"))
        if isinstance(result, dict):
          return {**result, "status": "ok"}
  except (ValueError, OSError, requests.exceptions.RequestException):
    pass
  return {"status": "network"}


def main():
  command = sys.argv[1]
  if command == "collect":
    message = sys.stdin.buffer.read(4096).decode("utf-8", errors="replace")
    print(json.dumps(collect(sys.argv[2], message)))
  elif command == "preset":
    print(json.dumps(preset()))
  elif command in ("send", "view"):
    request = json.loads(sys.stdin.buffer.read(MAX_BODY * 2))
    print(json.dumps(transfer(request.get("report", {}), request.get("token", ""), view=command == "view")))
  elif command == "import":
    print(json.dumps(import_preset(sys.argv[2], json.loads(sys.stdin.buffer.read(MAX_BODY)))))
  elif command in ("notices", "ack"):
    ack = json.loads(sys.stdin.buffer.read(1024)) if command == "ack" else None
    print(json.dumps(notices(ack)))
  elif command == "terminal":
    report = collect("build", "")
    print(report["log"] or "No error excerpt was found.")
    if report["log"] and input("Type SEND to send the excerpt to opkr.o-r.kr: ") == "SEND":
      print(json.dumps(transfer(report, "" if read_token() else getpass.getpass("Device upload code: ").strip())))
  else:
    raise SystemExit(2)


if __name__ == "__main__":
  main()
