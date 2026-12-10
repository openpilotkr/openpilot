"""Prepare a C2 diagnostic excerpt and send it only after an explicit user action."""

import base64
import hashlib
import json
import os
from pathlib import Path
from urllib.parse import urlsplit
import re
import subprocess
import sys
import tempfile
import textwrap


URL = "https://opkr.o-r.kr/c2/error-logs/upload"
PRESET_URL = "https://opkr.o-r.kr/c2/error-logs/preset"
NOTICE_URL = "https://opkr.o-r.kr/c2/error-logs/notices"
TOKEN_FILE = Path("/data/.opkr-c2-report-token")
REPORT_SENT_FILE = Path("/data/.opkr-c2-report-sent")
SNAPSHOT_FILE = Path("/data/.opkr-c2-report-snapshot.json")
PRESET_PATH = Path(__file__).parent / "assets/addon/script/param_init_value"
MAX_BODY = 24 * 1024
MAX_LOG = 12 * 1024
KINDS = {"controls", "process", "build"}
TOKEN_PATTERN = re.compile(r"[a-f0-9]{24}")
PRESET_CODE_PATTERN = re.compile(r"[A-Za-z0-9_-]{4,64}")
DONGLE_PATTERN = re.compile(r"[A-Za-z0-9_-]{6,64}")
PARAM_VALUE = re.compile(r"[-0-9., ]{1,160}")
ERROR = re.compile(r"traceback|\berror\b|exception|failed|fatal|segfault|unresponsive|cannot |scons: \*\*\*", re.I)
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


ANSI_COLOR = re.compile(r"\x1b\[([0-9;]*)m")
PROCESS_NAME = re.compile(r"[a-zA-Z_][a-zA-Z0-9_]*")
TRACEBACK = re.compile(r"Traceback \(most recent call last\):", re.I)
PROCESS_CONTEXT = {"ui", "controlsd", "camerad", "thermald", "modeld", "pandad", "androidd"}


def process_status_line(raw, plain):
  names = plain.split()
  if len(PROCESS_CONTEXT.intersection(names)) < 3 or not all(PROCESS_NAME.fullmatch(name) for name in names):
    return None
  status = None
  groups = {"stopped": [], "running": []}
  colors = {"31": "stopped", "91": "stopped", "32": "running", "92": "running"}
  for index, part in enumerate(ANSI_COLOR.split(raw)):
    if index % 2:
      for code in (part or "0").split(";"):
        if code in colors:
          status = colors[code]
        elif code in ("0", "39") or re.fullmatch(r"[39][0-7]", code):
          status = None
    elif status:
      groups[status].extend(name for name in ESCAPES.sub("", part).split() if PROCESS_NAME.fullmatch(name))
  return tuple(dict.fromkeys(groups["stopped"])), tuple(dict.fromkeys(groups["running"]))


def tmux_diagnostics(text):
  lines = []
  last_stopped = ()
  stopped_records = []
  process_status_at_stop = []
  for raw in text.splitlines():
    plain = ESCAPES.sub("", raw)
    status = process_status_line(raw, plain)
    if status is not None:
      stopped, running = status
      if stopped and stopped != last_stopped:
        stopped_records.append("[STOPPED] " + ", ".join(stopped))
      if stopped:
        stopped_names, running_names = set(stopped), set(running)
        process_status_at_stop = [('-' if name in stopped_names else '+') + name for name in plain.split()
                                  if name in stopped_names or name in running_names]
      last_stopped = stopped
    elif "slow frame time:" not in plain:
      lines.append(plain)

  trace_indexes = [i for i, line in enumerate(lines) if TRACEBACK.search(line)]
  blocks = []
  traceback_lines = set()
  for i in trace_indexes[-3:]:
    start = i - 1 if i > 0 and lines[i - 1].lstrip().startswith("Process ") else i
    end = i + 1
    for j in range(i + 1, min(len(lines), i + 70)):
      if TRACEBACK.search(lines[j]):
        break
      end = j + 1
      if lines[j] and not lines[j][0].isspace():
        break
    traceback_lines.update(range(start, end))
    blocks.append("\n".join(lines[start:end]))

  selected = set()
  for index, line in enumerate(lines):
    if index not in traceback_lines and ERROR.search(line):
      selected.update(range(max(0, index - 1), min(len(lines), index + 5)))
  other = "\n".join(lines[index] for index in sorted(selected - traceback_lines)[-40:])
  statuses = stopped_records[-6:]
  if process_status_at_stop:
    statuses.insert(0, "[PROCESSES] " + " ".join(process_status_at_stop))
  return statuses, blocks, other, "\n".join(lines[-12:])


def collect(kind, message):
  if kind not in KINDS:
    raise ValueError("unknown error kind")
  error_log = tail("/data/log/error.txt")
  try:
    result = subprocess.run(["tmux", "capture-pane", "-p", "-e", "-J", "-S", "-2000"],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=2)
    tmux = result.stdout[-512 * 1024:].decode("utf-8", errors="replace")
  except (OSError, subprocess.SubprocessError):
    tmux = ""
  tmux_statuses, blocks, other, recent = tmux_diagnostics(tmux or tail("/tmp/launch_log", 128 * 1024))
  if error_log and not blocks and TRACEBACK.search(error_log):
    blocks = [error_log]
    error_log = ""
  sections = []
  alert_lines = message.splitlines()
  tags = ("[PROCESSES]", "[STOPPED]", "[RUNNING]")
  statuses = [line for line in alert_lines if line.startswith(tags)]
  message = "\n".join(line for line in alert_lines if not line.startswith(tags))
  if not any(line.startswith("[STOPPED]") for line in statuses):
    statuses = tmux_statuses or statuses
  wrapped = []
  for line in statuses:
    if line.startswith("[PROCESSES] "):
      wrapped.extend("[PROCESSES] " + part for part in textwrap.wrap(line.split(" ", 1)[1], width=280,
                                                                      break_long_words=False, break_on_hyphens=False))
    else:
      wrapped.append(line)
  if wrapped:
    # Cap the status section at whole lines so its prefixes survive redaction.
    summary = []
    remaining = 1024
    for line in wrapped:
      safe_line = redact(line, 350)
      remaining -= len(safe_line.encode("utf-8")) + 1
      if remaining < 0:
        break
      summary.append(safe_line)
    sections.append("\n".join(summary))
  if blocks:
    sections.append(redact("\n\n".join(blocks), 7 * 1024))
  if other:
    sections.append(redact(other, 2 * 1024))
  elif not blocks and kind == "controls" and message and recent:
    sections.append(redact(recent, 2 * 1024))
  if error_log:
    sections.append(redact(error_log, (1500 if sections else MAX_LOG)))
  return {"kind": kind, "revision": revision(),
          "message": redact(message, 768), "log": "\n\n".join(section for section in sections if section)}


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


def atomic_write(destination, text):
  # NamedTemporaryFile creates a private file; replacing it is safe across interrupted saves.
  stream = tempfile.NamedTemporaryFile(mode="w", dir=str(destination.parent), delete=False)
  path = Path(stream.name)
  try:
    with stream:
      stream.write(text)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(str(path), str(destination))
  finally:
    if path.exists():
      path.unlink()


def preset_request_digest(method, code, payload):
  return hashlib.sha256(method.encode() + b"\0" + code.encode() + b"\0" + (payload or b"")).hexdigest()


def signed_device_headers(method, context, payload, audience, header):
  import time
  import jwt

  keys = Path("/persist/comma")
  dongle = device_identity()
  try:
    instance = (keys / "opkr_c2_instance").read_text().strip()
    if not dongle or not re.fullmatch(r"[a-f0-9]{32}", instance):
      return None
    now = int(time.time())
    proof = jwt.encode({"sub": instance, "iat": now, "exp": now + 90, "aud": audience,
                        "dongle": dongle, "request": preset_request_digest(method, context, payload)},
                       (keys / "id_rsa").read_text(), algorithm="RS256")
    if isinstance(proof, bytes):
      proof = proof.decode("ascii")
    public = base64.b64encode((keys / "id_rsa.pub").read_bytes().strip()).decode("ascii")
    return {"X-OPKR-Dongle": dongle, header + "-Proof": proof, header + "-Key": public}
  except (OSError, ValueError, AttributeError, jwt.PyJWTError):
    return None


def preset_device_headers(method, code, payload):
  return signed_device_headers(method, code, payload, "opkr-c2-preset", "X-OPKR-Preset")


def request_report(method, url, payload, timeout, signed_payload=None, extra=None):
  import requests

  def send(headers):
    if hasattr(payload, "seek"):
      payload.seek(0)
    return requests.request(method, url, data=payload, headers={**headers, "Content-Type": "application/json", **(extra or {})},
                            timeout=timeout, allow_redirects=False, stream=True)

  signed = signed_device_headers(method, urlsplit(url).path, payload if signed_payload is None else signed_payload,
                                 "opkr-c2-reports", "X-OPKR-Report")
  token, dongle = read_token(), device_identity()
  if signed:
    response = send(signed)
    if response.status_code != 401 or not token:
      return response
    response.close()
  if token and dongle:
    return send({"Authorization": "Bearer " + token, "X-OPKR-Dongle": dongle})
  return None


def transfer(report, entered_token="", view=False):
  import requests

  preset_request = view or report.get("kind") == "preset"
  headers = {"Content-Type": "application/json"}
  token = entered_token
  if preset_request and not PRESET_CODE_PATTERN.fullmatch(token):
    return {"status": "preset_format"}
  payload = None if view else json.dumps(report, ensure_ascii=False).encode("utf-8")
  if not view and (len(payload) > MAX_BODY or not (report.get("message") or report.get("log") or report.get("parameters"))):
    return {"status": "empty"}
  method = "GET" if view else "PUT" if preset_request else "POST"
  def send(code, device_headers):
    return requests.request(method, PRESET_URL if preset_request else URL, data=payload,
                            headers={**headers, **device_headers, "Authorization": "Bearer " + code},
                            timeout=(5, 12), allow_redirects=False, stream=True)

  device_headers = {}
  try:
    if not preset_request:
      response = request_report(method, URL, payload, (5, 12))
      if response is None:
        return {"status": "registration"}
    else:
      response = send(token.lower(), {}) if TOKEN_PATTERN.fullmatch(token.lower()) else None
    if preset_request and (response is None or response.status_code == 401):
      if response is not None:
        response.close()
      device_headers = preset_device_headers(method, token, payload)
      if device_headers is None:
        return {"status": "registration"}
      response = send(token, device_headers)
    with response:
      if response.status_code in (200, 201):
        result = json.loads(response.raw.read(MAX_BODY if view else 1024).decode("utf-8"))
        if not isinstance(result, dict):
          return {"status": "server"}
        if view:
          return {"status": "loaded", "parameters": result.get("parameters", {}), "revision": result.get("revision", "")}
        receipt = result.get("receipt", "")
        if not isinstance(receipt, str) or not re.fullmatch(r"[a-f0-9]{12}", receipt):
          return {"status": "server"}
        if not preset_request:
          try:
            atomic_write(REPORT_SENT_FILE, "1\n")
          except OSError:
            pass
        result_data = {"status": "sent", "receipt": receipt}
        recovery = result.get("recovery_code", "")
        if preset_request and isinstance(recovery, str) and TOKEN_PATTERN.fullmatch(recovery):
          result_data["recovery_code"] = recovery
        if preset_request and result.get("recovery_revoked") is True:
          result_data["recovery_revoked"] = True
        return result_data
      if response.status_code == 429:
        return {"status": "limited"}
      if response.status_code == 403 and device_headers:
        return {"status": "registration"}
      if response.status_code in (401, 403):
        return {"status": "token" if preset_request else "report_auth"}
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
    payload = None if ack is None else json.dumps(ack).encode("utf-8")
    response = request_report(method, url, payload, (3, 6))
    if response is None:
      return {"status": "inactive"}
    with response:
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
  if command in ("collect", "snapshot"):
    message = sys.stdin.buffer.read(4096).decode("utf-8", errors="replace")
    kind = sys.argv[2]
    from selfdrive.c2_route_report import capture_route, valid_selection

    if kind == "snapshot":
      try:
        report = json.loads(tail(SNAPSHOT_FILE, MAX_BODY * 2))
      except ValueError:
        selection = capture_route()
        report = {**collect("process", message), "_route": selection}
      if not valid_selection(report.get("_route")):
        report.pop("_route", None)
    else:
      selection = capture_route()
      report = {**collect(kind, message), "_route": selection}
    if command == "snapshot":
      atomic_write(SNAPSHOT_FILE, json.dumps(report))
    else:
      print(json.dumps(report))
  elif command == "preset":
    print(json.dumps(preset()))
  elif command in ("send", "view"):
    request = json.loads(sys.stdin.buffer.read(MAX_BODY * 2))
    report = request.get("report", {})
    selection = report.pop("_route", None)
    drive_log = command == "send" and request.get("drive_log") is True and report.get("kind") in KINDS
    video = drive_log and request.get("video") is True
    if drive_log:
      from selfdrive.c2_route_report import enqueue, queue_available, valid_selection

      if not valid_selection(selection):
        print(json.dumps({"status": "drive_missing"}))
        return
      if not queue_available():
        print(json.dumps({"status": "drive_queue_full"}))
        return
      marker = "Driving segments: {} | selected UTC epoch {} | video {}".format(
        ", ".join(selection["segments"]), selection["selected_at"], "requested" if video else "off")
      report["log"] = redact(report.get("log", ""), MAX_LOG - len(marker) - 1) + "\n" + marker
    result = transfer(report, request.get("token", ""), view=command == "view")
    if drive_log and result.get("status") == "sent":
      result["drive"] = "waiting" if enqueue(result["receipt"], selection, video) else "failed"
    print(json.dumps(result))
  elif command == "import":
    print(json.dumps(import_preset(sys.argv[2], json.loads(sys.stdin.buffer.read(MAX_BODY)))))
  elif command in ("notices", "ack"):
    ack = json.loads(sys.stdin.buffer.read(1024)) if command == "ack" else None
    print(json.dumps(notices(ack)))
  elif command == "terminal":
    report = collect("build", "")
    print(report["log"] or "No error excerpt was found.")
    if report["log"] and input("Type SEND to send the excerpt to opkr.o-r.kr: ") == "SEND":
      print(json.dumps(transfer(report)))
  else:
    raise SystemExit(2)


if __name__ == "__main__":
  main()
