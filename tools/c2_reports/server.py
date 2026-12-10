"""C2 diagnostic inbox. Run behind the HTTPS reverse proxy, on loopback only."""

import argparse
import base64
from contextlib import contextmanager
import getpass
import hashlib
import hmac
import json
import os
from pathlib import Path
import re
import secrets
import sqlite3
import tempfile
import time
import zipfile

import jwt
from cryptography.exceptions import UnsupportedAlgorithm
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.rsa import RSAPublicKey
from flask import Flask, Response, abort, jsonify, redirect, render_template_string, request, send_file, session, url_for
from werkzeug.security import check_password_hash, generate_password_hash

from selfdrive.c2_error_report import (DONGLE_PATTERN, KINDS, MAX_BODY, MAX_LOG, PARAM_VALUE, PRESET_CODE_PATTERN,
                                       TOKEN_PATTERN, preset_keys, preset_request_digest, redact)
from selfdrive.c2_route_report import FILES, MAX_ARCHIVE, RECEIPT, valid_selection


PREFIX = "/c2/error-logs"
RETENTION = 30 * 86400
DRIVE_STORAGE_LIMIT = 4 * 1024 * 1024 * 1024
STATUSES = {"new": "미확인", "reviewing": "확인 중", "resolved": "처리 완료"}
SCHEMA = """
CREATE TABLE IF NOT EXISTS devices (
  id INTEGER PRIMARY KEY, label TEXT NOT NULL, dongle TEXT NOT NULL UNIQUE, digest TEXT NOT NULL UNIQUE,
  revoked INTEGER NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS reports (
  id TEXT PRIMARY KEY, device INTEGER NOT NULL REFERENCES devices(id), created INTEGER NOT NULL,
  fingerprint TEXT NOT NULL, kind TEXT NOT NULL, revision TEXT NOT NULL,
  message TEXT NOT NULL, log TEXT NOT NULL, status TEXT NOT NULL DEFAULT 'new',
  reply TEXT NOT NULL DEFAULT '', notice TEXT NOT NULL DEFAULT '', read_at INTEGER NOT NULL DEFAULT 0
);
CREATE INDEX IF NOT EXISTS reports_fingerprint ON reports(device, fingerprint, created);
CREATE INDEX IF NOT EXISTS reports_created ON reports(created);
CREATE TABLE IF NOT EXISTS drive_archives (
  report TEXT PRIMARY KEY REFERENCES reports(id) ON DELETE CASCADE,
  digest TEXT NOT NULL,
  size INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS submissions (device INTEGER NOT NULL REFERENCES devices(id), created INTEGER NOT NULL);
CREATE INDEX IF NOT EXISTS submissions_device ON submissions(device, created);
CREATE INDEX IF NOT EXISTS submissions_created ON submissions(created);
CREATE TABLE IF NOT EXISTS registrations (
  fingerprint TEXT PRIMARY KEY, dongle TEXT NOT NULL UNIQUE, created INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS report_blocks (
  device INTEGER PRIMARY KEY REFERENCES devices(id) ON DELETE CASCADE
);
CREATE TABLE IF NOT EXISTS backup_codes (
  id INTEGER PRIMARY KEY, label TEXT NOT NULL, digest TEXT NOT NULL UNIQUE, revoked INTEGER NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS device_preset_codes (
  dongle TEXT PRIMARY KEY REFERENCES registrations(dongle), owner INTEGER NOT NULL UNIQUE REFERENCES backup_codes(id),
  pin_hash TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS presets (
  owner INTEGER PRIMARY KEY REFERENCES backup_codes(id), id TEXT NOT NULL, updated INTEGER NOT NULL, payload TEXT NOT NULL
);
"""


@contextmanager
def connect(path):
  db = sqlite3.connect(path, timeout=5)
  db.row_factory = sqlite3.Row
  try:
    db.execute("PRAGMA foreign_keys = ON")
    with db:
      yield db
  finally:
    db.close()


def initialize(path):
  with connect(path) as db:
    db.execute("PRAGMA journal_mode = WAL")
    db.executescript(SCHEMA)


def purge(db, now):
  db.execute("DELETE FROM reports WHERE created < ?", (now - RETENTION,))
  db.execute("DELETE FROM submissions WHERE created < ?", (now - 86400,))


def valid_drive_archive(path):
  try:
    with zipfile.ZipFile(path) as bundle:
      entries = bundle.infolist()
      names = {member.filename for member in entries}
      if (len(entries) != len(names) or not 2 <= len(entries) <= 1 + 2 * (len(FILES) + 1)
          or any(member.compress_type != zipfile.ZIP_STORED or member.flag_bits & 1 or member.is_dir()
                 for member in entries)
          or "report.json" not in names or bundle.getinfo("report.json").file_size > 4096):
        return False
      manifest = json.loads(bundle.read("report.json"))
      if not (valid_selection(manifest, max_age=RETENTION) and type(manifest.get("video_requested")) is bool
              and isinstance(manifest.get("files"), list) and sorted(manifest["files"]) == sorted(names - {"report.json"})):
        return False
      for segment in manifest["segments"]:
        logs = {segment + "/" + name for name in FILES}
        videos = {segment + "/" + name for name in ("qcamera.ts", "fcamera.hevc", "fcamera.mp4")}
        if segment + "/rlog.bz2" not in names or len(names & videos) > manifest["video_requested"]:
          return False
        names -= logs | videos
      return names == {"report.json"}
  except (OSError, ValueError, TypeError, RuntimeError, zipfile.BadZipFile):
    return False


def clean_drive_archives(db_path, now):
  directory = Path(db_path).parent / "drive-logs"
  with connect(db_path) as db:
    db.execute("BEGIN IMMEDIATE")
    purge(db, now)
    receipts = {row["report"] for row in db.execute("SELECT report FROM drive_archives")}
    for path in directory.glob("*.zip"):
      if RECEIPT.fullmatch(path.stem) and path.stem not in receipts:
        path.unlink(missing_ok=True)
    for path in directory.glob("incoming-*"):
      try:
        if now - path.stat().st_mtime > 3600:
          path.unlink(missing_ok=True)
      except FileNotFoundError:
        pass


def issue_token(db, label, dongle):
  token = secrets.token_hex(12)
  db.execute("INSERT INTO devices(label,dongle,digest) VALUES (?,?,?) "
             "ON CONFLICT(dongle) DO UPDATE SET label=excluded.label,digest=excluded.digest,revoked=0",
             (label, dongle, sha(token)))
  return token


def sha(value):
  return hashlib.sha256(value.encode("utf-8")).hexdigest()


def verify_device_proof(public, proof, audience):
  if not isinstance(public, str) or not isinstance(proof, str) or len(public) > 4096 or len(proof) > 4096:
    raise ValueError("invalid proof")
  load_key = serialization.load_ssh_public_key if public.startswith("ssh-rsa ") else serialization.load_pem_public_key
  key = load_key(public.encode())
  if not isinstance(key, RSAPublicKey) or not 2048 <= key.key_size <= 4096:
    raise ValueError("unexpected key type")
  claims = jwt.decode(proof, key, algorithms=["RS256"], audience=audience, leeway=15,
                      options={"require": ["iat", "exp", "sub"]})
  instance = claims["sub"]
  if (not isinstance(instance, str) or not re.fullmatch(r"[a-f0-9]{32}", instance)
      or type(claims["iat"]) is not int or type(claims["exp"]) is not int
      or not 0 < claims["exp"] - claims["iat"] <= 120):
    raise ValueError("invalid device claims")
  key_bytes = key.public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
  return hashlib.sha256(key_bytes + bytes.fromhex(instance)).hexdigest(), claims


def validate(data):
  if not isinstance(data, dict) or set(data) != {"kind", "revision", "message", "log"}:
    return None
  if not all(isinstance(value, str) for value in data.values()):
    return None
  if data["kind"] not in KINDS or not re.fullmatch(r"(?:[0-9a-f]{7,40})?", data["revision"]):
    return None
  message, log = redact(data["message"], 768), redact(data["log"], MAX_LOG)
  if not (message or log):
    return None
  return {**data, "message": message, "log": log}


def save_report(db, device, data, now):
  receipt_hash = sha(json.dumps(data, sort_keys=True, ensure_ascii=False))
  duplicate = db.execute("SELECT id FROM reports WHERE device=? AND fingerprint=? AND created>=?",
                         (device, receipt_hash, now - 86400)).fetchone()
  if duplicate:
    return duplicate["id"], 200
  hourly, daily = db.execute("SELECT count(CASE WHEN created>=? THEN 1 END), count(*) FROM submissions "
                             "WHERE device=? AND created>=?", (now - 3600, device, now - 86400)).fetchone()
  if hourly >= 3 or daily >= 10:
    return None, 429
  purge(db, now)
  if db.execute("SELECT count(*) FROM reports").fetchone()[0] >= 5000:
    return None, 503
  receipt = secrets.token_hex(6)
  db.execute("INSERT INTO reports(id,device,created,fingerprint,kind,revision,message,log) VALUES (?,?,?,?,?,?,?,?)",
             (receipt, device, now, receipt_hash, data["kind"], data["revision"], data["message"], data["log"]))
  db.execute("INSERT INTO submissions(device,created) VALUES (?,?)", (device, now))
  return receipt, 201


LAYOUT = """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>C2 오류 로그 | OPKR</title>
<style>
:root{color-scheme:light dark;font:16px system-ui,sans-serif}body{margin:2rem auto;padding:0 1rem;max-width:65rem}
nav,form{display:flex;flex-wrap:wrap;gap:.65rem;align-items:center}a{color:LinkText}h1{font-size:1.75rem}
button,input,select{font:inherit;padding:.5rem}table{width:100%;border-collapse:collapse;margin:1rem 0}
td,th{text-align:left;padding:.6rem 0;border-bottom:1px solid GrayText;overflow-wrap:anywhere}pre{white-space:pre-wrap;overflow-wrap:anywhere}
article{border:1px solid GrayText;border-radius:.5rem;padding:1rem;margin:1rem 0}code{overflow-wrap:anywhere}
.menu{display:grid;grid-template-columns:repeat(auto-fit,minmax(14rem,1fr));gap:1rem;margin:1.5rem 0}
.menu a{display:block;border:1px solid GrayText;border-radius:.6rem;padding:1.25rem;text-decoration:none}
.menu a:hover,.menu a:focus-visible{outline:2px solid LinkText}
.proc-stopped{color:#b42318}.proc-running{color:#146c36}
@media (prefers-color-scheme:dark){.proc-stopped{color:#ff8787}.proc-running{color:#83e6a0}}
</style>
<nav><a href="/c2">C2 홈</a><a href="{{url_for('index')}}">오류 로그</a><a href="{{url_for('devices')}}">기기 전송 관리</a>
<a href="{{url_for('backup_codes')}}">프리셋 식별 코드</a></nav>
<main>{% block content %}{% endblock %}</main></html>"""

PORTAL = """<h1>OPKR C2</h1>
<div class="menu">
<a href="/apk/"><strong>앱 다운로드</strong><p>OPKR에서 제공하는 Android 앱을 확인합니다.</p></a>
<a href="{{url_for('index')}}"><strong>오류 로그 확인</strong><p>기기별 보고서를 확인하고 처리 결과를 보냅니다.</p></a>
<a href="{{url_for('devices')}}"><strong>기기 관리</strong><p>Dongle ID로 기기를 찾아 로그 전송 권한을 관리합니다.</p></a>
<a href="{{url_for('backup_codes')}}"><strong>프리셋 식별 코드</strong><p>C2를 바꿔도 사용할 수 있는 설정 백업 코드를 발급합니다.</p></a>
</div>"""

LIST = """<h1>오류 로그</h1>
<form method="get"><label>상태 <select name="status"><option value="">전체</option>
{% for key,label in statuses.items() %}<option value="{{key}}" {% if key == status %}selected{% endif %}>{{label}}</option>{% endfor %}
</select></label><label>Dongle ID <input name="dongle" value="{{dongle}}"></label><button>조회</button></form>
{% if rows %}<table><thead><tr><th>접수 번호</th><th>접수 시각 (UTC)</th><th>기기</th><th>종류</th><th>상태</th></tr></thead><tbody>
{% for row in rows %}<tr><td><a href="{{url_for('detail', receipt=row.id)}}">{{row.id}}</a></td><td>{{row.created|utc}}</td>
<td>{{row.label}}<br><small>{{row.dongle}}</small></td><td>{{kinds[row.kind]}}</td><td>{{statuses[row.status]}}</td></tr>{% endfor %}</tbody></table>
{% else %}<p>접수된 보고서가 없습니다.</p>{% endif %}
<nav>{% if page > 1 %}<a href="{{url_for('index',status=status,dongle=dongle,page=page-1)}}">이전</a>{% endif %}
{% if more %}<a href="{{url_for('index',status=status,dongle=dongle,page=page+1)}}">다음</a>{% endif %}</nav>"""

DETAIL = """<h1>오류 보고서 {{row.id}}</h1>
<p>{{row.label}} · {{row.dongle}} · {{kinds[row.kind]}} · {{row.created|utc}} UTC · {{row.revision or '버전 정보 없음'}}</p>
{% for title, value in [('오류 메시지', row.message), ('진단 로그', row.log)] %}
{% if value %}<article><h2>{{title}}</h2><pre>{% for line in value.splitlines() %}{% if line.startswith('[PROCESSES] ') %}{% for word in line.split()[1:] %}{% if word.startswith('+') %}<strong class="proc-running">{{word[1:]}}</strong>{% elif word.startswith('-') %}<strong class="proc-stopped">{{word[1:]}}</strong>{% endif %}{{' ' if not loop.last else ''}}{% endfor %}{% elif line.startswith('[STOPPED]') or 'Traceback (most recent call last):' in line %}<strong class="proc-stopped">{{line}}</strong>{% elif line.startswith('[RUNNING]') %}<strong class="proc-running">{{line}}</strong>{% else %}{{line}}{% endif %}{{'\n' if not loop.last else ''}}{% endfor %}</pre></article>{% endif %}
{% endfor %}
{% if drive %}
<p><a href="{{url_for('download_drive',receipt=row.id)}}">주행로그 다운로드</a> · {{'%0.1f'|format(drive.size / 1048576)}} MiB</p>
{% endif %}
<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<label>상태 <select name="status">{% for key,label in statuses.items() %}
<option value="{{key}}" {% if key == row.status %}selected{% endif %}>{{label}}</option>{% endfor %}</select></label>
<label>사용자에게 보낼 답변 <textarea name="reply" maxlength="700" rows="4">{{row.reply}}</textarea></label>
<button name="action" value="status">저장</button></form>
<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<label><input type="checkbox" name="confirm" value="yes" required> 이 보고서를 삭제합니다</label>
<button name="action" value="delete">삭제</button></form>"""

DEVICES = """<h1>기기 전송 관리</h1>
<p>등록된 C2는 기기 인증으로 로그를 전송합니다. 아래 코드는 이전 빌드용입니다.</p>
{% if token %}<article><strong>발급 코드</strong> <code>{{token}}</code><p>이 화면에서 한 번만 표시합니다.</p></article>{% endif %}
<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<label>기기 별칭 <input name="label" maxlength="40" required></label>
<label>등록된 Dongle ID <input name="dongle" maxlength="64" required></label><button>코드 발급·재발급</button></form>
{% if rows %}<table><thead><tr><th>기기 별칭</th><th>Dongle ID</th><th>코드 상태</th><th>관리</th></tr></thead><tbody>
{% for row in rows %}<tr><td>{{row.label}}</td><td>{{row.dongle}}</td><td>{{'폐기됨' if row.revoked else '활성'}}</td><td>
{% if not row.revoked %}<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<button name="revoke" value="{{row.id}}">코드 폐기</button></form>{% endif %}
<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
{% if row.blocked %}<button name="allow_reports" value="{{row.id}}">전송 차단 해제</button>
{% else %}<button name="block_reports" value="{{row.id}}">기기 전송 차단</button>{% endif %}</form>
</td></tr>{% endfor %}</tbody></table>{% endif %}"""

BACKUPS = """<h1>프리셋 식별 코드</h1>
{% if token %}<article><strong>발급 코드</strong> <code>{{token}}</code><p>이 화면에서 한 번만 표시합니다.</p></article>{% endif %}
<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<label>사용자 별칭 <input name="label" maxlength="40" required></label><button>코드 발급</button></form>
{% if rows %}<table><thead><tr><th>사용자 별칭</th><th>상태</th><th>관리</th></tr></thead><tbody>
{% for row in rows %}<tr><td>{{row.label}}</td><td>{{'폐기됨' if row.revoked else '활성'}}</td><td>
{% if not row.revoked %}<form method="post"><input type="hidden" name="csrf" value="{{csrf}}">
<button name="revoke" value="{{row.id}}">코드 폐기</button></form>{% endif %}</td></tr>{% endfor %}</tbody></table>{% endif %}"""


def create_app():
  db_path = os.environ.get("OPKR_REPORT_DB", "/var/lib/opkr-c2-reports/reports.db")
  initialize(db_path)
  drive_directory = Path(db_path).resolve().parent / "drive-logs"
  drive_directory.mkdir(mode=0o700, exist_ok=True)
  allowed_presets = preset_keys()
  admin_user = os.environ.get("OPKR_REPORT_ADMIN", "report-admin")
  password_hash = os.environ["OPKR_REPORT_PASSWORD_HASH"]
  app = Flask(__name__)
  app.config.update(SECRET_KEY=os.environ["OPKR_REPORT_SECRET"], MAX_CONTENT_LENGTH=MAX_BODY,
                    SESSION_COOKIE_SECURE=True, SESSION_COOKIE_HTTPONLY=True, SESSION_COOKIE_SAMESITE="Strict",
                    SESSION_COOKIE_PATH=PREFIX, SESSION_COOKIE_NAME="opkr_c2_reports")
  app.add_template_filter(lambda value: time.strftime("%Y-%m-%d %H:%M", time.gmtime(value)), "utc")

  @app.after_request
  def secure_headers(response):
    response.headers.update({"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff",
                             "Referrer-Policy": "no-referrer",
                             "Content-Security-Policy": "default-src 'none'; style-src 'unsafe-inline'; "
                                                        "form-action 'self'; frame-ancestors 'none'; base-uri 'none'"})
    return response

  @app.before_request
  def authenticate_admin():
    if request.endpoint not in {"index", "detail", "download_drive", "devices", "backup_codes"}:
      return None
    auth = request.authorization
    if not (auth and auth.type == "basic" and hmac.compare_digest((auth.username or "").encode(), admin_user.encode())
            and len(auth.password or "") <= 256 and check_password_hash(password_hash, auth.password or "")):
      return Response("관리자 인증이 필요합니다.", 401, {"WWW-Authenticate": 'Basic realm="OPKR C2 reports"'})
    if request.method == "POST":
      csrf = session.get("csrf", "")
      supplied = request.form.get("csrf", "")
      if not csrf or not hmac.compare_digest(csrf.encode(), supplied.encode()):
        abort(403)

  def page(template, **values):
    if "csrf" not in session:
      session["csrf"] = secrets.token_hex(24)
    return render_template_string(LAYOUT.replace("{% block content %}{% endblock %}", template),
                                  csrf=session["csrf"], statuses=STATUSES,
                                  kinds={"controls": "사용 불가", "process": "프로세스 오류", "build": "빌드·tmux"}, **values)

  def bearer():
    scheme, _, token = request.headers.get("Authorization", "").partition(" ")
    return token if scheme == "Bearer" and TOKEN_PATTERN.fullmatch(token) else ""

  def device_key(db, signed_payload=None):
    dongle = request.headers.get("X-OPKR-Dongle", "")
    proof = request.headers.get("X-OPKR-Report-Proof")
    if proof is not None:
      try:
        public = request.headers.get("X-OPKR-Report-Key", "")
        if len(public) > 5500:
          return None
        public = base64.b64decode(public, validate=True).decode("utf-8")
        fingerprint, claims = verify_device_proof(public, proof, "opkr-c2-reports")
      except (ValueError, TypeError, UnsupportedAlgorithm, jwt.InvalidTokenError):
        return None
      if (claims.get("dongle") != dongle or
          claims.get("request") != preset_request_digest(
            request.method, request.path, request.get_data() if signed_payload is None else signed_payload)):
        return None
      return db.execute("SELECT devices.id FROM devices JOIN registrations USING(dongle) "
                        "LEFT JOIN report_blocks ON report_blocks.device=devices.id "
                        "WHERE registrations.fingerprint=? AND dongle=? AND report_blocks.device IS NULL",
                        (fingerprint, dongle)).fetchone()
    token = bearer()
    if not token:
      return None
    return db.execute("SELECT devices.id FROM devices LEFT JOIN report_blocks ON report_blocks.device=devices.id "
                      "WHERE digest=? AND dongle=? AND revoked=0 AND report_blocks.device IS NULL",
                      (sha(token), dongle)).fetchone()

  @app.get("/c2")
  @app.get("/c2/")
  def portal():
    return render_template_string(LAYOUT.replace("{% block content %}{% endblock %}", PORTAL))

  @app.post(PREFIX + "/upload")
  def upload():
    if not bearer() and request.headers.get("X-OPKR-Report-Proof") is None:
      return jsonify(error="invalid code"), 401
    if request.mimetype != "application/json" or request.headers.get("Content-Encoding"):
      return jsonify(error="expected JSON"), 415
    data = validate(request.get_json(silent=True))
    if not data:
      return jsonify(error="invalid report"), 400
    with connect(db_path) as db:
      db.execute("BEGIN IMMEDIATE")
      key = device_key(db)
      if key is None:
        return jsonify(error="invalid code"), 401
      receipt, status = save_report(db, key["id"], data, int(time.time()))
    if status == 429:
      return jsonify(error="report limit"), 429, {"Retry-After": "3600"}
    return (jsonify(receipt=receipt) if receipt else jsonify(error="inbox full")), status

  @app.put(PREFIX + "/drive-logs/<receipt>")
  def upload_drive(receipt):
    if not RECEIPT.fullmatch(receipt):
      abort(404)
    if request.mimetype != "application/zip" or request.headers.get("Content-Encoding"):
      return jsonify(error="expected ZIP"), 415
    size = request.content_length
    if size is None:
      return jsonify(error="expected content length"), 411
    if not 0 < size <= MAX_ARCHIVE:
      return jsonify(error="archive size limit"), 413
    digest = request.headers.get("X-OPKR-Archive-SHA256", "")
    if not re.fullmatch(r"[a-f0-9]{64}", digest):
      return jsonify(error="expected archive digest"), 400

    def attachment_owner(db):
      device = device_key(db, signed_payload=digest.encode("ascii"))
      if device is None:
        return 401
      report = db.execute("SELECT device FROM reports WHERE id=? AND created>=?",
                          (receipt, int(time.time()) - RETENTION)).fetchone()
      return 200 if report is not None and report["device"] == device["id"] else 404

    with connect(db_path) as db:
      owner = attachment_owner(db)
      if owner != 200:
        return jsonify(error="report unavailable"), owner

    # The reverse proxy streams this endpoint. Keep the body and its verification off the DB transaction.
    request.max_content_length = MAX_ARCHIVE
    with tempfile.NamedTemporaryFile(prefix="incoming-", dir=drive_directory, delete=False) as incoming:
      path = Path(incoming.name)
      try:
        actual = hashlib.sha256()
        remaining = size
        while remaining:
          chunk = request.stream.read(min(remaining, 256 * 1024))
          if not chunk:
            return jsonify(error="incomplete archive"), 400
          incoming.write(chunk)
          actual.update(chunk)
          remaining -= len(chunk)
        incoming.flush()
        if not hmac.compare_digest(actual.hexdigest(), digest) or not valid_drive_archive(path):
          return jsonify(error="invalid archive"), 422
        os.fsync(incoming.fileno())
        incoming.close()
        with connect(db_path) as db:
          db.execute("BEGIN IMMEDIATE")
          # Recheck report ownership after the transfer without revalidating the now possibly expired signature.
          if not db.execute("SELECT 1 FROM reports JOIN devices ON devices.id=reports.device "
                            "LEFT JOIN report_blocks ON report_blocks.device=devices.id "
                            "WHERE reports.id=? AND reports.created>=? AND report_blocks.device IS NULL",
                            (receipt, int(time.time()) - RETENTION)).fetchone():
            return jsonify(error="report unavailable"), 404
          saved = db.execute("SELECT digest FROM drive_archives WHERE report=?", (receipt,)).fetchone()
          if saved:
            return (jsonify(receipt=receipt), 200) if saved["digest"] == digest else (jsonify(error="already attached"), 409)
          stored = db.execute("SELECT coalesce(sum(size), 0) FROM drive_archives").fetchone()[0]
          if stored + size > DRIVE_STORAGE_LIMIT:
            return jsonify(error="archive storage full"), 503
          path.replace(drive_directory / (receipt + ".zip"))
          db.execute("INSERT INTO drive_archives VALUES (?,?,?)", (receipt, digest, size))
        return jsonify(receipt=receipt), 201
      finally:
        incoming.close()
        path.unlink(missing_ok=True)

  @app.route(PREFIX + "/preset", methods=["GET", "PUT"])
  def preset():
    writing = request.method == "PUT"
    proof = request.headers.get("X-OPKR-Preset-Proof")
    recovery = ""
    if proof is not None:
      scheme, _, token = request.headers.get("Authorization", "").partition(" ")
      if scheme != "Bearer" or not PRESET_CODE_PATTERN.fullmatch(token):
        return jsonify(error="invalid code"), 401
      try:
        public = request.headers.get("X-OPKR-Preset-Key", "")
        if len(public) > 5500:
          raise ValueError("invalid device key")
        public = base64.b64decode(public, validate=True).decode("utf-8")
        fingerprint, claims = verify_device_proof(public, proof, "opkr-c2-preset")
      except (ValueError, TypeError, UnsupportedAlgorithm, jwt.InvalidTokenError):
        return jsonify(error="invalid device proof"), 403
      dongle = request.headers.get("X-OPKR-Dongle", "")
      if (claims.get("dongle") != dongle or not DONGLE_PATTERN.fullmatch(dongle) or
          claims.get("request") != preset_request_digest(request.method, token, request.get_data())):
        return jsonify(error="invalid device proof"), 403
      # Recover the same portable code even if the original save response was lost.
      recovery = hmac.new(bytes.fromhex(claims["sub"]), b"opkr-c2-preset-recovery:" + dongle.encode(), "sha256").hexdigest()[:24]
    else:
      token = bearer()
      if not token:
        return jsonify(error="invalid code"), 401

    if writing:
      if request.mimetype != "application/json" or request.headers.get("Content-Encoding"):
        return jsonify(error="expected JSON"), 415
      data = request.get_json(silent=True)
      if not isinstance(data, dict) or set(data) != {"kind", "revision", "parameters"} or data["kind"] != "preset":
        return jsonify(error="invalid preset"), 400
      revision, params = data["revision"], data["parameters"]
      if (not isinstance(revision, str) or not re.fullmatch(r"(?:[0-9a-f]{7,40})?", revision)
          or not isinstance(params, dict) or not params or not params.keys() <= allowed_presets
          or not all(isinstance(value, str) and PARAM_VALUE.fullmatch(value) for value in params.values())):
        return jsonify(error="invalid preset"), 400
      payload = json.dumps(data, sort_keys=True)

    with connect(db_path) as db:
      if writing:
        db.execute("BEGIN IMMEDIATE")
      if proof is not None:
        registration = db.execute("SELECT 1 FROM registrations WHERE fingerprint=? AND dongle=?",
                                  (fingerprint, dongle)).fetchone()
        if registration is None:
          return jsonify(error="unregistered device"), 403
        key = db.execute("SELECT owner, pin_hash, revoked FROM device_preset_codes "
                         "JOIN backup_codes ON backup_codes.id=device_preset_codes.owner WHERE dongle=?", (dongle,)).fetchone()
        if key is None:
          if not writing:
            return jsonify(error="no saved preset"), 404
          owner = db.execute("INSERT INTO backup_codes(label,digest) VALUES (?,?)",
                             ("C2 " + dongle, sha(recovery))).lastrowid
          db.execute("INSERT INTO device_preset_codes VALUES (?,?,?)", (dongle, owner, generate_password_hash(token)))
        else:
          if not check_password_hash(key["pin_hash"], token):
            return jsonify(error="invalid code"), 401
          if key["revoked"]:
            recovery = ""
          owner = key["owner"]
      else:
        key = db.execute("SELECT id FROM backup_codes WHERE digest=? AND revoked=0", (sha(token),)).fetchone()
        if key is None:
          return jsonify(error="invalid code"), 401
        owner = key["id"]

      saved = db.execute("SELECT id, updated, payload FROM presets WHERE owner=?", (owner,)).fetchone()
      if not writing:
        if saved is None:
          return jsonify(error="no saved preset"), 404
        return jsonify(**json.loads(saved["payload"]), updated=saved["updated"])
      result = {}
      if recovery:
        result["recovery_code"] = recovery
      elif proof is not None:
        result["recovery_revoked"] = True
      now = int(time.time())
      if saved is not None:
        if saved["payload"] == payload:
          return jsonify(receipt=saved["id"], **result), 200
        if now - saved["updated"] < 60:
          return jsonify(error="backup limit"), 429, {"Retry-After": "60"}
      receipt = secrets.token_hex(6)
      db.execute("INSERT INTO presets(owner,id,updated,payload) VALUES (?,?,?,?) "
                 "ON CONFLICT(owner) DO UPDATE SET id=excluded.id,updated=excluded.updated,payload=excluded.payload",
                 (owner, receipt, now, payload))
      return jsonify(receipt=receipt, **result), 201

  @app.post(PREFIX + "/register")
  def register_device():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or set(data) != {"public_key", "proof"}:
      return jsonify(error="invalid registration"), 400
    public, proof = data["public_key"], data["proof"]
    if not isinstance(public, str) or not isinstance(proof, str) or len(public) > 4096 or len(proof) > 4096:
      return jsonify(error="invalid registration"), 400
    try:
      fingerprint, _ = verify_device_proof(public, proof, "opkr-c2-registration")
    except (ValueError, TypeError, UnsupportedAlgorithm, jwt.InvalidTokenError):
      return jsonify(error="invalid registration proof"), 401
    now = int(time.time())
    with connect(db_path) as db:
      db.execute("BEGIN IMMEDIATE")
      found = db.execute("SELECT dongle FROM registrations WHERE fingerprint=?", (fingerprint,)).fetchone()
      if found:
        return jsonify(dongle_id=found["dongle"])
      if db.execute("SELECT count(*) FROM registrations WHERE created>=?", (now - 86400,)).fetchone()[0] >= 200:
        return jsonify(error="registration limit"), 429
      if db.execute("SELECT count(*) FROM registrations").fetchone()[0] >= 20000:
        return jsonify(error="registration capacity"), 503
      dongle = secrets.token_hex(8)
      db.execute("INSERT INTO registrations VALUES (?,?,?)", (fingerprint, dongle, now))
      db.execute("INSERT INTO devices(label,dongle,digest,revoked) VALUES (?,?,?,1)",
                 ("새 기기", dongle, sha(secrets.token_hex(32))))
    return jsonify(dongle_id=dongle), 201

  @app.get(PREFIX + "/notices")
  def notices():
    with connect(db_path) as db:
      key = device_key(db)
      if key is None:
        return jsonify(error="invalid code"), 401
      rows = db.execute("SELECT id,notice,reply FROM reports WHERE device=? AND created>=? "
                        "AND status='resolved' AND notice<>'' AND read_at=0 ORDER BY created LIMIT 3",
                        (key["id"], int(time.time()) - RETENTION)).fetchall()
    return jsonify(notices=[dict(row) for row in rows])

  @app.post(PREFIX + "/notices/<receipt>")
  def acknowledge(receipt):
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or not isinstance(data.get("notice"), str):
      return jsonify(error="invalid notice"), 400
    if not re.fullmatch(r"[a-f0-9]{16}", data["notice"]):
      return jsonify(error="invalid notice"), 400
    with connect(db_path) as db:
      db.execute("BEGIN IMMEDIATE")
      key = device_key(db)
      if key is None:
        return jsonify(error="invalid code"), 401
      updated = db.execute("UPDATE reports SET read_at=? WHERE id=? AND device=? AND notice=? AND status='resolved'",
                           (int(time.time()), receipt, key["id"], data["notice"]))
      if updated.rowcount != 1:
        return jsonify(error="notice not found"), 404
    return jsonify(acknowledged=True)

  @app.get(PREFIX)
  def index():
    status = request.args.get("status", "")
    dongle = request.args.get("dongle", "")[:64]
    number = min(201, max(1, request.args.get("page", 1, type=int)))
    with connect(db_path) as db:
      rows = db.execute("SELECT reports.*, devices.label, devices.dongle FROM reports JOIN devices ON devices.id=reports.device "
                        "WHERE created>=? AND (?='' OR status=?) AND (?='' OR devices.dongle=?) "
                        "ORDER BY created DESC, reports.id DESC LIMIT 26 OFFSET ?",
                        (int(time.time()) - RETENTION, status, status, dongle, dongle, (number - 1) * 25)).fetchall()
    return page(LIST, rows=rows[:25], page=number, status=status, dongle=dongle, more=len(rows) > 25)

  @app.route(PREFIX + "/report/<receipt>", methods=["GET", "POST"])
  def detail(receipt):
    with connect(db_path) as db:
      if request.method == "POST":
        db.execute("BEGIN IMMEDIATE")
      row = db.execute("SELECT reports.*, devices.label, devices.dongle FROM reports JOIN devices ON devices.id=reports.device "
                       "WHERE reports.id=? AND created>=?", (receipt, int(time.time()) - RETENTION)).fetchone()
      if row is None:
        abort(404)
      if request.method == "POST":
        action, status = request.form.get("action"), request.form.get("status")
        if action == "delete" and request.form.get("confirm") == "yes":
          db.execute("DELETE FROM reports WHERE id=?", (receipt,))
          db.commit()
          (drive_directory / (receipt + ".zip")).unlink(missing_ok=True)
          return redirect(url_for("index"), 303)
        if action != "status" or status not in STATUSES:
          abort(400)
        reply = redact(request.form.get("reply", "")[:700], 2800)
        notice, read_at = row["notice"], row["read_at"]
        if status == "resolved" and reply and (row["status"] != "resolved" or reply != row["reply"]):
          notice, read_at = secrets.token_hex(8), 0
        if status != "resolved" or not reply:
          notice, read_at = "", 0
        db.execute("UPDATE reports SET status=?, reply=?, notice=?, read_at=? WHERE id=?",
                   (status, reply, notice, read_at, receipt))
        return redirect(url_for("detail", receipt=receipt), 303)
      drive = db.execute("SELECT size FROM drive_archives WHERE report=?", (receipt,)).fetchone()
    return page(DETAIL, row=row, drive=drive)

  @app.get(PREFIX + "/report/<receipt>/drive-log")
  def download_drive(receipt):
    if not RECEIPT.fullmatch(receipt):
      abort(404)
    with connect(db_path) as db:
      if not db.execute("SELECT 1 FROM drive_archives JOIN reports ON reports.id=drive_archives.report "
                        "WHERE report=? AND created>=?", (receipt, int(time.time()) - RETENTION)).fetchone():
        abort(404)
    try:
      return send_file(drive_directory / (receipt + ".zip"), as_attachment=True,
                       download_name="C2-" + receipt + ".zip", mimetype="application/zip")
    except FileNotFoundError:
      abort(404)

  @app.route(PREFIX + "/devices", methods=["GET", "POST"])
  def devices():
    token = None
    with connect(db_path) as db:
      if request.method == "POST":
        if "revoke" in request.form:
          db.execute("UPDATE devices SET revoked=1 WHERE id=?", (request.form.get("revoke", type=int),))
          return redirect(url_for("devices"), 303)
        if "block_reports" in request.form:
          db.execute("INSERT OR IGNORE INTO report_blocks(device) SELECT id FROM devices WHERE id=?",
                     (request.form.get("block_reports", type=int),))
          return redirect(url_for("devices"), 303)
        if "allow_reports" in request.form:
          db.execute("DELETE FROM report_blocks WHERE device=?", (request.form.get("allow_reports", type=int),))
          return redirect(url_for("devices"), 303)
        label = request.form.get("label", "").strip()
        dongle = request.form.get("dongle", "").strip()
        if (not label or len(label) > 40 or not DONGLE_PATTERN.fullmatch(dongle)
            or dongle.lower() in ("maintenance", "unregistered", "unknown")):
          abort(400)
        token = issue_token(db, label, dongle)
      rows = db.execute("SELECT id,label,dongle,revoked,report_blocks.device IS NOT NULL AS blocked "
                        "FROM devices LEFT JOIN report_blocks ON report_blocks.device=devices.id ORDER BY id DESC").fetchall()
    return page(DEVICES, rows=rows, token=token)

  @app.route(PREFIX + "/backup-codes", methods=["GET", "POST"])
  def backup_codes():
    token = None
    with connect(db_path) as db:
      if request.method == "POST":
        if "revoke" in request.form:
          db.execute("UPDATE backup_codes SET revoked=1 WHERE id=?", (request.form.get("revoke", type=int),))
          return redirect(url_for("backup_codes"), 303)
        label = request.form.get("label", "").strip()
        if not label or len(label) > 40:
          abort(400)
        token = secrets.token_hex(12)
        db.execute("INSERT INTO backup_codes(label,digest) VALUES (?,?)", (label, sha(token)))
      rows = db.execute("SELECT id,label,revoked FROM backup_codes ORDER BY id DESC").fetchall()
    return page(BACKUPS, rows=rows, token=token)

  return app


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("action", choices=("password-hash", "purge"))
  args = parser.parse_args()
  if args.action == "password-hash":
    password = getpass.getpass("Admin password: ")
    if len(password) < 14 or password != getpass.getpass("Repeat password: "):
      raise SystemExit("Use matching passwords of at least 14 characters.")
    print(generate_password_hash(password))
  else:
    db_path = os.environ.get("OPKR_REPORT_DB", "/var/lib/opkr-c2-reports/reports.db")
    initialize(db_path)
    clean_drive_archives(db_path, int(time.time()))


if __name__ == "__main__":
  main()
