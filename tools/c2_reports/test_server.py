import base64
from datetime import datetime, timezone
import hashlib
import io
import json
import os
from pathlib import Path
import re
import tempfile
import time
import zipfile

import jwt
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from werkzeug.security import generate_password_hash

from selfdrive.c2_error_report import preset_request_digest, tmux_diagnostics
from tools.c2_reports.server import PREFIX, connect, create_app, sha


# Terminal color and traceback context survive a long burst of routine UI output.
tick = "\x1b[32mcamerad\x1b[0m \x1b[31mmodeld\x1b[0m \x1b[32mcontrolsd ui thermald\x1b[0m"
trace = 'Process modeld:\nTraceback (most recent call last):\n  File "modeld.py", line 44, in main\n    run()\nRuntimeError: model failed'
stopped, blocks, other, _ = tmux_diagnostics(trace + "\n" + (tick + "\nslow frame time: 992.56\n") * 500)
assert stopped == ['[PROCESSES] +camerad -modeld +controlsd +ui +thermald', '[STOPPED] modeld'] and blocks == [trace] and not other
assert not tmux_diagnostics('camerad modeld controlsd ui thermald')[0]


with tempfile.TemporaryDirectory() as data:
  os.environ.update(OPKR_REPORT_DB=str(Path(data) / 'test.db'), OPKR_REPORT_ADMIN='admin',
                    OPKR_REPORT_PASSWORD_HASH=generate_password_hash('local-fixture-password'),
                    OPKR_REPORT_SECRET='local-fixture-session-secret-for-test')
  app = create_app()
  c = app.test_client()
  admin = {'auth': ('admin', 'local-fixture-password'), 'base_url': 'https://opkr.o-r.kr'}
  assert c.get(PREFIX).status_code == 401
  assert '오류 로그 확인' in c.get('/c2').get_data(as_text=True)

  private = rsa.generate_private_key(public_exponent=65537, key_size=2048)
  public = private.public_key().public_bytes(serialization.Encoding.OpenSSH, serialization.PublicFormat.OpenSSH).decode()

  def register(instance, **extra):
    now = int(datetime.now(timezone.utc).timestamp())
    claims = {'aud': 'opkr-c2-registration', 'iat': now, 'exp': now + 90, 'sub': instance, **extra}
    return c.post(PREFIX + '/register', json=dict(public_key=public, proof=jwt.encode(claims, private, algorithm='RS256')))

  first = register('1' * 32)
  first_id = first.json['dongle_id']
  assert first.status_code == 201
  assert register('1' * 32).json['dongle_id'] == first_id
  second_id = register('2' * 32).json['dongle_id']
  assert first_id != second_id
  assert register('1' * 32, aud='other').status_code == 401

  def csrf(path):
    text = c.get(PREFIX + path, **admin).get_data(as_text=True)
    return re.search(r'name="csrf" value="([a-f0-9]+)"', text)[1]

  def code(path, **values):
    result = c.post(PREFIX + path, data={'csrf': csrf(path), **values}, **admin)
    assert result.status_code == 200, result.get_data(as_text=True)
    return re.search(r'<code>([a-f0-9]{24})</code>', result.get_data(as_text=True))[1]

  assert c.post(PREFIX + '/devices', data={'dongle': first_id, 'label': 'A'}, **admin).status_code == 403
  first_code = code('/devices', dongle=first_id, label='첫 기기')
  second_code = code('/devices', dongle=second_id, label='다른 기기')
  first_auth = {'Authorization': 'Bearer ' + first_code, 'X-OPKR-Dongle': first_id}
  second_auth = {'Authorization': 'Bearer ' + second_code, 'X-OPKR-Dongle': second_id}
  error = {'kind': 'process', 'revision': 'abcdef0', 'message': '오류 <script>',
           'log': 'Traceback (most recent call last):\n[STOPPED] modeld\n[PROCESSES] +camerad -modeld +controlsd\npassword=test-value\nerror from 192.168.0.10'}
  assert c.post(PREFIX + '/upload', json=error).status_code == 401
  assert c.post(PREFIX + '/upload', json=error, headers={**first_auth, 'X-OPKR-Dongle': second_id}).status_code == 401
  receipt = c.post(PREFIX + '/upload', json=error, headers=first_auth).json['receipt']
  duplicate = c.post(PREFIX + '/upload', json=error, headers=first_auth)
  assert duplicate.status_code == 200 and duplicate.json['receipt'] == receipt
  for attempt in range(1, 4):
    result = c.post(PREFIX + '/upload', json={**error, 'message': 'Exception ' + str(attempt)}, headers=first_auth)
    assert result.status_code == (429 if attempt == 3 else 201)
  assert c.post(PREFIX + '/upload', json={**error, 'log': 'a' * 30000}, headers=first_auth).status_code == 413

  path = '/report/' + receipt
  detail = c.get(PREFIX + path, **admin).get_data(as_text=True)
  assert 'test-value' not in detail and '192.168.0.10' not in detail and '&lt;script&gt;' in detail
  assert '<strong class="proc-stopped">[STOPPED] modeld</strong>' in detail
  assert '<strong class="proc-running">camerad</strong> <strong class="proc-stopped">modeld</strong> <strong class="proc-running">controlsd</strong>' in detail
  result = c.post(PREFIX + path, data={'csrf': csrf(path), 'action': 'status', 'status': 'resolved', 'reply': '해결 완료'}, **admin)
  assert result.status_code == 303
  notices = c.get(PREFIX + '/notices', headers=first_auth).json['notices']
  assert len(notices) == 1 and notices[0]['id'] == receipt and notices[0]['reply'] == '해결 완료'
  assert c.get(PREFIX + '/notices', headers=second_auth).json == {'notices': []}
  assert c.post(PREFIX + '/notices/' + receipt, json=notices[0], headers=second_auth).status_code == 404
  assert c.post(PREFIX + '/notices/' + receipt, json=notices[0], headers=first_auth).status_code == 200
  assert c.get(PREFIX + '/notices', headers=first_auth).json == {'notices': []}

  def signed_report(method, route, dongle, instance, body=None, sent=None):
    now = int(datetime.now(timezone.utc).timestamp())
    payload = json.dumps(body).encode() if body is not None else None
    claims = {'aud': 'opkr-c2-reports', 'iat': now, 'exp': now + 90, 'sub': instance, 'dongle': dongle,
              'request': preset_request_digest(method, PREFIX + route, payload)}
    headers = {'X-OPKR-Dongle': dongle, 'X-OPKR-Report-Key': base64.b64encode(public.encode()).decode(),
               'X-OPKR-Report-Proof': jwt.encode(claims, private, algorithm='RS256')}
    return c.open(PREFIX + route, method=method, headers=headers,
                  data=payload if sent is None else json.dumps(sent), content_type='application/json')

  third_id = register('3' * 32).json['dongle_id']
  assert signed_report('POST', '/upload', third_id, '2' * 32, error).status_code == 401
  assert signed_report('POST', '/upload', third_id, '3' * 32, error, {**error, 'message': 'tampered'}).status_code == 401
  report = signed_report('POST', '/upload', third_id, '3' * 32, error)
  assert report.status_code == 201 and signed_report('POST', '/upload', third_id, '3' * 32, error).status_code == 200
  third_path = '/report/' + report.json['receipt']
  route_id = '2026-12-10--16-00-00--2'
  log_name = route_id + '/rlog.bz2'
  stream = io.BytesIO()
  with zipfile.ZipFile(stream, 'w') as archive:
    archive.writestr('report.json', json.dumps({'segments': [route_id], 'selected_at': int(time.time()),
                                               'log_mono_ns': 1, 'video_requested': False, 'files': [log_name]}))
    archive.writestr(log_name, b'x' * (25 * 1024))
  drive_zip = stream.getvalue()
  digest = hashlib.sha256(drive_zip).hexdigest()
  drive_route = PREFIX + '/drive-logs/' + report.json['receipt']
  now = int(time.time())
  claims = {'aud': 'opkr-c2-reports', 'iat': now, 'exp': now + 90, 'sub': '3' * 32, 'dongle': third_id,
            'request': preset_request_digest('PUT', drive_route, digest.encode())}
  signed_drive = {'X-OPKR-Dongle': third_id, 'X-OPKR-Report-Key': base64.b64encode(public.encode()).decode(),
                  'X-OPKR-Report-Proof': jwt.encode(claims, private, algorithm='RS256'),
                  'X-OPKR-Archive-SHA256': digest}
  assert c.put(drive_route, data=drive_zip, content_type='application/zip',
               headers={**first_auth, 'X-OPKR-Archive-SHA256': digest}).status_code == 404
  assert c.put(drive_route, data=drive_zip + b'altered', content_type='application/zip', headers=signed_drive).status_code == 422
  assert c.put(drive_route, data=drive_zip, content_type='application/zip', headers=signed_drive).status_code == 201
  assert c.put(drive_route, data=drive_zip, content_type='application/zip', headers=signed_drive).status_code == 200
  assert c.get(PREFIX + third_path + '/drive-log').status_code == 401
  download = c.get(PREFIX + third_path + '/drive-log', **admin)
  assert download.status_code == 200 and download.data == drive_zip and 'attachment' in download.headers['Content-Disposition']
  download.close()
  assert (PREFIX + third_path + '/drive-log') in c.get(PREFIX + third_path, **admin).get_data(as_text=True)
  assert c.post(PREFIX + third_path, data={'csrf': csrf(third_path), 'action': 'status', 'status': 'resolved', 'reply': '확인'}, **admin).status_code == 303
  notice = signed_report('GET', '/notices', third_id, '3' * 32).json['notices'][0]
  assert signed_report('POST', '/notices/' + notice['id'], third_id, '3' * 32, {'notice': notice['notice']}).status_code == 200
  with connect(os.environ['OPKR_REPORT_DB']) as db:
    third = db.execute('SELECT id FROM devices WHERE dongle=?', (third_id,)).fetchone()['id']
  assert c.post(PREFIX + '/devices', data={'csrf': csrf('/devices'), 'block_reports': third}, **admin).status_code == 303
  assert signed_report('POST', '/upload', third_id, '3' * 32, error).status_code == 401
  assert c.post(PREFIX + '/devices', data={'csrf': csrf('/devices'), 'allow_reports': third}, **admin).status_code == 303
  assert signed_report('GET', '/notices', third_id, '3' * 32).status_code == 200

  backup = code('/backup-codes', label='첫 사용자')
  other_backup = code('/backup-codes', label='두 번째 사용자')
  preset_auth = {'Authorization': 'Bearer ' + backup}
  params = {'kind': 'preset', 'revision': 'abcdef0', 'parameters': {'OpkrAutoShutdown': '2'}}
  assert c.put(PREFIX + '/preset', json=params, headers=first_auth).status_code == 401
  assert c.put(PREFIX + '/preset', json={**params, 'parameters': {'GithubSshKeys': '123'}}, headers=preset_auth).status_code == 400
  assert c.put(PREFIX + '/preset', json=params, headers=preset_auth).status_code == 201
  pulled = c.get(PREFIX + '/preset', headers={**preset_auth, 'X-OPKR-Dongle': second_id})
  assert pulled.status_code == 200 and pulled.json['parameters'] == params['parameters']
  assert c.get(PREFIX + '/preset', headers={'Authorization': 'Bearer ' + other_backup}).status_code == 404

  def device_preset(method, dongle, instance, pin, body=None):
    now = int(datetime.now(timezone.utc).timestamp())
    payload = json.dumps(body).encode() if body is not None else None
    claims = {'aud': 'opkr-c2-preset', 'iat': now, 'exp': now + 90, 'sub': instance, 'dongle': dongle,
              'request': preset_request_digest(method, pin, payload)}
    pem = private.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo)
    headers = {'Authorization': 'Bearer ' + pin, 'X-OPKR-Dongle': dongle, 'X-OPKR-Preset-Key': base64.b64encode(pem).decode(),
               'X-OPKR-Preset-Proof': jwt.encode(claims, private, algorithm='RS256')}
    return c.open(PREFIX + '/preset', method=method, headers=headers, data=payload, content_type='application/json')

  assert c.put(PREFIX + '/preset', json=params, headers={'Authorization': 'Bearer 1234', 'X-OPKR-Dongle': first_id}).status_code == 401
  assert device_preset('PUT', first_id, '1' * 32, '123', params).status_code == 401
  assert device_preset('PUT', first_id, '2' * 32, '1234', params).status_code == 403
  assert device_preset('GET', first_id, '1' * 32, '1234').status_code == 404
  created = device_preset('PUT', first_id, '1' * 32, '1234', params)
  assert created.status_code == 201
  recovery = created.json['recovery_code']
  assert re.fullmatch('[a-f0-9]{24}', recovery)
  assert device_preset('PUT', first_id, '1' * 32, '1234', params).json == created.json
  assert device_preset('PUT', first_id, '1' * 32, '9999', params).status_code == 401
  assert device_preset('GET', first_id, '1' * 32, '1234').json['parameters'] == params['parameters']
  assert device_preset('GET', first_id, '1' * 32, '9999').status_code == 401
  assert device_preset('GET', second_id, '2' * 32, '1234').status_code == 404
  second = device_preset('PUT', second_id, '2' * 32, '1234', params)
  assert second.status_code == 201 and second.json['recovery_code'] != recovery
  assert c.get(PREFIX + '/preset', headers={'Authorization': 'Bearer ' + recovery}).json['parameters'] == params['parameters']

  with connect(os.environ['OPKR_REPORT_DB']) as db:
    recovery_id = db.execute('SELECT id FROM backup_codes WHERE digest=?', (sha(recovery),)).fetchone()['id']
  assert c.post(PREFIX + '/backup-codes', data={'csrf': csrf('/backup-codes'), 'revoke': recovery_id}, **admin).status_code == 303
  assert c.get(PREFIX + '/preset', headers={'Authorization': 'Bearer ' + recovery}).status_code == 401
  assert device_preset('GET', first_id, '1' * 32, '1234').json['parameters'] == params['parameters']
  assert device_preset('GET', first_id, '1' * 32, '9999').status_code == 401
  repeated = device_preset('PUT', first_id, '1' * 32, '1234', params)
  assert repeated.json == {'receipt': created.json['receipt'], 'recovery_revoked': True}

  rotated = code('/devices', dongle=first_id, label='첫 기기')
  assert rotated != first_code and c.get(PREFIX + '/notices', headers=first_auth).status_code == 401
  assert c.get(PREFIX + path, **admin).status_code == 200
  assert c.post(PREFIX + path, data={'csrf': csrf(path), 'action': 'delete', 'confirm': 'yes'}, **admin).status_code == 303
  assert c.get(PREFIX + path, **admin).status_code == 404
  assert c.post(PREFIX + third_path, data={'csrf': csrf(third_path), 'action': 'delete', 'confirm': 'yes'}, **admin).status_code == 303
  assert c.get(PREFIX + third_path + '/drive-log', **admin).status_code == 404
  assert not (Path(data) / 'drive-logs' / (report.json['receipt'] + '.zip')).exists()
  print('PASS registration, scoped uploads, rate limiting, redaction, drive archives, private presets, notices and admin controls')
