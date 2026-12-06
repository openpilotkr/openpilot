# C2 오류 로그와 서버 프리셋

## 사용 흐름

- `장치` 메뉴에서 미등록 C2는 **기기 등록**을 누릅니다. OPKR C2 등록 API는 기기의 RSA 서명과 `/persist` 등록 식별자를 검증해 첫 요청에 Dongle ID를 발급하며, 같은 조합에는 같은 ID를 돌려줍니다. 기존에 발급된 ID는 유지됩니다.
- 관리자는 `/c2/error-logs/devices`에서 기기별 로그 전송을 차단하거나 해제할 수 있습니다. 이전 빌드용 전송 코드도 관리할 수 있습니다.
- 온로드와 오프로드에서 오픈파일럿 제어가 해제되어 있으면 **오류 메시지 확인**으로 진단 내용과 보낼 로그를 확인할 수 있습니다. 감지한 가장 최근 오류의 tmux와 기기 오류 로그 발췌본을 로컬에 하나 보관합니다. 나중에 **소프트웨어 → 오류 메시지 확인**에서 같은 발췌본을 볼 수 있습니다. 등록된 C2에서는 **오류 로그 전송** 버튼을 누르면 기기 서명으로 인증합니다. Qt가 실행되지 않는 경우 `python3 /data/openpilot/selfdrive/c2_error_report.py terminal`로 tmux 오류 일부를 읽고 `SEND`를 입력해 전송할 수 있습니다.
- 관리자는 보고서를 Dongle ID와 상태로 조회하고 확인 중 또는 처리 완료로 변경하거나 삭제합니다. 처리 완료 상태에 답변을 남기면 해당 C2가 다음 부팅 후 오프로드에서 답변을 읽고 표시합니다.
- 등록된 C2에서 처음 저장할 때 영문·숫자·`-`·`_`로 4~64자의 사용자 코드를 정합니다. 동일한 C2에서는 해당 코드를 사용합니다. 새 C2에서도 가져올 수 있도록 저장 화면의 24자 복구 코드를 따로 보관합니다. 기존 관리자 발급 코드도 계속 사용할 수 있습니다. 사용자의 복구 코드를 폐기해도 등록된 C2와 사용자 코드로 백업을 열 수 있습니다. 최신 백업 1개를 기기 또는 기존 발급 코드별로 보관합니다. C2에서 **서버에 사용자 설정 저장**, **서버에 저장된 사용자 설정 보기**, **서버에서 설정 가져오기**를 선택할 수 있습니다. 가져온 데이터는 확인 후 로컬 프리셋 1 또는 2에 저장하며, 적용은 기존 프리셋 불러오기 버튼으로 합니다.

## 서버 배포

서비스는 Python 3.10 이상에서 실행합니다. 앱 루트 `/opt/opkr-c2-reports`에 `tools/c2_reports`, `selfdrive/c2_error_report.py`, `selfdrive/assets/addon/script/param_init_value`를 같은 경로 구조로 배치합니다. 서비스 계정 `opkr-c2-reports`를 셸 로그인 없이 만들고, 루트 소유의 앱 경로에 가상 환경을 만든 뒤 `tools/c2_reports/requirements.txt`를 설치합니다.

`/etc/opkr-c2-reports/service.env`를 루트 전용으로 만들고 다음 값을 설정합니다.

- `OPKR_REPORT_ADMIN`은 웹 관리자 이름입니다. 기본값은 `report-admin`입니다.
- `OPKR_REPORT_PASSWORD_HASH`는 `/opt/opkr-c2-reports/.venv/bin/python -m tools.c2_reports.server password-hash`로 생성합니다. 명령은 앱 루트에서 실행합니다.
- `OPKR_REPORT_SECRET`은 `python3 -c 'import secrets; print(secrets.token_hex(32))'`로 생성한 세션 키입니다.

`opkr-c2-reports.service`, `opkr-c2-reports-purge.service`, `opkr-c2-reports-purge.timer`를 시스템 서비스로 설치합니다. HTTP 설정에는 `nginx-zone.conf`, 기존 HTTPS 가상 호스트에는 `nginx-location.conf`를 포함합니다. `nginx -t` 통과 후에만 다시 불러옵니다. `/c2`는 기존 `/apk/` 다운로드와 오류 로그, 기기 관리, 프리셋 식별 코드 메뉴를 엽니다. HTTP에서 HTTPS 전환은 기존 가상 호스트 설정을 사용합니다. 비밀번호나 코드는 URL에 넣지 않습니다.

웹 관리자 로그인을 변경하려면 `opkr-c2-admin`을 루트 소유로 `/usr/local/sbin/opkr-c2-admin`에 설치하고, 서버 SSH 터미널에서 `sudo opkr-c2-admin`을 실행합니다. 새 로그인을 확인하면 초기 비밀번호 파일을 정리합니다. 확인에 실패하면 이전 설정으로 복구합니다.

Gunicorn은 루프백에서만 수신합니다. SQLite는 `/var/lib/opkr-c2-reports`에 저장됩니다. 로그는 SHA-256으로 중복 확인하며, 기기별 시간당 3건·하루 10건, 요청 본문 24 KiB, 저장중인 보고서 5,000건으로 제한합니다. 30일 지난 보고서는 매일 삭제합니다. 운영 백업이 필요하면 이 디렉터리는 접근을 제한하고 동일한 보존 기간으로 관리합니다.
