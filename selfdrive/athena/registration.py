#!/usr/bin/env python3
import time
import json
import os
import re
import secrets
import jwt
import requests
from pathlib import Path

from datetime import datetime, timedelta
from common.api import api_get
from common.params import Params
from common.spinner import Spinner
from common.basedir import PERSIST
from selfdrive.controls.lib.alertmanager import set_offroad_alert
from selfdrive.hardware import EON, HARDWARE
from selfdrive.swaglog import cloudlog


UNREGISTERED_DONGLE_ID = "maintenance"
OPKR_C2_REGISTER = "https://opkr.o-r.kr/c2/error-logs/register"


def register_opkr_c2(pubkey):
  instance_path = pubkey.parent / "opkr_c2_instance"
  try:
    try:
      fd = os.open(str(instance_path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
      pass
    else:
      with os.fdopen(fd, "w") as stream:
        stream.write(secrets.token_hex(16))
    instance = instance_path.read_text().strip()
    if not re.fullmatch(r"[a-f0-9]{32}", instance):
      return UNREGISTERED_DONGLE_ID
    now = int(time.time())
    proof = jwt.encode({"sub": instance, "iat": now, "exp": now + 90, "aud": "opkr-c2-registration"},
                       pubkey.with_name("id_rsa").read_text(), algorithm="RS256")
    if isinstance(proof, bytes):
      proof = proof.decode("ascii")
    with requests.post(OPKR_C2_REGISTER, json={"public_key": pubkey.read_text().strip(), "proof": proof},
                       timeout=(3, 5), allow_redirects=False, stream=True) as response:
      if response.status_code in (200, 201):
        dongle = json.loads(response.raw.read(512).decode("utf-8")).get("dongle_id", "")
        if isinstance(dongle, str) and re.fullmatch(r"[a-f0-9]{16}", dongle):
          return dongle
      cloudlog.info("OPKR C2 registration unavailable, HTTP %s", response.status_code)
  except (OSError, ValueError, TypeError, AttributeError, jwt.PyJWTError, requests.exceptions.RequestException) as error:
    cloudlog.warning("OPKR C2 registration failed (%s)", type(error).__name__)
  return UNREGISTERED_DONGLE_ID


def is_registered_device() -> bool:
  dongle = Params().get("DongleId", encoding='utf-8')
  return dongle not in (None, UNREGISTERED_DONGLE_ID)


def register(show_spinner=False) -> str:
  params = Params()
  if EON:
    set_offroad_alert("Offroad_UnofficialHardware", False)
  params.put("SubscriberInfo", HARDWARE.get_subscriber_info())

  IMEI = params.get("IMEI", encoding='utf8')
  HardwareSerial = params.get("HardwareSerial", encoding='utf8')
  dongle_id = params.get("DongleId", encoding='utf8')
  needs_registration = None in (IMEI, HardwareSerial, dongle_id)

  pubkey = Path(PERSIST+"/comma/id_rsa.pub")
  opkr_c2 = EON and params.get("OPKRServer", encoding="utf8") in (None, "0") and not os.getenv("API_HOST")
  if not pubkey.is_file():
    dongle_id = UNREGISTERED_DONGLE_ID
    cloudlog.warning(f"missing public key: {pubkey}")
  elif opkr_c2:
    if dongle_id in (None, "", UNREGISTERED_DONGLE_ID):
      if show_spinner:
        spinner = Spinner()
        spinner.update("registering device")
      dongle_id = register_opkr_c2(pubkey)
      if show_spinner:
        spinner.close()
    if HardwareSerial is None:
      try:
        serial = HARDWARE.get_serial()
        if serial:
          params.put("HardwareSerial", serial)
      except Exception:
        cloudlog.warning("C2 hardware serial not available")
  elif needs_registration or dongle_id == UNREGISTERED_DONGLE_ID:
    if show_spinner:
      spinner = Spinner()
      spinner.update("registering device")

    # Create registration token, in the future, this key will make JWTs directly
    with open(PERSIST+"/comma/id_rsa.pub") as f1, open(PERSIST+"/comma/id_rsa") as f2:
      public_key = f1.read()
      private_key = f2.read()

    # Block until we get the imei
    serial = HARDWARE.get_serial()
    start_time = time.monotonic()
    imei1, imei2 = None, None
    while imei1 is None and imei2 is None:
      try:
        imei1, imei2 = HARDWARE.get_imei(0), HARDWARE.get_imei(1)
      except Exception:
        cloudlog.exception("Error getting imei, trying again...")
        time.sleep(1)

      if time.monotonic() - start_time > 60 and show_spinner:
        spinner.update(f"registering device - serial: {serial}, IMEI: ({imei1}, {imei2})")

    params.put("IMEI", imei1)
    params.put("HardwareSerial", serial)

    backoff = 0
    start_time = time.monotonic()
    try_count = 0
    while True:
      try:
        register_token = jwt.encode({'register': True, 'exp': datetime.utcnow() + timedelta(hours=1)}, private_key, algorithm='RS256')
        cloudlog.info("getting pilotauth")
        resp = api_get("v2/pilotauth/", method='POST', timeout=15,
                       imei=imei1, imei2=imei2, serial=serial, public_key=public_key, register_token=register_token)

        if resp.status_code in (402, 403, 404):
          cloudlog.info(f"Unable to register device, got {resp.status_code}")
          dongle_id = UNREGISTERED_DONGLE_ID
        else:
          dongleauth = json.loads(resp.text)
          dongle_id = dongleauth["dongle_id"]
        break
      except Exception:
        try_count += 1
        if try_count >= 2:
          dongle_id = UNREGISTERED_DONGLE_ID
          break
        cloudlog.exception("failed to authenticate")
        backoff = min(backoff + 1, 15)
        time.sleep(backoff)

      if time.monotonic() - start_time > 60 and show_spinner:
        spinner.update(f"registering device - serial: {serial}, IMEI: ({imei1}, {imei2})")

    if show_spinner:
      spinner.close()

  if dongle_id:
    params.put("DongleId", dongle_id)
    if not EON:
      set_offroad_alert("Offroad_UnofficialHardware", dongle_id == UNREGISTERED_DONGLE_ID)
  return dongle_id


if __name__ == "__main__":
  print(register())
