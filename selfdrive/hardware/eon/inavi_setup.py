"""Prepare the bundled iNavi Air on C2 before the first drive."""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from selfdrive.swaglog import cloudlog


PACKAGE = "com.thinkware.inaviair"
ACTIVITY = PACKAGE + "/.UIActivity"
PENDING = Path("/data/inavi_setup_pending")
COMPLETE = Path("/data/inavi_setup_complete")
DATA = Path("/sdcard/Android/data") / PACKAGE / "files/inaviair"
CONFIG = Path("/data/user/0") / PACKAGE / "no_backup/opkr-inavi-startup-301458.json"
LOCATION_MODE = "3"  # Android 6 high accuracy (GPS and network location).
REQUIRED_TERMS = ("서비스 및 위치정보 이용약관", "개인정보 수집", "만 14세 이상")
SAFE_VIEW = PACKAGE + ":id/cl_main_safe_view"
PERMISSION_HOSTS = ("com.android.packageinstaller", "com.google.android.packageinstaller")
REQUIRED_PERMISSIONS = (
  "ACCESS_FINE_LOCATION", "ACCESS_COARSE_LOCATION", "READ_PHONE_STATE",
  "READ_EXTERNAL_STORAGE", "WRITE_EXTERNAL_STORAGE",
)


def android(command, *args, timeout=8):
  env = os.environ.copy()
  env.pop("LD_LIBRARY_PATH", None)
  return subprocess.run(["/system/bin/" + command, *args], env=env, timeout=timeout,
                        encoding="utf-8", errors="replace", stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def data_present():
  try:
    return CONFIG.stat().st_size > 0 and all(
      (DATA / name).stat().st_size > 0
      for name in ("mapdata/point/newguidepoint.mdc", "mapdata/point/camera_exc.txt",
                   "downxml/FullMapVerFile.xml")
    )
  except OSError:
    return False


def settings_ready():
  location = android("settings", "get", "secure", "location_mode")
  overlay = android("appops", "get", PACKAGE, "SYSTEM_ALERT_WINDOW")
  return (location.returncode == 0 and location.stdout.strip() == LOCATION_MODE and
          overlay.returncode == 0 and re.search(r"SYSTEM_ALERT_WINDOW\s*:\s*allow\b", overlay.stdout) is not None)


def configure_android():
  android("pm", "enable", PACKAGE)
  for permission in REQUIRED_PERMISSIONS:
    android("pm", "grant", PACKAGE, "android.permission." + permission)
  android("appops", "set", PACKAGE, "SYSTEM_ALERT_WINDOW", "allow")
  android("settings", "put", "secure", "location_mode", LOCATION_MODE)
  if not settings_ready():
    cloudlog.warning("iNavi setup could not verify high accuracy or overlay permission")


def focused_window():
  result = android("dumpsys", "window", "windows")
  match = re.search(r"mCurrentFocus=Window\{[^\n]*\bu\d+\s+([\w.]+)(?:/([\w.$]+))?(?:[ }])", result.stdout)
  return (match.group(1), match.group(2) or "") if match else ("", "")


def foreground():
  return focused_window()[0]

def snapshot(path):
  path.unlink(missing_ok=True)
  result = android("uiautomator", "dump", str(path), timeout=9)
  if result.returncode == 0 and path.is_file():
    return ET.parse(path).getroot()
  return None


def bounds(node):
  match = re.fullmatch(r"\[(\d+),(\d+)\]\[(\d+),(\d+)\]", node.get("bounds", ""))
  if match:
    x1, y1, x2, y2 = map(int, match.groups())
    if x2 > x1 and y2 > y1:
      return x1, y1, x2, y2
  return None


def find(nodes, *, text=None, suffix=None):
  return next((node for node in nodes if
               (text is None or node.get("text", "").strip() == text) and
               (suffix is None or node.get("resource-id", "").endswith(":id/" + suffix)) and
               node.get("enabled") != "false" and bounds(node)), None)


def tap(node, owner):
  if node is None or foreground() != owner:
    return False
  x1, y1, x2, y2 = bounds(node)
  return android("input", "tap", str((x1 + x2) // 2), str((y1 + y2) // 2)).returncode == 0


def terms_step(tree, nodes, selected):
  """Select only the required items and submit through the normal app screen."""
  parents = {child: parent for parent in tree.iter("node") for child in parent}
  labels = [node for node in nodes if "[필수]" in node.get("text", "")]
  for index, prefix in enumerate(REQUIRED_TERMS):
    row_label = next((node for node in labels if prefix in node.get("text", "")), None)
    if row_label is None:
      continue
    row = parents.get(row_label)
    box = None
    while row is not None and box is None:
      box = find(row.iter("node"), suffix="ivRightImage")
      row = parents.get(row)
    if box is None:
      continue
    if box.get("selected") == "true" or box.get("checked") == "true":
      selected.add(index)
    elif index not in selected and tap(box, PACKAGE):
      selected.add(index)
      return

  phone = find(nodes, suffix="edtPhoneNumber")
  if phone is not None and phone.get("text", "").strip() in ("", "전화번호 입력"):
    if tap(phone, PACKAGE) and foreground() == PACKAGE:
      android("input", "text", "01000000000")
      if foreground() == PACKAGE:
        android("input", "keyevent", "KEYCODE_ENTER")
    return

  submit = find(nodes, suffix="rlOk")
  if submit is not None and find(nodes, text="동의 및 사용") is not None:
    tap(submit, PACKAGE)
    return

  # The smallest C2 layout clips the third required item until the list scrolls.
  if len(selected) < len(REQUIRED_TERMS):
    scroll = next((node for node in nodes if node.get("scrollable") == "true" and bounds(node)), None)
    if scroll is not None and foreground() == PACKAGE:
      x1, y1, x2, y2 = bounds(scroll)
      x = str((x1 + x2) // 2)
      android("input", "swipe", x, str(y1 + (y2 - y1) * 3 // 4),
              x, str(y1 + (y2 - y1) // 4), "350")


def setup_screen(tree, owner, selected):
  nodes = [node for node in tree.iter("node") if node.get("package") == owner]
  text = " ".join(node.get("text", "") for node in nodes)
  if owner in PERMISSION_HOSTS:
    if "아이나비" not in text and "iNavi" not in text and "INAVI" not in text:
      return "waiting"
    optional = any(word in text.lower() for word in ("contacts", "주소록", "연락처"))
    buttons = ("permission_deny_button", "DENY", "거부") if optional else ("permission_allow_button", "ALLOW", "허용")
    control = find(nodes, suffix=buttons[0])
    if control is None:
      control = find(nodes, text=buttons[1])
    if control is None:
      control = find(nodes, text=buttons[2])
    if optional or any(word in text.lower() for word in
                       ("phone", "전화", "files", "파일", "storage", "저장", "location", "위치")):
      tap(control, owner)
    return "permissions"

  if "지도 데이터를 다운받고 있습니다" in text:
    return "downloading"
  if "다운로드가 완료되었습니다" in text and "재실행" in text:
    tap(find(nodes, text="확인"), PACKAGE)
    return "restarting"
  if "앱 접근 권한" in text or "서비스 이용을 위한 권한 안내" in text:
    tap(find(nodes, text="확인"), PACKAGE)
    return "permissions"
  if "서비스 이용약관" in text and (find(nodes, suffix="clauseAllAgree") is not None or
                                   "동의 및 사용" in text):
    terms_step(tree, nodes, selected)
    return "terms"
  if "확인(동의 후 시작하기)" in text:
    tap(find(nodes, text="확인(동의 후 시작하기)"), PACKAGE)
    return "starting"
  if "높은 정확도" in text or "다른 앱 위에 그리기" in text or "미니팝업안내" in text:
    configure_android()
    if settings_ready():
      # The requested settings are already enabled. Dismiss the detour to Android Settings.
      tap(find(nodes, text="아니요"), PACKAGE)
    return "permissions"
  if any(node.get("resource-id") == SAFE_VIEW and bounds(node) for node in nodes):
    return "safe"
  return "waiting"


def online():
  result = android("dumpsys", "connectivity")
  return re.search(r"^Active default network:\s*\d+\s*$", result.stdout, re.MULTILINE) is not None


def launch_setup():
  launch = android("am", "start", "-n", ACTIVITY, "--ez", "opkr_prepare_maps", "true", timeout=15)
  if launch.returncode or "Error:" in launch.stdout or "Exception" in launch.stdout:
    raise RuntimeError("iNavi activity could not start")


def finish_setup():
  # Consume the marker before requesting the reboot so it cannot loop on the next boot.
  PENDING.replace(COMPLETE)
  try:
    os.sync()
    # Stop manager initialization while Android finishes the reboot request.
    android("reboot", timeout=15).check_returncode()
    time.sleep(8)
  except (OSError, subprocess.SubprocessError):
    COMPLETE.replace(PENDING)
    raise


def prepare_downloads(spinner):
  if not PENDING.is_file() and data_present():
    return

  try:
    PENDING.touch()
    configure_android()
    if not online():
      cloudlog.info("iNavi setup pending until C2 is online")
      return

    spinner.update("iNavi: preparing offline maps")
    spinner.close()
    launch_setup()

    maximum_deadline = time.monotonic() + 900
    idle_deadline = time.monotonic() + 150
    last_step = ""
    selected = set()
    relaunched = False
    with tempfile.TemporaryDirectory(prefix="opkr-inavi-", dir="/data/local/tmp") as directory:
      # Android's shell command writes the dump as the process that launched it.
      path = Path(directory) / "screen.xml"
      while time.monotonic() < min(idle_deadline, maximum_deadline):
        owner, activity = focused_window()
        try:
          tree = snapshot(path) if owner == PACKAGE or owner in PERMISSION_HOSTS else None
        except (ET.ParseError, subprocess.TimeoutExpired):
          tree = None
        step = setup_screen(tree, owner, selected) if tree is not None else "waiting"
        if owner == PACKAGE and activity.endswith(".FullDownActivity") and step == "waiting":
          step = "downloading"
        if step != "waiting" and step != last_step:
          cloudlog.info("iNavi first setup stage %s", step)
          last_step = step
        if step == "downloading":
          idle_deadline = time.monotonic() + 150
        if step == "safe" and data_present() and settings_ready():
          cloudlog.info("iNavi offline maps, safety data and Safety Driving ready; rebooting")
          finish_setup()
          return
        if last_step in ("downloading", "restarting") and owner not in (PACKAGE, *PERMISSION_HOSTS) and not relaunched:
          launch_setup()
          relaunched = True
        time.sleep(1)

    cloudlog.warning("iNavi initial setup still pending at stage %s", last_step or "waiting")
  except (OSError, RuntimeError, subprocess.SubprocessError) as error:
    cloudlog.warning("Could not finish iNavi setup: %s", error)
