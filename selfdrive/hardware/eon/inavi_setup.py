"""Prepare the bundled iNavi Air on C2 before the first drive."""

import errno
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
PERMISSION_INTRO = "com.inaviair.activities.ActyPermClause"
TERMS_ACTIVITY = "com.inaviair.activities.setting.ActySettingClause"
PENDING = Path("/data/inavi_setup_pending")
COMPLETE = Path("/data/inavi_setup_complete")
PERMISSIONS_CONFIGURED = Path("/data/inavi_android_permissions_v2")
DATA = Path("/sdcard/Android/data") / PACKAGE / "files/inaviair"
CONFIG = Path("/data/user/0") / PACKAGE / "no_backup/opkr-inavi-startup-301458.json"
# Android 6 derives High accuracy from the two enabled providers.
HIGH_ACCURACY_PROVIDERS = ("network", "gps")
PLACEHOLDER_PHONE = "010-0000-0000"
REQUIRED_TERM_MARKER = re.compile(r"\[\s*(?:필수|required|mandatory)\s*\]|\(\s*(?:필수|required|mandatory)\s*\)")
TERMS_TITLES = ("서비스 이용약관", "terms of service", "service terms", "terms of use")
PERMISSION_TITLES = ("앱 접근 권한", "서비스 이용을 위한 권한 안내", "app access permissions",
                     "app permissions", "permissions required to use the service")
OVERLAY_TITLES = ("다른 앱 위에", "미니팝업안내", "draw over other apps", "drawing over other apps",
                  "display over other apps", "appear on top")
LOCATION_TITLES = ("위치 모드", "location mode")
HIGH_ACCURACY_LABELS = ("높은 정확도", "High accuracy")
CONFIRM_LABELS = ("확인", "OK", "Confirm")
START_LABELS = ("확인(동의 후 시작하기)", "Agree and start", "Agree & start", "Confirm (agree and start)",
                "Confirm (agree and get started)", "OK (agree and start)")
YES_LABELS = ("예", "Yes")
AGREE_LABELS = ("동의 및 사용", "Agree and use", "Agree & use", "Agree and continue",
                "Accept and continue")
SAFE_VIEW = PACKAGE + ":id/cl_main_safe_view"
PERMISSION_HOSTS = ("com.android.packageinstaller", "com.google.android.packageinstaller",
                    "com.android.permissioncontroller", "com.google.android.permissioncontroller")
SETTINGS_PACKAGE = "com.android.settings"
REQUIRED_PERMISSIONS = (
  "ACCESS_FINE_LOCATION", "ACCESS_COARSE_LOCATION", "READ_PHONE_STATE",
  "READ_CONTACTS", "READ_EXTERNAL_STORAGE", "WRITE_EXTERNAL_STORAGE",
)


def android(command, *args, timeout=8):
  env = os.environ.copy()
  env.pop("LD_LIBRARY_PATH", None)
  argv = ["/system/bin/" + command, *args]
  options = dict(env=env, timeout=timeout, encoding="utf-8", errors="replace",
                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
  try:
    return subprocess.run(argv, **options)
  except OSError as error:
    if error.errno != errno.ENOEXEC:
      raise
    # Some NEOS Android command wrappers (including appops) have no shebang.
    return subprocess.run(["/system/bin/sh", *argv], **options)


def data_present():
  try:
    return CONFIG.stat().st_size > 0 and all(
      (DATA / name).stat().st_size > 0
      for name in ("mapdata/point/newguidepoint.mdc", "mapdata/point/camera_exc.txt",
                   "downxml/FullMapVerFile.xml")
    )
  except OSError:
    return False


def permissions_ready():
  package = android("dumpsys", "package", PACKAGE)
  granted = set(re.findall(r"android\.permission\.(\w+):\s*granted=true\b", package.stdout))
  missing = set(REQUIRED_PERMISSIONS) - granted
  if missing:
    cloudlog.warning("iNavi runtime permissions still missing: %s", ", ".join(sorted(missing)))
  return package.returncode == 0 and not missing


def location_ready():
  providers = android("settings", "get", "secure", "location_providers_allowed")
  enabled = {provider.strip() for provider in providers.stdout.strip().split(",")}
  return providers.returncode == 0 and set(HIGH_ACCURACY_PROVIDERS).issubset(enabled)


def settings_ready():
  overlay = android("appops", "get", PACKAGE, "SYSTEM_ALERT_WINDOW")
  return (overlay.returncode == 0 and re.search(r"SYSTEM_ALERT_WINDOW\s*:\s*allow\b", overlay.stdout) is not None
          and location_ready())


def configure_android():
  android("pm", "enable", PACKAGE)
  for permission in REQUIRED_PERMISSIONS:
    result = android("pm", "grant", PACKAGE, "android.permission." + permission)
    if result.returncode or "Error:" in result.stdout or "Exception" in result.stdout:
      cloudlog.warning("iNavi could not pregrant %s, will handle the Android permission screen", permission)
  android("appops", "set", PACKAGE, "SYSTEM_ALERT_WINDOW", "allow")
  if not location_ready():
    for provider in HIGH_ACCURACY_PROVIDERS:
      android("settings", "put", "secure", "location_providers_allowed", "+" + provider)
  if settings_ready() and permissions_ready():
    PERMISSIONS_CONFIGURED.touch()
    return True
  cloudlog.warning("iNavi Android permissions or settings could not be verified yet")
  return False


def window_component(line):
  match = re.search(r"\bu\d+\s+(\w+(?:\.\w+)+)(?:/([\w.$]+))?(?=\s|})", line)
  if match is None:
    return "", ""
  package, activity = match.group(1), match.group(2) or ""
  return package, package + activity if activity.startswith(".") else activity


def focused_window():
  windows = android("dumpsys", "window", "windows").stdout
  current = re.search(r"^\s*mCurrentFocus=(.*)$", windows, re.MULTILINE)
  if current:
    package, activity = window_component(current.group(1))
    if package:
      # A separately focused permission dialog must retain its own package.
      if package != PACKAGE or activity:
        return package, activity

  focused = re.search(r"^\s*mFocusedApp=(.*)$", windows, re.MULTILINE)
  if focused:
    package, activity = window_component(focused.group(1))
    if package:
      return package, activity

  activities = android("dumpsys", "activity", "activities").stdout
  resumed = re.search(r"^\s*(?:mResumedActivity|topResumedActivity)\s*[:=](.*)$", activities, re.MULTILINE)
  return window_component(resumed.group(1)) if resumed else ("", "")


def foreground():
  return focused_window()[0]


def snapshot(path):
  path.unlink(missing_ok=True)
  # Marshmallow's dump can wait up to ten seconds for the window to settle.
  result = android("uiautomator", "dump", str(path), timeout=14)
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


def normalized(text):
  return " ".join(text.split()).casefold()


def find(nodes, *, texts=(), suffix=None):
  labels = {normalized(text) for text in texts}
  return next((node for node in nodes if
               (not labels or normalized(node.get("text", "")) in labels) and
               (suffix is None or node.get("resource-id", "").endswith(":id/" + suffix)) and
               node.get("enabled") != "false" and bounds(node)), None)


def positive_button(nodes, labels):
  # These IDs are shared by the app's dialogs. Match the prompt before using them.
  for suffix in ("tvPositiveBtn", "cl_new_dlg_positive", "button1"):
    button = find(nodes, suffix=suffix)
    if button is not None:
      return button
  return find(nodes, texts=labels)


def tap(node, owner):
  if node is None or foreground() != owner:
    return False
  x1, y1, x2, y2 = bounds(node)
  return android("input", "tap", str((x1 + x2) // 2), str((y1 + y2) // 2)).returncode == 0


def tap_intro_fallback():
  # The bundled 03.05.64 activity places its only action at the bottom of its
  # content frame. Read that frame instead of assuming the C2 orientation.
  windows = android("dumpsys", "window", "windows").stdout
  focus = re.search(r"^\s*mCurrentFocus=Window\{(\w+)[^\n]*", windows, re.MULTILINE)
  if focus is None or window_component(focus.group()) != (PACKAGE, PERMISSION_INTRO):
    return False
  window = re.search(r"^\s*Window #\d+ Window\{" + re.escape(focus.group(1)) +
                     r"\b[^\n]*\n((?:[ \t]+[^\n]*\n)*?)(?=\s*Window #|\s*mCurrentFocus=|\Z)",
                     windows, re.MULTILINE)
  if window is None:
    return False
  frame = re.search(r"(?:\bmContentFrame|\bcontent)\s*=\s*(\[\d+,\d+\]\[\d+,\d+\])", window.group(1))
  if frame is None:
    return False
  node = ET.Element("node", bounds=frame.group(1))
  rect = bounds(node)
  if rect is None or focused_window() != (PACKAGE, PERMISSION_INTRO):
    return False
  x1, y1, x2, y2 = rect
  y = y2 - max(1, (y2 - y1) // 30)
  return android("input", "tap", str((x1 + x2) // 2), str(y)).returncode == 0


def terms_step(tree, nodes, selected):
  """Select only the required items and submit through the normal app screen."""
  parents = {child: parent for parent in tree.iter("node") for child in parent}
  for row_label in nodes:
    label = normalized(row_label.get("text", ""))
    if not REQUIRED_TERM_MARKER.search(label):
      continue
    row = parents.get(row_label)
    box = None
    while row is not None and box is None:
      box = find(row.iter("node"), suffix="ivRightImage")
      if box is not None:
        break
      row = parents.get(row)
    if box is None:
      continue
    if box.get("selected") == "true" or box.get("checked") == "true":
      selected.add(label)
    elif label not in selected:
      checkbox = find(row.iter("node"), suffix="rlRightImage")
      if tap(checkbox if checkbox is not None else box, PACKAGE):
        selected.add(label)
        return

  phone = find(nodes, suffix="edtPhoneNumber")
  current = phone.get("text", "").strip() if phone is not None else ""
  if phone is not None and not re.fullmatch(r"01\d-\d{3,4}-\d{4}", current):
    existing = current if re.fullmatch(r"[0-9-]{1,16}", current) else ""
    digits = existing.replace("-", "")
    phone_number = PLACEHOLDER_PHONE
    if re.fullmatch(r"01\d{8,9}", digits):
      phone_number = f"{digits[:3]}-{digits[3:-4]}-{digits[-4:]}"
    if tap(phone, PACKAGE) and foreground() == PACKAGE:
      if existing:
        android("input", "keyevent", "KEYCODE_MOVE_END", *("KEYCODE_DEL",) * len(existing))
      if foreground() == PACKAGE:
        android("input", "text", phone_number)
      if foreground() == PACKAGE:
        android("input", "keyevent", "KEYCODE_ENTER")
    return

  submit = find(nodes, suffix="rlOk")
  if submit is None:
    submit = find(nodes, texts=AGREE_LABELS)
  if submit is not None:
    tap(submit, PACKAGE)
    return

  # The smallest C2 layout clips the third required item until the list scrolls.
  if len(selected) < 3:
    scroll = next((node for node in nodes if node.get("scrollable") == "true" and bounds(node)), None)
    if scroll is not None and foreground() == PACKAGE:
      x1, y1, x2, y2 = bounds(scroll)
      x = str((x1 + x2) // 2)
      android("input", "swipe", x, str(y1 + (y2 - y1) * 3 // 4),
              x, str(y1 + (y2 - y1) // 4), "350")


def setup_screen(tree, owner, selected, activity=""):
  nodes = [node for node in tree.iter("node") if node.get("package") == owner]
  text = normalized(" ".join(node.get("text", "") for node in nodes))
  if owner == PACKAGE and activity == PERMISSION_INTRO:
    button = find(nodes, suffix="tvOKText")
    if button is None:
      button = find(nodes, texts=CONFIRM_LABELS)
    if button is not None and focused_window() == (PACKAGE, PERMISSION_INTRO):
      tap(button, PACKAGE)
    elif button is None:
      tap_intro_fallback()
    return "app-permission-intro"

  if owner in PERMISSION_HOSTS:
    if "아이나비" not in text and "inavi" not in text:
      return "waiting"
    if any(word in text for word in ("phone", "전화", "files", "파일", "storage", "저장", "photos", "media",
                                     "contacts", "주소록", "연락처", "location", "위치")):
      control = find(nodes, suffix="permission_allow_button")
      if control is None:
        control = find(nodes, texts=("Allow", "허용"))
      tap(control, owner)
    return "permissions"

  if owner != PACKAGE:
    return "waiting"
  if (("다운로드가 완료되었습니다" in text or "download complete" in text or "download has completed" in text or "download is complete" in text)
      and any(word in text for word in ("재실행", "restart", "relaunch"))):
    tap(positive_button(nodes, CONFIRM_LABELS), PACKAGE)
    return "restarting"
  if any(message in text for message in ("지도 데이터를 다운받고 있습니다", "downloading map data",
                                         "map data is being downloaded", "downloading maps")):
    return "downloading"
  if any(title in text for title in PERMISSION_TITLES):
    button = find(nodes, suffix="tvOKText")
    tap(button if button is not None else find(nodes, texts=CONFIRM_LABELS), PACKAGE)
    return "app-permission-intro"
  if activity == TERMS_ACTIVITY or (any(title in text for title in TERMS_TITLES) and
                                    find(nodes, suffix="clauseAllAgree") is not None):
    terms_step(tree, nodes, selected)
    return "terms"

  start = find(nodes, texts=START_LABELS)
  device_notice = (("최적화가 필요" in text and "제보하기" in text) or
                   ("device and environment" in text and "optimi" in text))
  if start is None and device_notice:
    start = positive_button(nodes, CONFIRM_LABELS)
  if start is not None:
    tap(start, PACKAGE)
    return "starting"
  if any(title in text for title in OVERLAY_TITLES):
    tap(positive_button(nodes, YES_LABELS), PACKAGE)
    return "overlay-settings"
  if any(normalized(label) in text for label in HIGH_ACCURACY_LABELS):
    tap(positive_button(nodes, YES_LABELS), PACKAGE)
    return "location-settings"
  if any(node.get("resource-id") == SAFE_VIEW and bounds(node) for node in nodes):
    return "safe"
  return "waiting"


def android_settings_step(tree, step):
  nodes = [node for node in tree.iter("node") if node.get("package") == SETTINGS_PACKAGE]
  text = normalized(" ".join(node.get("text", "") for node in nodes))
  if step == "overlay-settings" and any(title in text for title in OVERLAY_TITLES):
    if not any(label in text for label in ("아이나비", "inavi")):
      return
    switch = find(nodes, suffix="switch_widget")
    if switch is None:
      switch = next((node for node in nodes if node.get("class") == "android.widget.Switch" and bounds(node)), None)
    if switch is None:
      return
    if switch.get("checked") != "true":
      tap(switch, SETTINGS_PACKAGE)
      return
  elif step == "location-settings" and any(title in text for title in LOCATION_TITLES):
    high_accuracy = find(nodes, texts=HIGH_ACCURACY_LABELS)
    if high_accuracy is None:
      return
    if not location_ready():
      tap(high_accuracy, SETTINGS_PACKAGE)
      return
  else:
    return

  if foreground() == SETTINGS_PACKAGE:
    android("input", "keyevent", "KEYCODE_BACK")


def online():
  result = android("dumpsys", "connectivity")
  return result.returncode == 0 and re.search(r"^[ \t]*Active default network:[ \t]*\d+[ \t]*$", result.stdout,
                                              re.MULTILINE) is not None


def wait_for_network():
  deadline = time.monotonic() + 20
  while not online():
    remaining = deadline - time.monotonic()
    if remaining <= 0:
      return False
    time.sleep(min(2, remaining))
  return True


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


def set_default_view():
  # Once per app installation. Later changes in iNavi belong to the driver.
  marker = CONFIG.parent / "opkr-2d-rotation-v1"
  prefs = CONFIG.parent.parent / "shared_prefs/prefManager.xml"
  try:
    if marker.exists() or not prefs.exists() or prefs.with_suffix(".xml.bak").exists():
      return
    tree = ET.parse(prefs)
    root = tree.getroot()
    mode = root.find("./*[@name='keyViewMode']")
    if root.tag != "map":
      return
    if mode is None or (mode.tag == "int" and mode.get("value") == "0"):
      # SharedPreferences caches values in process. Never edit a live app's file.
      processes = android("ps")
      processes.check_returncode()
      if PACKAGE in processes.stdout:
        return
      if mode is None:
        mode = ET.SubElement(root, "int", name="keyViewMode")
      mode.set("value", "1")  # 2D heading-up
      attrs = prefs.stat()
      with tempfile.NamedTemporaryFile(dir=prefs.parent, delete=False) as temp:
        try:
          tree.write(temp, encoding="utf-8", xml_declaration=True)
          temp.flush()
          os.fchown(temp.fileno(), attrs.st_uid, attrs.st_gid)
          os.fchmod(temp.fileno(), attrs.st_mode & 0o777)
          os.fsync(temp.fileno())
          os.replace(temp.name, prefs)
        finally:
          if os.path.exists(temp.name):
            os.unlink(temp.name)
    marker.touch()
  except (OSError, ET.ParseError, subprocess.SubprocessError) as error:
    cloudlog.warning("Could not initialize iNavi 2D view: %s", error)


def prepare_downloads(spinner):
  try:
    if not PENDING.is_file() and data_present():
      set_default_view()
      if not PERMISSIONS_CONFIGURED.is_file():
        configure_android()
      return
    PENDING.touch()
    configure_android()
    if not wait_for_network():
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
    unreadable_window = None
    with tempfile.TemporaryDirectory(prefix="opkr-inavi-", dir="/data/local/tmp") as directory:
      # Android's shell command writes the dump as the process that launched it.
      path = Path(directory) / "screen.xml"
      while time.monotonic() < min(idle_deadline, maximum_deadline):
        owner, activity = focused_window()
        settings_open = owner == SETTINGS_PACKAGE and last_step in ("overlay-settings", "location-settings")
        should_read = settings_open or owner in (PACKAGE, *PERMISSION_HOSTS)
        try:
          tree = snapshot(path) if should_read else None
        except (ET.ParseError, subprocess.TimeoutExpired):
          tree = None
        if tree is not None:
          unreadable_window = None
          if settings_open:
            android_settings_step(tree, last_step)
            step = last_step
          else:
            step = setup_screen(tree, owner, selected, activity)
        else:
          step = "waiting"
          if owner == PACKAGE and activity == PERMISSION_INTRO and tap_intro_fallback():
            step = "app-permission-intro"
          if should_read and unreadable_window != (owner, activity):
            unreadable_window = (owner, activity)
            cloudlog.warning("iNavi could not read setup window %s/%s, retrying", owner, activity)
        if owner == PACKAGE and activity.endswith(".FullDownActivity") and step == "waiting":
          step = "downloading"
        if step != "waiting" and step != last_step:
          cloudlog.info("iNavi first setup stage %s", step)
          last_step = step
          idle_deadline = time.monotonic() + 150
        if step == "downloading":
          idle_deadline = time.monotonic() + 150
        if step == "safe" and data_present() and settings_ready() and permissions_ready():
          PERMISSIONS_CONFIGURED.touch()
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
