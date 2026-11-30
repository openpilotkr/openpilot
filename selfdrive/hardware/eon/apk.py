import os
import subprocess
import glob
import hashlib
import shutil
import json
import tempfile
import xml.etree.ElementTree as ET
from common.basedir import BASEDIR
from selfdrive.swaglog import cloudlog
from common.spinner import Spinner
from selfdrive.hardware.eon.inavi_setup import PACKAGE as INAVI_PACKAGE, prepare_downloads
import time

# The ad-free build has a different signing certificate from the previous C2 bundle.
INAVI_AD_FREE_SHA1 = "d7b2ff85627e68ca82d7804c3bae3077296fda2a"
INAVI_LEGACY_SHA1 = "ea666dc1a4ef9b3cd6e085d089f40068620266ce"

android_packages = ("com.android.carrierconfig", "com.opkr.maphack", "com.mixplorer", "com.thinkware.inaviair", "com.waze", "com.google.android.inputmethod.korean", "com.gmd.hidesoftkeys", "com.android.chrome",)

def get_installed_apks():
  dat = subprocess.check_output(["pm", "list", "packages", "-f"], encoding='utf8').strip().split("\n")
  ret = {}
  for x in dat:
    if x.startswith("package:"):
      v, k = x.split("package:")[1].split("=")
      ret[k] = v
  return ret

def install_apk(path):
  # can only install from world readable path
  install_path = "/sdcard/%s" % os.path.basename(path)
  shutil.copyfile(path, install_path)

  ret = subprocess.call(["pm", "install", "-r", install_path])
  os.remove(install_path)
  return ret == 0

def appops_set(package, op, mode):
  system(f"LD_LIBRARY_PATH= appops set {package} {op} {mode}")

def pm_grant(package, permission):
  system(f"pm grant {package} {permission}")

def system(cmd):
  try:
    cloudlog.info("running %s" % cmd)
    subprocess.check_output(cmd, stderr=subprocess.STDOUT, shell=True)
  except subprocess.CalledProcessError as e:
    cloudlog.event("running failed",
      cmd=e.cmd,
      output=e.output[-1024:],
      returncode=e.returncode)

def migrate_gmd_navigation_button():
  package = "com.gmd.hidesoftkeys"
  activity = package + "/" + package + ".MainActivity"
  prefs = "/data/data/" + package + "/shared_prefs/" + package + "_preferences.xml"
  if not os.path.isfile(prefs) or os.path.exists(prefs + ".bak"):
    return

  try:
    tree = ET.parse(prefs)
    button = tree.find("string[@name='button4']")
    if button is None:
      return
    shortcut = json.loads(button.text or "")
    if not isinstance(shortcut, dict) or not str(shortcut.get("data", "")).startswith("com.mnsoft.mappyobn#"):
      return

    subprocess.check_call(["am", "force-stop", package])
    temporary = None
    try:
      shortcut.update(title="iNavi", data="com.thinkware.inaviair#com.thinkware.inaviair.UIActivity")
      button.text = json.dumps(shortcut, ensure_ascii=False, separators=(",", ":"))
      attrs = os.stat(prefs)
      with tempfile.NamedTemporaryFile(dir=os.path.dirname(prefs), delete=False) as temp:
        temporary = temp.name
        tree.write(temp, encoding="utf-8", xml_declaration=True)
        os.fchown(temp.fileno(), attrs.st_uid, attrs.st_gid)
        temp.flush()
        os.fsync(temp.fileno())
      shutil.copystat(prefs, temporary)
      os.replace(temporary, prefs)
      temporary = None
    finally:
      if temporary is not None:
        os.unlink(temporary)
      system("am start " + activity)
  except (OSError, subprocess.CalledProcessError, ET.ParseError, ValueError) as err:
    cloudlog.warning("Could not migrate GMD navigation button: %s", err)


# *** external functions ***

def update_apks(show_spinner=False, prepare_inavi=False):
  # install apks
  installed = get_installed_apks()
  inavi_ready = False
  spinner = Spinner() if show_spinner else None

  install_apks = glob.glob(os.path.join(BASEDIR, "selfdrive/assets/addon/apk/*.apk"))
  for apk in install_apks:
    app = os.path.basename(apk)[:-4]
    if app not in installed:
      installed[app] = None

  cloudlog.info("installed apks %s" % (str(installed), ))

  for app in installed.keys():
    apk_path = os.path.join(BASEDIR, "selfdrive/assets/addon/apk/"+app+".apk")
    if not os.path.exists(apk_path):
      continue

    h1 = hashlib.sha1(open(apk_path, 'rb').read()).hexdigest()
    h2 = None
    if installed[app] is not None:
      h2 = hashlib.sha1(open(installed[app], 'rb').read()).hexdigest()
      cloudlog.info("comparing version of %s  %s vs %s" % (app, h1, h2))

    keep_legacy_inavi = app == INAVI_PACKAGE and (h1, h2) == (INAVI_AD_FREE_SHA1, INAVI_LEGACY_SHA1)
    if keep_legacy_inavi:
      cloudlog.info("Keeping the installed iNavi and its data: the bundled upgrade is signed with a different key")
    if h1 != h2 and not keep_legacy_inavi:
      if spinner is not None:
        spinner.update("installing %s" % app)
      cloudlog.info("installing %s" % app)

      success = install_apk(apk_path)
      if app == INAVI_PACKAGE and not success:
        cloudlog.warning("iNavi installation failed; keeping the existing navigation apps")
        continue
      if not success:
        cloudlog.info("needing to uninstall %s" % app)
        system("pm uninstall %s" % app)
        success = install_apk(apk_path)

      if app == "com.mixplorer":
        appops_set("com.mixplorer", "SU", "allow")
        pm_grant("com.mixplorer", "android.permission.READ_EXTERNAL_STORAGE")
      if app == "com.google.android.inputmethod.korean":
        pm_grant("com.google.android.inputmethod.korean", "android.permission.BIND_INPUT_METHOD")
        system("am start com.google.android.inputmethod.korean/com.google.android.apps.inputmethod.libs.framework.core.LauncherActivity")
        time.sleep(3)
        system("pkill com.google.android.inputmethod.korean")        
        system("settings put secure enabled_input_methods com.google.android.inputmethod.korean/.KoreanIme")
        system("settings put secure default_input_method com.google.android.inputmethod.korean/.KoreanIme")
        system("cp -f /data/openpilot/selfdrive/assets/addon/param/com.google.android.inputmethod.korean*.xml /data/data/com.google.android.inputmethod.korean/shared_prefs/")
        time.sleep(1)
        system("am start com.google.android.inputmethod.korean/com.google.android.apps.inputmethod.libs.framework.core.LauncherActivity")
        time.sleep(3)
        system("reboot")
      if app == "com.gmd.hidesoftkeys":
        appops_set("com.gmd.hidesoftkeys", "SU", "allow")
        pm_grant("com.gmd.hidesoftkeys", "android.permission.SYSTEM_ALERT_WINDOW")
        system("am start com.gmd.hidesoftkeys/com.gmd.hidesoftkeys.MainActivity")
        time.sleep(6)
        system("pkill com.gmd.hidesoftkeys")
        time.sleep(1)
        system("cp -f /data/openpilot/selfdrive/assets/addon/param/com.gmd.hidesoftkeys_preferences.xml /data/data/com.gmd.hidesoftkeys/shared_prefs/")
        system("cp -f /data/openpilot/selfdrive/assets/addon/param/appops.xml /data/system/")
        time.sleep(1)
        system("am start com.gmd.hidesoftkeys/com.gmd.hidesoftkeys.MainActivity")
        time.sleep(5)
        system("reboot")

      assert success

    if app == INAVI_PACKAGE:
      pm_grant(app, "android.permission.ACCESS_FINE_LOCATION")
      inavi_ready = True

  if inavi_ready:
    migrate_gmd_navigation_button()

  if inavi_ready and "com.mnsoft.mappyobn" in installed:
    system("pm uninstall com.mnsoft.mappyobn")

  if spinner is not None:
    if inavi_ready and prepare_inavi:
      prepare_downloads(spinner)
    spinner.close()
  return inavi_ready

def pm_apply_packages(cmd):
  for p in android_packages:
    system("pm %s %s" % (cmd, p))

if __name__ == "__main__":
  update_apks()
