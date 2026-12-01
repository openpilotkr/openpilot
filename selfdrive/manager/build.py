#!/usr/bin/env python3
import os
import subprocess
import sys
import textwrap
from pathlib import Path

# NOTE: Do NOT import anything here that needs be built (e.g. params)
from common.basedir import BASEDIR
from common.spinner import Spinner
from common.text_window import TextWindow
from selfdrive.hardware import EON, TICI
from selfdrive.swaglog import cloudlog, add_file_handler
from selfdrive.version import is_dirty

MAX_CACHE_SIZE = 4e9 if "CI" in os.environ else 2e9
CACHE_DIR = Path("/data/scons_cache" if TICI else "/tmp/scons_cache")

SCONS_TIMING_PREFIX = b"Command execution time: "
PREBUILT = os.path.exists(os.path.join(BASEDIR, 'prebuilt'))


def scons_command():
  jobs = max(1, (os.cpu_count() or 2) - 1)
  return ["scons", f"-j{jobs}", "--cache-populate"]


def prepare_build_spinner() -> bool:
  if not EON:
    return False

  # The bundled C2 spinner predates the file-detail protocol.
  env = dict(os.environ, PWD=BASEDIR)
  env.pop("SCONS_PROGRESS", None)
  with Spinner(use_bundled=True):
    return subprocess.call(scons_command() + ["selfdrive/ui/qt/spinner"], cwd=BASEDIR, env=env) == 0


def timed_target(line):
  if line.startswith(SCONS_TIMING_PREFIX) and line.endswith(b" seconds"):
    target, separator, _ = line[len(SCONS_TIMING_PREFIX):].rpartition(b": ")
    if separator:
      return target
  return None


def plan_build(command, env):
  # Dry-run timing records identify the out-of-date targets in this checkout.
  with subprocess.Popen(command + ["--dry-run"], cwd=BASEDIR, env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as plan:
    targets = {target for line in plan.stdout if (target := timed_target(line.rstrip())) is not None}
    return targets if plan.wait() == 0 else set()


def build(spinner: Spinner, dirty: bool = False, show_build_file: bool = False) -> None:
  env = dict(os.environ, PWD=BASEDIR, PYTHONUNBUFFERED="1")
  env.pop("SCONS_PROGRESS", None)
  command = scons_command() + ["--debug=time"]
  if show_build_file:
    spinner.update("build-time: 0")
  planned = plan_build(command, env)
  known_total = bool(planned)
  if show_build_file:
    spinner.update("build-work-start")
  if known_total:
    spinner.update_progress(0, 100)

  env["SCONS_PROGRESS"] = "1"
  scons = subprocess.Popen(command, cwd=BASEDIR, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
  assert scons.stdout is not None

  errors = []
  completed = set()
  progress = 0
  for raw_line in scons.stdout:
    line = raw_line.rstrip()
    target = timed_target(line)
    if target is not None:
      completed.add(target)
      if known_total:
        # Generated dependencies can expose targets that a dry run missed.
        planned.add(target)
        next_progress = min(99, 100 * len(completed) // len(planned))
        if next_progress != progress:
          progress = next_progress
          spinner.update_progress(progress, 100)
    elif line.startswith(b"build-file: "):
      if show_build_file:
        spinner.update(line.decode("utf8", "replace"))
    elif line:
      decoded = line.decode("utf8", "replace")
      if b"error: " in line or b"not found, needed by target" in line:
        errors.append(decoded)
      print(decoded, flush=True)

  if scons.wait() != 0:

    # if retry and (not dirty):  # I want to check what errors are immediately.
    #   if not os.getenv("CI"):
    #     print("scons build failed, cleaning in")
    #     for i in range(3, -1, -1):
    #       print("....%d" % i)
    #       time.sleep(1)
    #     subprocess.check_call(["scons", "-c"], cwd=BASEDIR, env=env)
    #   else:
    #     print("scons build failed after retry")
    #     sys.exit(1)
    # else:

    # Build failed log errors
    error_s = "\n".join(errors)
    add_file_handler(cloudlog)
    cloudlog.error("scons build failed\n" + error_s)

    # Show TextWindow
    spinner.close()
    if not os.getenv("CI"):
      error_s = "\n \n".join("\n".join(textwrap.wrap(e, 65)) for e in errors)
      with TextWindow("openpilot failed to build\n \n" + error_s) as t:
        t.wait_for_exit()
    exit(1)
  spinner.update_progress(100, 100)

  # enforce max cache size
  cache_files = [f for f in CACHE_DIR.rglob('*') if f.is_file()]
  cache_files.sort(key=lambda f: f.stat().st_mtime)
  cache_size = sum(f.stat().st_size for f in cache_files)
  for f in cache_files:
    if cache_size < MAX_CACHE_SIZE:
      break
    cache_size -= f.stat().st_size
    f.unlink()


def clean_revision():
  try:
    status = subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=normal"], cwd=BASEDIR)
    if not status:
      return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=BASEDIR).strip()
  except (OSError, subprocess.CalledProcessError):
    pass
  return None


if __name__ == "__main__" and not PREBUILT:
  revision = clean_revision()
  show_build_file = prepare_build_spinner()
  with Spinner() as spinner:
    spinner.update_progress(0, 100)
    build(spinner, is_dirty(), show_build_file=show_build_file)
  Path("/data/opkr_compiling").unlink(missing_ok=True)

  # A later reboot may reuse this build only while the checkout still matches.
  flag = Path("/data/params/d/PutPrebuiltOn")
  if revision is not None and revision == clean_revision() and (not flag.is_file() or flag.read_text().strip() == "1"):
    marker = Path(BASEDIR) / "prebuilt"
    try:
      marker.write_bytes(revision + b"\n")
    except OSError:
      cloudlog.exception("could not record prebuilt revision")
