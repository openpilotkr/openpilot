#!/usr/bin/env python3
import os
import subprocess
import sys
import textwrap
import time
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

TOTAL_SCONS_NODES = 2405
MAX_BUILD_PROGRESS = 100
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


def build(spinner: Spinner, dirty: bool = False, show_build_file: bool = False) -> None:
  env = dict(os.environ, PWD=BASEDIR)
  env['SCONS_PROGRESS'] = "1"
  next_estimate_at = 8.0
  if show_build_file:
    spinner.update("build-time: 0")
  started_at = time.monotonic()
  scons = subprocess.Popen(scons_command(), cwd=BASEDIR, env=env, stderr=subprocess.PIPE)
  assert scons.stderr is not None

  compile_output = []
  progress = 0.
  build_file = ""
  for raw_line in scons.stderr:
    line = raw_line.rstrip()
    if line.startswith(b'progress: ') and line[10:].isdigit():
      progress = MAX_BUILD_PROGRESS * min(1., int(line[10:]) / TOTAL_SCONS_NODES)
      spinner.update_progress(progress, 100., build_file)
      if show_build_file and 5 <= progress < MAX_BUILD_PROGRESS:
        elapsed = time.monotonic() - started_at
        if elapsed >= next_estimate_at:
          # SCons node progress gives a rough estimate of the total build time.
          estimate = round(elapsed * MAX_BUILD_PROGRESS / progress)
          spinner.update(f"build-time: {estimate}")
          next_estimate_at = elapsed + 5.0
    elif line.startswith(b'build-file: '):
      if show_build_file:
        build_file = line[len(b'build-file: '):].decode('utf8', 'replace')
        spinner.update_progress(progress, 100., build_file)
    elif line:
      compile_output.append(line)
      print(line.decode('utf8', 'replace'))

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
    errors = [line.decode('utf8', 'replace') for line in compile_output
              if any(err in line for err in [b'error: ', b'not found, needed by target'])]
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
  # else:
  #   break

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
