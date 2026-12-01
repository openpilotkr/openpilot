#!/usr/bin/env python3
import json
import math
import os
import statistics
import tempfile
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

BUILD_TIMINGS = Path("/data/opkr_build_timings.json")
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


def timed_task(line):
  if line.startswith(SCONS_TIMING_PREFIX) and line.endswith(b" seconds"):
    target, separator, duration = line[len(SCONS_TIMING_PREFIX):-len(b" seconds")].rpartition(b": ")
    if target and separator:
      try:
        seconds = float(duration)
        if math.isfinite(seconds) and seconds >= 0:
          return target.decode("utf8", "replace"), seconds
      except ValueError:
        pass
  return None


def load_build_timings():
  try:
    data = json.loads(BUILD_TIMINGS.read_text(encoding="utf8"))
    if isinstance(data, dict):
      return {target: seconds for target, seconds in data.items()
              if type(seconds) in (int, float) and 0.05 <= seconds <= 3600}
  except (OSError, ValueError):
    pass
  return {}


def save_build_timings(history, observed):
  for target, seconds in observed.items():
    previous = history.pop(target, None)
    # A very fast cache hit should not overwrite the cost of recompiling this target.
    if previous is not None:
      seconds = 0.7 * previous + 0.3 * seconds if seconds >= 0.1 else previous
    history[target] = min(3600, max(seconds, 0.05))
  temporary = None
  try:
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf8", dir=BUILD_TIMINGS.parent, delete=False) as output:
      temporary = Path(output.name)
      json.dump(dict(list(history.items())[-4000:]), output, separators=(",", ":"))
    os.replace(temporary, BUILD_TIMINGS)
  except OSError:
    if temporary is not None:
      try:
        temporary.unlink()
      except OSError:
        pass


def plan_build(command, env):
  # Dry-run timing records identify the out-of-date targets in this checkout.
  with subprocess.Popen(command + ["--dry-run"], cwd=BASEDIR, env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as plan:
    targets = {task[0] for line in plan.stdout if (task := timed_task(line.rstrip())) is not None}
    return targets if plan.wait() == 0 else set()


def build(spinner: Spinner, dirty: bool = False, show_build_file: bool = False) -> None:
  env = dict(os.environ, PWD=BASEDIR, PYTHONUNBUFFERED="1")
  env.pop("SCONS_PROGRESS", None)
  command = scons_command() + ["--debug=time"]
  if show_build_file:
    spinner.update("build-time: 0")
  planned = plan_build(command, env)
  known_total = bool(planned)
  history = load_build_timings() if show_build_file else {}
  known_weights = [history[target] for target in planned if target in history]
  default_weight = statistics.median(known_weights) if known_weights else 0
  total_weight = sum(history.get(target, default_weight) for target in planned) if known_weights else 0
  completed_weight = 0
  if show_build_file:
    spinner.update("build-work-start")
    if total_weight:
      spinner.update("build-weighted-progress: 0")
  if known_total:
    spinner.update_progress(0, 100)

  env["SCONS_PROGRESS"] = "1"
  scons = subprocess.Popen(command, cwd=BASEDIR, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
  assert scons.stdout is not None

  errors = []
  completed = {}
  progress = 0
  for raw_line in scons.stdout:
    line = raw_line.rstrip()
    task = timed_task(line)
    if task is not None:
      target, duration = task
      if target in completed:
        continue
      completed[target] = duration
      if total_weight:
        weight = history.get(target, default_weight)
        if target not in planned:
          total_weight += weight
        completed_weight += weight
        weighted_progress = min(999, int(1000 * completed_weight / total_weight))
        spinner.update(f"build-weighted-progress: {weighted_progress}")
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
  if show_build_file and completed:
    save_build_timings(history, completed)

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
