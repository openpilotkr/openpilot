import json
import os
from pathlib import Path
import tempfile
import time
from unittest.mock import patch
import zipfile

from selfdrive import c2_route_report as drive


with tempfile.TemporaryDirectory() as directory:
  root = Path(directory)
  route = "2026-12-10--16-00-00"
  realdata, params, queue = root / "realdata", root / "params", root / "queue"
  for folder in (realdata, params, queue):
    folder.mkdir()
  for key, value in {"CurrentRoute": route, "IsOnroad": "1", "OpkrEnableLogger": "1"}.items():
    (params / key).write_text(value)
  with patch.multiple(drive, ROOT=realdata, PARAMS=params, QUEUE=queue):
    previous, current = (realdata / (route + "--" + str(i)) for i in (2, 3))
    for folder in (previous, current):
      folder.mkdir()
      for name in ("rlog.bz2", "qlog.bz2", "qcamera.ts", "dcamera.hevc"):
        (folder / name).write_bytes(b"recorded")
    lock = current / "rlog.bz2.lock"
    lock.touch()
    (params / "CarModel").write_text("HYUNDAI SONATA 2020")
    (params / "RadarDisable").write_text("1")
    (params / "UFCModeEnabled").write_text("0")
    (params / "ExternalDeviceIP").write_text("192.0.2.18")
    startup = {"fingerprint": "HYUNDAI SONATA 2020", "sccBus": 2, "openpilotLongitudinalControl": True}
    with patch.object(drive, "startup_vehicle", return_value=startup):
      selection = drive.capture_route()
      (params / "IsOnroad").write_text("0")
      assert "startup_vehicle" not in drive.capture_route()["diagnostic_settings"]
      (params / "IsOnroad").write_text("1")
    assert selection["segments"] == [previous.name, current.name]
    settings = selection["diagnostic_settings"]
    assert settings == {"selected_model": "HYUNDAI SONATA 2020",
                        "configured_switches": {"OpkrEnableLogger": True, "RadarDisable": True, "UFCModeEnabled": False},
                        "startup_vehicle": startup}
    (params / "RadarDisable").write_text("0")  # The queued report keeps the original setting.
    timestamp = time.time() - drive.EARLY_SECONDS - 1
    os.utime(lock, (timestamp, timestamp))
    assert drive.capture_route()["segments"] == [current.name]
    assert not drive.valid_selection({**selection, "segments": ["../escape"]})

    receipt = "a" * 12
    assert drive.enqueue(receipt, selection, False)
    job_path = queue / (receipt + ".json")
    archive = job_path.with_suffix(".zip")
    job = json.loads(job_path.read_text())
    assert drive.build_archive(job, archive) == ("waiting", None)
    lock.unlink()
    file_lock = current / "qcamera.ts.lock"
    file_lock.touch()
    assert drive.build_archive(job, archive) == ("waiting", None)
    file_lock.unlink()
    assert drive.build_archive(job, archive)[0] == "uploaded"
    with drive.UploadProgress(archive, job_path, job) as progress:
      assert progress.read(8)
      assert 0 < job["sent"] < job["total"]
      assert progress.read()
      assert job["sent"] == job["total"]
    with zipfile.ZipFile(archive) as result:
      manifest = json.loads(result.read("report.json"))
      assert manifest["segments"] == selection["segments"] and not manifest["video_requested"]
      assert manifest["diagnostic_settings"] == settings
      assert result.namelist() == ["report.json"] + [f"{segment}/{name}" for segment in selection["segments"] for name in drive.FILES]
    assert drive.build_archive({**job, "video": True}, archive)[0] == "uploaded"
    with zipfile.ZipFile(archive) as result:
      assert [name for name in result.namelist() if name.endswith(".ts")] == [previous.name + "/qcamera.ts", current.name + "/qcamera.ts"]
      assert not any("dcamera" in name for name in result.namelist())

    (current / "qcamera.ts").unlink()
    (current / "fcamera.hevc").write_bytes(b"a" * (4 * 1024 * 1024 + 1))
    with patch.object(drive.shutil, "which", return_value="ffmpeg"), patch.object(drive.os, "access", return_value=True):
      assert drive.build_archive({**job, "video": True}, archive) == ("offroad", None)
    with patch.object(drive.shutil, "which", return_value=None), patch.object(drive.os, "access", return_value=False):
      assert drive.build_archive({**job, "video": True}, archive)[0] == "uploaded_no_video"
    (params / "OpkrEnableLogger").write_text("0")
    assert drive.capture_route() == {}

print("PASS driving segment selection, finalization, queue, and optional video")
