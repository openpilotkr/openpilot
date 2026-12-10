#include "selfdrive/common/params.h"

#include <dirent.h>
#include <sys/file.h>

#include <cerrno>
#include <cctype>
#include <csignal>
#include <cstdlib>
#include <limits>
#include <unordered_map>

#include "selfdrive/common/swaglog.h"
#include "selfdrive/common/util.h"
#include "selfdrive/hardware/hw.h"

namespace {

volatile sig_atomic_t params_do_exit = 0;
void params_sig_handler(int signal) {
  params_do_exit = 1;
}

int fsync_dir(const std::string &path) {
  int result = -1;
  int fd = HANDLE_EINTR(open(path.c_str(), O_RDONLY, 0755));
  if (fd >= 0) {
    result = fsync(fd);
    close(fd);
  }
  return result;
}

bool create_params_path(const std::string &param_path, const std::string &key_path) {
  // Make sure params path exists
  if (!util::file_exists(param_path) && !util::create_directories(param_path, 0775)) {
    return false;
  }

  // See if the symlink exists, otherwise create it
  if (!util::file_exists(key_path)) {
    // 1) Create temp folder
    // 2) Symlink it to temp link
    // 3) Move symlink to <params>/d

    std::string tmp_path = param_path + "/.tmp_XXXXXX";
    // this should be OK since mkdtemp just replaces characters in place
    char *tmp_dir = mkdtemp((char *)tmp_path.c_str());
    if (tmp_dir == NULL) {
      return false;
    }

    std::string link_path = std::string(tmp_dir) + ".link";
    if (symlink(tmp_dir, link_path.c_str()) != 0) {
      return false;
    }

    // don't return false if it has been created by other
    if (rename(link_path.c_str(), key_path.c_str()) != 0 && errno != EEXIST) {
      return false;
    }
  }

  return true;
}

std::string ensure_params_path(const std::string &path = {}) {
  std::string params_path = path.empty() ? Path::params() : path;
  if (!create_params_path(params_path, params_path + "/d")) {
    throw std::runtime_error(util::string_format("Failed to ensure params path, errno=%d", errno));
  }
  return params_path;
}

class FileLock {
public:
  FileLock(const std::string &fn) {
    fd_ = HANDLE_EINTR(open(fn.c_str(), O_CREAT, 0775));
    if (fd_ < 0 || HANDLE_EINTR(flock(fd_, LOCK_EX)) < 0) {
      LOGE("Failed to lock file %s, errno=%d", fn.c_str(), errno);
    }
  }
  ~FileLock() { close(fd_); }

private:
  int fd_ = -1;
};

std::unordered_map<std::string, uint32_t> keys = {
    {"AccessToken", CLEAR_ON_MANAGER_START | DONT_LOG},
    {"AthenadPid", PERSISTENT},
    {"AthenadUploadQueue", PERSISTENT},
    {"CalibrationParams", PERSISTENT},
    {"CarBatteryCapacity", PERSISTENT},
    {"CarParams", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"CarParamsCache", CLEAR_ON_MANAGER_START},
    {"CarVin", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"CompletedTrainingVersion", PERSISTENT},
    {"ControlsReady", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"CurrentRoute", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"DisablePowerDown", PERSISTENT},
    {"DisableRadar_Allow", PERSISTENT},
    {"DisableRadar", PERSISTENT}, // WARNING: THIS DISABLES AEB
    {"DisableUpdates", PERSISTENT},
    {"DongleId", PERSISTENT},
    {"DoReboot", CLEAR_ON_MANAGER_START},
    {"DoShutdown", CLEAR_ON_MANAGER_START},
    {"DoUninstall", CLEAR_ON_MANAGER_START},
    {"EnableWideCamera", CLEAR_ON_MANAGER_START},
    {"EndToEndToggle", PERSISTENT},
    {"ForcePowerDown", CLEAR_ON_MANAGER_START},
    {"GitBranch", PERSISTENT},
    {"GitCommit", PERSISTENT},
    {"GitDiff", PERSISTENT},
    {"GithubSshKeys", PERSISTENT},
    {"GithubUsername", PERSISTENT},
    {"GitRemote", PERSISTENT},
    {"GsmApn", PERSISTENT},
    {"GsmRoaming", PERSISTENT},
    {"HardwareSerial", PERSISTENT},
    {"HasAcceptedTerms", PERSISTENT},
    {"HasPrime", PERSISTENT},
    {"IMEI", PERSISTENT},
    {"InstallDate", PERSISTENT},
    {"IsDriverViewEnabled", CLEAR_ON_MANAGER_START},
    {"IsEngaged", PERSISTENT},
    {"IsLdwEnabled", PERSISTENT},
    {"IsMetric", PERSISTENT},
    {"IsOffroad", CLEAR_ON_MANAGER_START},
    {"IsOnroad", PERSISTENT},
    {"IsRHD", PERSISTENT},
    {"IsTakingSnapshot", CLEAR_ON_MANAGER_START},
    {"IsUpdateAvailable", CLEAR_ON_MANAGER_START},
    {"JoystickDebugMode", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_OFF},
    {"LastAthenaPingTime", CLEAR_ON_MANAGER_START},
    {"LastGPSPosition", PERSISTENT},
    {"LastManagerExitReason", CLEAR_ON_MANAGER_START},
    {"LastPeripheralPandaType", PERSISTENT},
    {"LastPowerDropDetected", CLEAR_ON_MANAGER_START},
    {"LastSystemShutdown", CLEAR_ON_MANAGER_START},
    {"LastUpdateException", PERSISTENT},
    {"LastUpdateTime", PERSISTENT},
    {"LiveParameters", PERSISTENT},
    {"NavDestination", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_OFF},
    {"ExternalNaviDestination", CLEAR_ON_MANAGER_START},
    {"NavSettingTime24h", PERSISTENT},
    {"NavdRender", PERSISTENT},
    {"OpenpilotEnabledToggle", PERSISTENT},
    {"PandaDongleId", CLEAR_ON_MANAGER_START},
    {"PandaFirmware", CLEAR_ON_MANAGER_START},
    {"PandaFirmwareHex", CLEAR_ON_MANAGER_START},
    {"PandaHeartbeatLost", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_OFF},
    {"PandaSignatures", CLEAR_ON_MANAGER_START},
    {"Passive", PERSISTENT},
    {"PrimeRedirected", PERSISTENT},
    {"RecordFront", PERSISTENT},
    {"RecordFrontLock", PERSISTENT},  // for the internal fleet
    {"ReleaseNotes", PERSISTENT},
    {"ShouldDoUpdate", CLEAR_ON_MANAGER_START},
    {"SnoozeUpdate", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_OFF},
    {"SshEnabled", PERSISTENT},
    {"SubscriberInfo", PERSISTENT},
    {"TermsVersion", PERSISTENT},
    {"Timezone", PERSISTENT},
    {"TrainingVersion", PERSISTENT},
    {"UpdateAvailable", CLEAR_ON_MANAGER_START},
    {"UpdateFailedCount", CLEAR_ON_MANAGER_START},
    {"Version", PERSISTENT},
    {"VisionRadarToggle", PERSISTENT},
    {"ApiCache_Device", PERSISTENT},
    {"ApiCache_DriveStats", PERSISTENT},
    {"ApiCache_NavDestinations", PERSISTENT},
    {"ApiCache_Owner", PERSISTENT},
    {"Offroad_BadNvme", CLEAR_ON_MANAGER_START},
    {"Offroad_CarUnrecognized", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"Offroad_ChargeDisabled", CLEAR_ON_MANAGER_START},
    {"Offroad_ConnectivityNeeded", CLEAR_ON_MANAGER_START},
    {"Offroad_ConnectivityNeededPrompt", CLEAR_ON_MANAGER_START},
    {"Offroad_InvalidTime", CLEAR_ON_MANAGER_START},
    {"Offroad_IsTakingSnapshot", CLEAR_ON_MANAGER_START},
    {"Offroad_NeosUpdate", CLEAR_ON_MANAGER_START},
    {"Offroad_NoFirmware", CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON},
    {"Offroad_StorageMissing", CLEAR_ON_MANAGER_START},
    {"Offroad_PandaFirmwareMismatch", CLEAR_ON_MANAGER_START},
    {"Offroad_TemperatureTooHigh", CLEAR_ON_MANAGER_START},
    {"Offroad_UnofficialHardware", CLEAR_ON_MANAGER_START},
    {"Offroad_UpdateFailed", CLEAR_ON_MANAGER_START},
    {"GitCommitRemote", PERSISTENT},
    {"IsOpenpilotViewEnabled", CLEAR_ON_MANAGER_START},
    {"OpkrAutoShutdown", PERSISTENT},
    {"OpkrForceShutdown", PERSISTENT},
    {"OpkrForceShutdownTrigger", PERSISTENT},
    {"OpkrAutoScreenOff", PERSISTENT},
    {"OpkrUIBrightness", PERSISTENT},
    {"OpkrUIVolumeBoost", PERSISTENT},
    {"OpkrEnableDriverMonitoring", PERSISTENT},
    {"OpkrEnableLogger", PERSISTENT},
    {"C2LoggerRebootRequired", CLEAR_ON_MANAGER_START},
    {"OpkrEnableGetoffAlert", PERSISTENT},
    {"OpkrAutoResume", PERSISTENT},
    {"OpkrVariableCruise", PERSISTENT},
    {"OpkrLaneChangeSpeed", PERSISTENT},
    {"OpkrAutoLaneChangeDelay", PERSISTENT},
    {"OpkrSteerAngleCorrection", PERSISTENT},
    {"PutPrebuiltOn", PERSISTENT},
    {"LdwsCarFix", PERSISTENT},
    {"LateralControlMethod", PERSISTENT},
    {"CruiseStatemodeSelInit", PERSISTENT},
    {"OuterLoopGain", PERSISTENT},
    {"InnerLoopGain", PERSISTENT},
    {"TimeConstant", PERSISTENT},
    {"ActuatorEffectiveness", PERSISTENT},
    {"Scale", PERSISTENT},
    {"LqrKi", PERSISTENT},
    {"DcGain", PERSISTENT},
    {"IgnoreZone", PERSISTENT},
    {"PidKp", PERSISTENT},
    {"PidKi", PERSISTENT},
    {"PidKd", PERSISTENT},
    {"PidKf", PERSISTENT},
    {"TorqueKp", PERSISTENT},
    {"TorqueKf", PERSISTENT},
    {"TorqueKi", PERSISTENT},
    {"TorqueFriction", PERSISTENT},
    {"TorqueUseAngle", PERSISTENT},
    {"TorqueMaxLatAccel", PERSISTENT},
    {"TorqueAngDeadZone", PERSISTENT},
    {"CameraOffsetAdj", PERSISTENT},
    {"PathOffsetAdj", PERSISTENT},
    {"SteerRatioAdj", PERSISTENT},
    {"SteerRatioMaxAdj", PERSISTENT},
    {"SteerActuatorDelayAdj", PERSISTENT},
    {"SteerLimitTimerAdj", PERSISTENT},
    {"TireStiffnessFactorAdj", PERSISTENT},
    {"SteerMaxAdj", PERSISTENT},
    {"SteerMaxBaseAdj", PERSISTENT},
    {"SteerDeltaUpAdj", PERSISTENT},
    {"SteerDeltaUpBaseAdj", PERSISTENT},
    {"SteerDeltaDownAdj", PERSISTENT},
    {"SteerDeltaDownBaseAdj", PERSISTENT},
    {"OpkrBatteryChargingControl", PERSISTENT},
    {"OpkrBatteryChargingMin", PERSISTENT},
    {"OpkrBatteryChargingMax", PERSISTENT},
    {"LeftCurvOffsetAdj", PERSISTENT},
    {"RightCurvOffsetAdj", PERSISTENT},
    {"DebugUi1", PERSISTENT},
    {"DebugUi2", PERSISTENT},
    {"DebugUi3", PERSISTENT},
    {"LongLogDisplay", PERSISTENT},
    {"OpkrBlindSpotDetect", PERSISTENT},
    {"OpkrMaxAngleLimit", PERSISTENT},
    {"OpkrSteerMethod", PERSISTENT},
    {"OpkrMaxSteeringAngle", PERSISTENT},
    {"OpkrMaxDriverAngleWait", PERSISTENT},
    {"OpkrMaxSteerAngleWait", PERSISTENT},
    {"OpkrDriverAngleWait", PERSISTENT},
    {"OpkrSpeedLimitOffset", PERSISTENT},
    {"OpkrLiveSteerRatio", PERSISTENT},
    {"OpkrVariableSteerMax", PERSISTENT},
    {"OpkrVariableSteerDelta", PERSISTENT},
    {"FingerprintTwoSet", PERSISTENT},
    {"OpkrDrivingRecord", PERSISTENT},
    {"OpkrTurnSteeringDisable", PERSISTENT},
    {"CarModel", PERSISTENT},
    {"OpkrHotspotOnBoot", PERSISTENT},
    {"OpkrSSHLegacy", PERSISTENT},
    {"CruiseOverMaxSpeed", PERSISTENT},
    {"JustDoGearD", PERSISTENT},
    {"LanelessMode", PERSISTENT},
    {"ComIssueGone", PERSISTENT},
    {"MaxSteer", PERSISTENT},
    {"MaxRTDelta", PERSISTENT},
    {"MaxRateUp", PERSISTENT},
    {"MaxRateDown", PERSISTENT},
    {"SteerThreshold", PERSISTENT},
    {"RecordingCount", PERSISTENT},
    {"RecordingQuality", PERSISTENT},
    {"CruiseGapAdjust", PERSISTENT},
    {"AutoEnable", PERSISTENT},
    {"AutoEnableSpeed", PERSISTENT},
    {"CruiseAutoRes", PERSISTENT},
    {"AutoResOption", PERSISTENT},
    {"AutoResCondition", PERSISTENT},
    {"OpkrMonitoringMode", PERSISTENT},
    {"OpkrMonitorEyesThreshold", PERSISTENT},
    {"OpkrMonitorNormalEyesThreshold", PERSISTENT},
    {"OpkrMonitorBlinkThreshold", PERSISTENT},
    {"UFCModeEnabled", PERSISTENT},
    {"CommaStockUI", PERSISTENT},
    {"OpkrEnableUploader", PERSISTENT},
    {"OpkrMapEnable", CLEAR_ON_MANAGER_START},
    {"WhitePandaSupport", PERSISTENT},
    {"SteerWarningFix", PERSISTENT},
    {"OpkrRunNaviOnBoot", PERSISTENT},
    {"CruiseGap1", PERSISTENT},
    {"CruiseGap2", PERSISTENT},
    {"CruiseGap3", PERSISTENT},
    {"CruiseGap4", PERSISTENT},
    {"DynamicTRGap", PERSISTENT},
    {"CustomTREnabled", PERSISTENT},
    {"DynamicTRSpd", PERSISTENT},
    {"DynamicTRSet", PERSISTENT},
    {"OpkrBattLess", PERSISTENT},
    {"LCTimingFactorUD", PERSISTENT},
    {"LCTimingFactor30", PERSISTENT},
    {"LCTimingFactor60", PERSISTENT},
    {"LCTimingFactor80", PERSISTENT},
    {"LCTimingFactor110", PERSISTENT},
    {"OpkrUIBrightnessOff", PERSISTENT},
    {"LCTimingFactorEnable", PERSISTENT},
    {"SafetyCamDecelDistGain", PERSISTENT},
    {"OpkrLiveTunePanelEnable", PERSISTENT},
    {"TopTextView", PERSISTENT},
    {"RadarLongHelper", PERSISTENT},
    {"GitPullOnBoot", PERSISTENT},
    {"LiveSteerRatioPercent", PERSISTENT},
    {"StoppingDistAdj", PERSISTENT},
    {"ShowError", PERSISTENT},
    {"CommaLong", PERSISTENT},
    {"AutoResLimitTime", PERSISTENT},
    {"VCurvSpeedC", PERSISTENT},
    {"VCurvSpeedT", PERSISTENT},
    {"VCurvSpeedCMPH", PERSISTENT},
    {"VCurvSpeedTMPH", PERSISTENT},
    {"OCurvSpeedC", PERSISTENT},
    {"OCurvSpeedT", PERSISTENT},
    {"OSMCustomSpeedLimitC", PERSISTENT},
    {"OSMCustomSpeedLimitT", PERSISTENT},
    {"StockNaviSpeedEnabled", PERSISTENT},
    {"MapboxEnabled", PERSISTENT},
    {"GoogleMapEnabled", PERSISTENT},
    {"dp_mapbox_gmap_key", PERSISTENT},
    {"dp_mapbox_token_pk", PERSISTENT},
    {"dp_mapbox_token_sk", PERSISTENT},
    {"dp_atl", PERSISTENT},
    {"OPKRNaviSelect", PERSISTENT},
    {"OPKRTimeZone", PERSISTENT},
    {"E2ELong", PERSISTENT},
    {"OSMEnable", PERSISTENT},
    {"OSMSpeedLimitEnable", PERSISTENT},
    {"OPKRServer", PERSISTENT},
    {"OPKRServerAPI", PERSISTENT},
    {"OPKRMapboxStyleSelect", PERSISTENT},
    {"MapboxStyleCustom", PERSISTENT},
    {"IgnoreCANErroronISG", PERSISTENT},
    {"RESCountatStandstill", PERSISTENT},
    {"OpkrSpeedLimitOffsetOption", PERSISTENT},
    {"OpkrSpeedLimitSignType", PERSISTENT},
    {"StockLKASEnabled", PERSISTENT},
    {"SpeedLimitDecelOff", CLEAR_ON_MANAGER_START},
    {"CurvDecelOption", PERSISTENT},
    {"FCA11Message", PERSISTENT},
    {"StandstillResumeAlt", PERSISTENT},
    {"AutoRESDelay", PERSISTENT},
    {"UseRadarTrack", PERSISTENT},
    {"RadarDisable", PERSISTENT},
    {"DesiredCurvatureLimit", PERSISTENT},
    {"C2WithCommaPower", PERSISTENT},
    {"RoutineDriveOn", PERSISTENT},
    {"RoutineDriveOption", PERSISTENT},
    {"RoadList", PERSISTENT},
    {"LaneWidth", PERSISTENT},
    {"SpdLaneWidthSpd", PERSISTENT},
    {"SpdLaneWidthSet", PERSISTENT},
    {"CloseToRoadEdge", PERSISTENT},
    {"LeftEdgeOffset", PERSISTENT},
    {"RightEdgeOffset", PERSISTENT},
    {"AvoidLKASFaultEnabled", PERSISTENT},
    {"AvoidLKASFaultMaxAngle", PERSISTENT},
    {"AvoidLKASFaultMaxFrame", PERSISTENT},
    {"AvoidLKASFaultBeyond", PERSISTENT},
    {"UseStockDecelOnSS", PERSISTENT},
    {"AnimatedRPM", PERSISTENT},
    {"AnimatedRPMMax", PERSISTENT},
    {"ShowStopLine", PERSISTENT},
    {"NoSmartMDPS", PERSISTENT},
    {"UserSpecificFeature", PERSISTENT},
    {"OpkrWakeUp", CLEAR_ON_MANAGER_START},
    {"MultipleLateralUse", PERSISTENT},
    {"MultipleLateralOpS", PERSISTENT},
    {"MultipleLateralSpd", PERSISTENT},
    {"MultipleLateralOpA", PERSISTENT},
    {"MultipleLateralAng", PERSISTENT},
    {"OnRoadRefresh", CLEAR_ON_MANAGER_START},
    {"StoppingDist", PERSISTENT},
    {"SpeedCameraOffset", PERSISTENT},
    {"HoldForSetting", PERSISTENT},
    {"GitCommits", CLEAR_ON_MANAGER_START},
    {"RTShield", PERSISTENT},
    {"OSMOfflineUse", PERSISTENT},
    {"StopAtStopSign", PERSISTENT},
    {"VarCruiseSpeedFactor", PERSISTENT},
    {"LanguageSetting", PERSISTENT},
    {"OPKRSpeedBump", PERSISTENT},
    {"OPKREarlyStop", PERSISTENT},
    {"ExternalDeviceIP", PERSISTENT},
    {"ExternalDeviceIPNow", CLEAR_ON_MANAGER_START},
    {"DoNotDisturbMode", PERSISTENT},
    {"DepartChimeAtResume", PERSISTENT},
    {"CruiseGapBySpdOn", PERSISTENT},
    {"CruiseGapBySpdSpd", PERSISTENT},
    {"CruiseGapBySpdGap", PERSISTENT},
    {"CruiseSetwithRoadLimitSpeedEnabled", PERSISTENT},
    {"CruiseSetwithRoadLimitSpeedOffset", PERSISTENT},
    {"OPKRDebug", PERSISTENT},
    {"SetSpeedFive", PERSISTENT},
};

} // namespace

Params::Params(const std::string &path) {
  static std::string default_param_path = ensure_params_path();
  params_path = path.empty() ? default_param_path : ensure_params_path(path);
}

bool Params::checkKey(const std::string &key) {
  return keys.find(key) != keys.end();
}

ParamKeyType Params::getKeyType(const std::string &key) {
  return static_cast<ParamKeyType>(keys[key]);
}

int Params::put(const char* key, const char* value, size_t value_size) {
  // Information about safely and atomically writing a file: https://lwn.net/Articles/457667/
  // 1) Create temp file
  // 2) Write data to temp file
  // 3) fsync() the temp file
  // 4) rename the temp file to the real name
  // 5) fsync() the containing directory
  std::string tmp_path = params_path + "/.tmp_value_XXXXXX";
  int tmp_fd = mkstemp((char*)tmp_path.c_str());
  if (tmp_fd < 0) return -1;

  int result = -1;
  do {
    // Write value to temp.
    ssize_t bytes_written = HANDLE_EINTR(write(tmp_fd, value, value_size));
    if (bytes_written < 0 || (size_t)bytes_written != value_size) {
      result = -20;
      break;
    }

    // fsync to force persist the changes.
    if ((result = fsync(tmp_fd)) < 0) break;

    FileLock file_lock(params_path + "/.lock");

    // Move temp into place.
    if ((result = rename(tmp_path.c_str(), getParamPath(key).c_str())) < 0) break;

    // fsync parent directory
    result = fsync_dir(getParamPath());
  } while (false);

  close(tmp_fd);
  ::unlink(tmp_path.c_str());
  return result;
}

int Params::remove(const std::string &key) {
  FileLock file_lock(params_path + "/.lock");
  int result = unlink(getParamPath(key).c_str());
  if (result != 0) {
    return result;
  }
  return fsync_dir(getParamPath());
}

std::string Params::get(const std::string &key, bool block) {
  if (!block) {
    return util::read_file(getParamPath(key));
  } else {
    // blocking read until successful
    params_do_exit = 0;
    void (*prev_handler_sigint)(int) = std::signal(SIGINT, params_sig_handler);
    void (*prev_handler_sigterm)(int) = std::signal(SIGTERM, params_sig_handler);

    std::string value;
    while (!params_do_exit) {
      if (value = util::read_file(getParamPath(key)); !value.empty()) {
        break;
      }
      util::sleep_for(100);  // 0.1 s
    }

    std::signal(SIGINT, prev_handler_sigint);
    std::signal(SIGTERM, prev_handler_sigterm);
    return value;
  }
}

int Params::getInt(const std::string &key, int fallback) {
  const std::string value = get(key);
  if (value.empty()) {
    return fallback;
  }

  char *end = nullptr;
  errno = 0;
  const long parsed = std::strtol(value.c_str(), &end, 10);
  const bool valid_number = errno != ERANGE && end != value.c_str() &&
                            parsed >= std::numeric_limits<int>::min() &&
                            parsed <= std::numeric_limits<int>::max();
  const char *limit = value.c_str() + value.size();
  while (end != limit && std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }
  if (!valid_number || end != limit) {
    LOGW("Invalid integer parameter %s, using default %d", key.c_str(), fallback);
    return fallback;
  }
  return static_cast<int>(parsed);
}

std::map<std::string, std::string> Params::readAll() {
  FileLock file_lock(params_path + "/.lock");
  return util::read_files_in_dir(getParamPath());
}

void Params::clearAll(ParamKeyType key_type) {
  FileLock file_lock(params_path + "/.lock");

  std::string path;
  for (auto &[key, type] : keys) {
    if (type & key_type) {
      unlink(getParamPath(key).c_str());
    }
  }

  fsync_dir(getParamPath());
}
