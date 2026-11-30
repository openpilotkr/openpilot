#include <sys/time.h>
#include <sys/resource.h>

#include <log/logger.h>
#include <log/logprint.h>

#include "cereal/messaging/messaging.h"
#include "selfdrive/common/util.h"
#include "selfdrive/common/timing.h"
#include "selfdrive/common/params.h"

#include <algorithm>
#include <memory>
#include <sstream>
#include <string>
#include <cmath>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>

// atom
typedef struct LiveNaviDataResult {
      int speedLimit = 0;  // int;
      float safetyDistance = 0;  // Float32;
      int safetySign = 0;    // int;
      int safetySignCam = 0;    // int;
      float roadCurvature = 0;    // Float32;
      int turnInfo = 0;    // int;
      float distanceToTurn = 0;    // Float32;
      //bool  mapValid;    // bool;
      //int  mapEnable;    // bool;
      long  tv_sec = 0;
      long  tv_nsec = 0;
      int roadLimitSpeed = 0;  // int;
      std::string roadName = "";

      int waze_AlertId = 0;
      int waze_AlertDistance = 0;
      int waze_RoadSpeedLimit = 0;
      std::string waze_RoadName = "";
      int waze_NavSign = 0;
      int waze_NavDistance = 0;
      int waze_CurrentSpeed = 0;
      std::string waze_AlertType = "";

      std::string opkr_0 = "";
      std::string opkr_1 = "";
      std::string opkr_2 = "";
      std::string opkr_3 = "";
      std::string opkr_4 = "";
      std::string opkr_5 = "";
      std::string opkr_6 = "";
      std::string opkr_7 = "";
      std::string opkr_8 = "";
      std::string opkr_9 = "";
} LiveNaviDataResult;


static bool is_inavi_camera(int sign) {
  switch (sign) {
    case 1:  // Speed camera.
    case 2:  // Speed and red light camera.
    case 6:  // Mobile speed camera.
    case 11: // Average speed zone entry.
    case 12: // Average speed zone exit.
    case 15: // Box camera.
      return true;
    default:
      return false;
  }
}

struct InaviAlert {
  int camera = 0;
  float distance = 0;
  int limit = 0;
  float bump_distance = 0;

  bool active() const { return camera != 0 || bump_distance > 0; }
};

static InaviAlert parse_inavi_alert(const char *message) {
  InaviAlert alert;
  int sign = 0, distance = 0, limit = 0, section_time, consumed = 0;
  long long event_id;
  if (std::sscanf(message, "v1 primary=%5d,%6d,%4d,%6d,%11lld%n",
                  &sign, &distance, &limit, &section_time, &event_id, &consumed) == 5) {
    const char end = message[consumed];
    if (end != '\0' && end != ' ' && end != '\n') return {};

    // The in-app distance formatter uses meters and divides by 1000 for km.
    if (is_inavi_camera(sign) && distance > 0 && distance <= 50000 &&
        limit >= 20 && limit <= 150) {
      alert.camera = sign;
      alert.distance = distance;
      alert.limit = limit;
    } else if (sign == 107 && distance > 0 && distance <= 1000) {
      alert.bump_distance = distance;
    }
  } else {
    if (std::strncmp(message, "v1 ", 3) != 0) return {};
    consumed = 3;
  }

  int secondary_end = 0;
  if (std::sscanf(message + consumed, " secondary=%5d,%6d%n", &sign, &distance, &secondary_end) == 2 &&
      (message[consumed + secondary_end] == '\0' || message[consumed + secondary_end] == '\n') &&
      sign == 107 && distance > 0 && distance <= 1000) {
    alert.bump_distance = alert.bump_distance > 0 ? std::min(alert.bump_distance, float(distance)) : distance;
  }
  return alert;
}

static void advance_inavi_distances(InaviAlert &alert, float speed, uint64_t previous, uint64_t now, uint64_t projection_end) {
  const uint64_t end = std::min(now, projection_end);
  if (end <= previous) return;
  const float travelled = speed * (end - previous) * 1e-9;
  // Only a new guide sample can tell us that the alert was passed or cancelled.
  if (alert.distance > 0) alert.distance = std::max(1.0f, alert.distance - travelled);
  if (alert.bump_distance > 0) alert.bump_distance = std::max(1.0f, alert.bump_distance - travelled);
}

struct NaverAlert {
  int camera_distance = 0;
  int camera_limit = 0;
  int bump_distance = 0;
};

static NaverAlert parse_naver_alert(const char *message) {
  NaverAlert alert;
  std::istringstream input(message);
  std::string guide, count, entry;
  if (!(input >> guide >> count) || guide != "guide" || count.compare(0, 13, "safety_count=") != 0) return {};

  int accepted = 0;
  while (accepted++ < 8 && input >> entry) {
    char type[24];
    int distance, limit = 0, consumed = 0;
    if (std::sscanf(entry.c_str(), "%23[a-zA-Z]=%6d%n", type, &distance, &consumed) != 2 || distance <= 0) continue;
    if (entry[consumed] == ',') {
      int end = 0;
      if (std::sscanf(entry.c_str() + consumed, ",%4d%n", &limit, &end) != 1) continue;
      consumed += end;
    }
    if (entry[consumed] != '\0') continue;
    if (std::strcmp(type, "SpeedBump") == 0 && distance <= 1000 &&
        (alert.bump_distance == 0 || distance < alert.bump_distance)) {
      alert.bump_distance = distance;
    } else if ((std::strcmp(type, "SpeedCam") == 0 || std::strcmp(type, "SectionSpeedCam") == 0) &&
               distance <= 50000 && (alert.camera_distance == 0 || distance < alert.camera_distance)) {
      alert.camera_distance = distance;
      alert.camera_limit = limit >= 10 && limit <= 150 ? limit : 0;
    }
  }
  return alert;
}

static bool is_navigation_process(int pid, const char *package) {
  if (pid <= 0) return false;
  std::ifstream cmdline("/proc/" + std::to_string(pid) + "/cmdline");
  std::string name;
  return std::getline(cmdline, name, '\0') && name == package;
}

static float inavi_travel_speed(const SubMaster &sm, uint64_t now) {
  const auto fresh = [&sm, now](const char *service, uint64_t max_age) {
    const auto received = sm.rcv_time(service);
    return received > 0 && received <= now && now - received <= max_age && sm.valid(service);
  };
  float speed = 0;
  if (fresh("carState", 250000000ULL)) {
    auto car = sm["carState"].getCarState();
    speed = car.getCanValid() ? car.getVEgo() : 0;
  } else if (fresh("deviceState", 2000000000ULL) && !sm["deviceState"].getDeviceState().getStarted() &&
             fresh("gpsLocationExternal", 1500000000ULL)) {
    const auto gps = sm["gpsLocationExternal"].getGpsLocationExternal();
    if (gps.getFlags() & 1) speed = gps.getSpeed();
  }
  return std::isfinite(speed) && speed >= 0 && speed <= 100 ? speed : 0;
}

static void publish_inavi(PubMaster &pm, const InaviAlert &alert, uint64_t timestamp) {
  MessageBuilder msg;
  auto data = msg.initEvent().initLiveNaviData();
  data.setSpeedLimit(alert.limit);
  data.setSafetySignCam(alert.camera);
  data.setSafetySign(alert.bump_distance > 0 ? 107 : 0);
  data.setSafetyDistance(alert.camera ? alert.distance : alert.bump_distance);
  data.setSpeedBumpDistance(alert.bump_distance);
  data.setTs(timestamp);
  pm.send("liveNaviData", msg);
}

int main() {
  setpriority(PRIO_PROCESS, 0, -15);
  long  nDelta_nsec = 0;
  long  tv_nsec;
  float tv_nsec2;
  bool  sBump = false;
  int   naviSel = Params().getInt("OPKRNaviSelect", 2);
  bool  OPKR_Debug = Params().getBool("OPKRDebug");
  bool  is_metric = Params().getBool("IsMetric");

	char str[20];
	int num = 0;

  ExitHandler do_exit;
  PubMaster pm({"liveNaviData"});
  LiveNaviDataResult res;
  constexpr uint64_t inavi_freshness_ns = 3000000000ULL;
  constexpr uint64_t inavi_projection_ns = 750000000ULL;
  constexpr int inavi_log_poll_ms = 200;
  constexpr int inavi_distance_update_ms = 50;
  uint64_t next_inavi_log_poll = 0;
  uint64_t last_naver_log_ns = 0;
  std::unique_ptr<SubMaster> motion;
  if (naviSel == 2) {
    motion.reset(new SubMaster({"carState", "deviceState", "gpsLocationExternal"}));
  }
  InaviAlert inavi_alert;
  uint64_t inavi_log_ns = 0, inavi_sample_ns = 0, inavi_tick_ns = 0;

  log_time last_log_time = {};
  logger_list *logger_list = android_logger_list_alloc(ANDROID_LOG_RDONLY | ANDROID_LOG_NONBLOCK, 0, 0);

  while (!do_exit) {
    const uint64_t loop_time = nanos_since_boot();
    if (!motion || loop_time >= next_inavi_log_poll) {
      if (!logger_list) {
        logger_list = android_logger_list_alloc_time(ANDROID_LOG_RDONLY | ANDROID_LOG_NONBLOCK, last_log_time, 0);
      }
      assert(logger_list);
      struct logger *main_logger = android_logger_open(logger_list, LOG_ID_MAIN);
      assert(main_logger);
      next_inavi_log_poll = loop_time + inavi_log_poll_ms * 1000000ULL;
    }
   // struct logger *radio_logger = android_logger_open(logger_list, LOG_ID_RADIO);
   // assert(radio_logger);
   // struct logger *system_logger = android_logger_open(logger_list, LOG_ID_SYSTEM);
   // assert(system_logger);
   // struct logger *crash_logger = android_logger_open(logger_list, LOG_ID_CRASH);
   // assert(crash_logger);
   // struct logger *kernel_logger = android_logger_open(logger_list, (log_id_t)5); // LOG_ID_KERNEL
   // assert(kernel_logger);

    bool inavi_received = false;
    while (logger_list && !do_exit) {
      log_msg log_msg;
      int err = android_logger_list_read(logger_list, &log_msg);
      if (err <= 0) break;

      AndroidLogEntry entry;
      err = android_log_processLogBuffer(&log_msg.entry_v1, &entry);
      if (err < 0) continue;
      last_log_time.tv_sec = entry.tv_sec;
      last_log_time.tv_nsec = entry.tv_nsec;

      if (naviSel == 6) {
        if (std::strcmp(entry.tag, "OPKR_NAVER_GUIDE") == 0 &&
            is_navigation_process(entry.pid, "com.nhn.android.nmap")) {
          const auto now = std::time(nullptr);
          const uint64_t log_ns = entry.tv_sec * 1000000000ULL + entry.tv_nsec;
          if (log_ns != last_naver_log_ns && entry.tv_sec <= now && now - entry.tv_sec < 3) {
            last_naver_log_ns = log_ns;
            const auto alert = parse_naver_alert(entry.message);
            MessageBuilder msg;
            auto data = msg.initEvent().initLiveNaviData();
            data.setNaverCameraDistance(alert.camera_distance);
            data.setNaverCameraSpeedLimit(alert.camera_limit);
            data.setNaverSpeedBumpDistance(alert.bump_distance);
            pm.send("liveNaviData", msg);
          }
        }
        continue;
      }

      if (motion) {
        if (std::strcmp(entry.tag, "OPKR_INAVI_PROBE") != 0) continue;
        timespec wall_time;
        clock_gettime(CLOCK_REALTIME, &wall_time);
        const uint64_t wall_ns = wall_time.tv_sec * 1000000000ULL + wall_time.tv_nsec;
        const uint64_t log_ns = entry.tv_sec * 1000000000ULL + entry.tv_nsec;
        if (log_ns == inavi_log_ns || log_ns > wall_ns ||
            wall_ns - log_ns >= inavi_freshness_ns || !is_navigation_process(entry.pid, "com.thinkware.inaviair")) continue;

        inavi_alert = parse_inavi_alert(entry.message);
        inavi_log_ns = log_ns;
        inavi_tick_ns = nanos_since_boot();
        inavi_sample_ns = inavi_tick_ns - std::min(inavi_tick_ns, wall_ns - log_ns);
        inavi_received = true;
        continue;
      }

      tv_nsec2 = entry.tv_nsec / 1000000;
      tv_nsec =  entry.tv_sec * 1000ULL + long(tv_nsec2); // per 1000 = 1s

      MessageBuilder msg;
      auto framed = msg.initEvent().initLiveNaviData();

   //  opkrspdlimit, opkrspddist, opkrsigntype, opkrcurveangle, opkrremaintime, opkradasicontype, opkraveragespd

      // code based from atom
      nDelta_nsec = tv_nsec - res.tv_nsec;
      //nDelta = entry.tv_sec - res.tv_sec;

      if (OPKR_Debug)
      {
        res.tv_sec = entry.tv_sec;
        res.tv_nsec = tv_nsec;
        if( strcmp( entry.tag, "opkr0" ) == 0 ) {
          res.opkr_0 = entry.message;
        } else if ( strcmp( entry.tag, "opkr1" ) == 0 ) {
          res.opkr_1 = entry.message;
        } else if ( strcmp( entry.tag, "opkr2" ) == 0 ) {
          res.opkr_2 = entry.message;
        } else if ( strcmp( entry.tag, "opkr3" ) == 0 ) {
          res.opkr_3 = entry.message;
        } else if ( strcmp( entry.tag, "opkr4" ) == 0 ) {
          res.opkr_4 = entry.message;
        } else if ( strcmp( entry.tag, "opkr5" ) == 0 ) {
          res.opkr_5 = entry.message;
        } else if ( strcmp( entry.tag, "opkr6" ) == 0 ) {
          res.opkr_6 = entry.message;
        } else if ( strcmp( entry.tag, "opkr7" ) == 0 ) {
          res.opkr_7 = entry.message;
        } else if ( strcmp( entry.tag, "opkr8" ) == 0 ) {
          res.opkr_8 = entry.message;
        } else if ( strcmp( entry.tag, "opkr9" ) == 0 ) {
          res.opkr_9 = entry.message;
        }
      }
      if (naviSel == 3) {
        if( strcmp( entry.tag, "opkrwazereportid" ) == 0 ) {
          res.waze_AlertType = entry.message;
          std::string opkr_log_msg = entry.message;
          std::size_t found1=opkr_log_msg.find("icon_report_speedlimit");
          std::size_t found2=opkr_log_msg.find("icon_report_camera");
          std::size_t found3=opkr_log_msg.find("icon_report_speedcam");
          std::size_t found4=opkr_log_msg.find("icon_report_police");
          std::size_t found5=opkr_log_msg.find("icon_report_hazard");
          std::size_t found6=opkr_log_msg.find("icon_report_traffic");
          if (found1!=std::string::npos) {
            res.waze_AlertId = 1;
          } else if (found2!=std::string::npos) {
            res.waze_AlertId = 1;
          } else if (found3!=std::string::npos) {
            res.waze_AlertId = 1;
          } else if (found4!=std::string::npos) {
            res.waze_AlertId = 2;
          } else if (found5!=std::string::npos) {
            res.waze_AlertId = 3;
          } else if (found6!=std::string::npos) {
            res.waze_AlertId = 4;
          }
        } else if( strcmp( entry.tag, "opkrwazealertdist" ) == 0 ) {
          std::string opkr_log_msg2 = entry.message;
          for(int i=0; i<20; i++) str[i] = 'a';
          num = 0;
          strcpy(str, opkr_log_msg2.c_str());
          for(int i=0; i<strlen(str); i++){
            if(str[i] > 47 && str[i] < 58) num = num*10 + str[i]-48;		
        	}
          res.waze_AlertDistance = num;
          res.tv_sec = entry.tv_sec;
          res.tv_nsec = tv_nsec;
        } else if( strcmp( entry.tag, "opkrwazeroadspdlimit" ) == 0 ) {
          std::string opkr_log_msg3 = entry.message;
          if (opkr_log_msg3 == "-1") {
            res.waze_RoadSpeedLimit = 0;
          } else if (opkr_log_msg3 == "") {
            res.waze_RoadSpeedLimit = 0;
          } else {
            res.waze_RoadSpeedLimit = atoi( entry.message );
          }
        } else if( strcmp( entry.tag, "opkrwazecurrentspd" ) == 0 ) {
          res.waze_CurrentSpeed = atoi( entry.message );
        } else if( strcmp( entry.tag, "opkrwazeroadname" ) == 0 ) {
          res.waze_RoadName = entry.message;
        } else if( strcmp( entry.tag, "opkrwazenavsign" ) == 0 ) {
          res.waze_NavSign = atoi( entry.message );
        } else if( strcmp( entry.tag, "opkrwazenavdist" ) == 0 ) {
          res.waze_NavDistance = atoi( entry.message );
        } else if( nDelta_nsec > 10000 ) {
          res.tv_sec = entry.tv_sec;
          res.tv_nsec = tv_nsec;
          res.waze_AlertId = 0;
          res.waze_AlertType = "";
          res.waze_AlertDistance = 0;
        }
      }
      else if( strcmp( entry.tag, "opkrspddist" ) == 0 )
      {
        res.tv_sec = entry.tv_sec;
        res.tv_nsec = tv_nsec;
        res.safetyDistance = atoi( entry.message );
      }
      else if( strcmp( entry.tag, "opkrspdlimit" ) == 0 )
      {
        res.speedLimit = atoi( entry.message );
      }
      else if( strcmp( entry.tag, "opkrsigntype" ) == 0 )
      {
        res.tv_sec = entry.tv_sec;
        res.tv_nsec = tv_nsec;
        res.safetySignCam = atoi( entry.message );
        if (res.safetySignCam == 124 && naviSel == 1) {
          sBump = true;
        }
      }
      else if( strcmp( entry.tag, "opkrroadsigntype" ) == 0 )
      {
        res.safetySign = atoi( entry.message );
      }
      else if( strcmp( entry.tag, "opkrroadlimitspd" ) == 0 )
      {
        res.roadLimitSpeed = atoi( entry.message );
      }
      else if( strcmp( entry.tag, "opkrroadname" ) == 0 )
      {
        res.roadName = entry.message;
      }
      else if( naviSel == 1 && (res.safetyDistance > 1 && res.safetyDistance < 60) && (strcmp( entry.tag, "AudioFlinger" ) == 0) )  //   msm8974_platform
      {
        res.safetyDistance = 0;
        res.speedLimit = 0;
        res.safetySignCam = 0;
      }
      else if( strcmp( entry.tag, "opkrturninfo" ) == 0 )
      {
        res.turnInfo = atoi( entry.message );
      }
      else if( strcmp( entry.tag, "opkrdistancetoturn" ) == 0 )
      {
        res.distanceToTurn = atoi( entry.message );
      }

      else if( nDelta_nsec > 5000 && naviSel == 1)
      {
        if (res.safetySignCam == 197 && res.safetyDistance < 100) {
          res.safetyDistance = 0;
          res.speedLimit = 0;
          res.safetySignCam = 0;
        }
        else if ( res.safetySignCam == 124 && (!sBump) )
        {
          res.safetySignCam = 0;
        }
        else if (res.safetySignCam != 0 && res.safetySignCam != 124 && res.safetyDistance < 50 && res.safetyDistance > 0)
        {
          res.safetyDistance = 0;
          res.speedLimit = 0;
          res.safetySignCam = 0;
        }
        else if( nDelta_nsec > 10000 )
        {
          res.tv_sec = entry.tv_sec;
          res.tv_nsec = tv_nsec;
          res.safetyDistance = 0;
          res.speedLimit = 0;
          res.safetySignCam = 0;
          // system("logcat -c &");
        }
      }

      framed.setSpeedLimit( res.speedLimit );  // int;
      framed.setSafetyDistance( res.safetyDistance );  // raw_target_speed_map_dist Float32;
      framed.setSafetySign( res.safetySign ); // int;
      framed.setSafetySignCam( res.safetySignCam ); // int;
      // framed.setRoadCurvature( res.roadCurvature ); // road_curvature Float32;
      framed.setTurnInfo( res.turnInfo );  // int;
      framed.setDistanceToTurn( res.distanceToTurn );  // Float32;
      framed.setRoadLimitSpeed( res.roadLimitSpeed );  // int;
      framed.setRoadName( res.roadName );  // str;
      framed.setTs( res.tv_sec );
      //framed.setMapEnable( res.mapEnable );
      //framed.setMapValid( res.mapValid );

      if (OPKR_Debug) {
        framed.setOpkr0( res.opkr_0 );
        framed.setOpkr1( res.opkr_1 );
        framed.setOpkr2( res.opkr_2 );
        framed.setOpkr3( res.opkr_3 );
        framed.setOpkr4( res.opkr_4 );
        framed.setOpkr5( res.opkr_5 );
        framed.setOpkr6( res.opkr_6 );
        framed.setOpkr7( res.opkr_7 );
        framed.setOpkr8( res.opkr_8 );
        framed.setOpkr9( res.opkr_9 );
      }
      if (naviSel == 3) {
        framed.setWazeAlertId( res.waze_AlertId );
        framed.setWazeAlertDistance( res.waze_AlertDistance );
        framed.setWazeAlertType( res.waze_AlertType );
        if (is_metric) {
          framed.setWazeRoadSpeedLimit( res.waze_RoadSpeedLimit );
        } else {
          framed.setWazeRoadSpeedLimit((int)round(res.waze_RoadSpeedLimit * 0.6214));
        }
        if (is_metric) {
          framed.setWazeCurrentSpeed( res.waze_CurrentSpeed );
        } else {
          framed.setWazeCurrentSpeed((int)round(res.waze_CurrentSpeed * 0.6214));
        }
        framed.setWazeRoadName( res.waze_RoadName );
        framed.setWazeNavSign( res.waze_NavSign );
        framed.setWazeNavDistance( res.waze_NavDistance );
      }

    /*
    iNavi Road signtype
    101 연속 커브
    102 추돌주의
    107 과속방지턱
    5 이동식
    105 낙석주의
    15 고정식
    10 합류
    9 과적단속
    111 철길건널목
    18 이벤트 발생
    203 녹색교통

    iNavi Cam signtype
    11, 12 구간단속
    6 이동식단속
    2 신호및속도단속
    1 안전속도
    3 신호위반단속
    4, 7 버스전용차로 단속
    5 교통량 측정
    8 주차위반 단속
    101 연속 커브
    15 박스형카메라
    16 스쿨존
    18 실버존
    118 야생동몰
    20 차선변경금지
    203 녹색교통
    204 미끄럼주의


    mappy signtype
    111 오른쪽 급커브
    112 왼쪽 급커브
    113 굽은도로
    118, 127 어린이보호구역
    122 좁아지는 도로
    124 과속방지턱
    129 주정차
    131 단속카메라(신호위반카메라)  
    135 고정식(버스단속구간)  - 호야
    150 경찰차(이동식단속구간)  - 호야
    165 구간단속
    195, 197 구간단속, 가변속도제한구간
    198 차선변경금지시작
    199 차선변경금지종료
    129 주정차금지구간
    123 철길건널목
    200 단속구간(고정형 이동식)
    231 단속(카메라, 신호위반)
    246 버스전용차로단속
    247 과적단속
    248 교통정보수집
    249 추월금지구간
    250 갓길단속
    251 적재불량단속
   */  


      pm.send("liveNaviData", msg);
    }

    if (motion) {
      motion->update(0);
      const uint64_t now = nanos_since_boot();
      if (inavi_alert.active() && now - inavi_sample_ns >= inavi_freshness_ns) {
        inavi_alert = {};
        inavi_received = true;
      }
      if (inavi_alert.active() && !inavi_received) {
        advance_inavi_distances(inavi_alert, inavi_travel_speed(*motion, now),
                                inavi_tick_ns, now, inavi_sample_ns + inavi_projection_ns);
      }
      if (inavi_received || inavi_alert.active()) publish_inavi(pm, inavi_alert, inavi_log_ns / 1000000000ULL);
      inavi_tick_ns = now;
    }

    if (logger_list) {
      android_logger_list_free(logger_list);
      logger_list = nullptr;
    }
    int sleep_ms = 500;
    if (motion) {
      const uint64_t now = nanos_since_boot();
      const bool projecting = inavi_alert.active() && now - inavi_sample_ns < inavi_projection_ns;
      const uint64_t until_poll_ns = next_inavi_log_poll > now ? next_inavi_log_poll - now : 0;
      const int until_poll_ms = (until_poll_ns + 999999ULL) / 1000000ULL;
      sleep_ms = projecting ? std::min(inavi_distance_update_ms, until_poll_ms) : until_poll_ms;
    }
    util::sleep_for(sleep_ms);
  }

  if (logger_list) {
    android_logger_list_free(logger_list);
  }

  return 0;
}
