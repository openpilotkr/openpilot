#include "selfdrive/ui/qt/onroad.h"

#include <QApplication>
#include <QDebug>
#include <QFileInfo>
#include <cmath>
#include <QLabel>
#include <QMouseEvent>
#include <QProcess>
#include <QSet>
#include <QVBoxLayout>

#include "selfdrive/common/timing.h"
#include "selfdrive/ui/paint.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/api.h"
#include "selfdrive/ui/qt/widgets/input.h"
#ifdef ENABLE_MAPS
#include "selfdrive/ui/qt/maps/map.h"
#endif

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(bdr_s);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  nvg = new NvgWindow(VISION_STREAM_RGB_ROAD, this);
  // Keep both halves of a camera tap or swipe in OnroadWindow.
  nvg->setAttribute(Qt::WA_TransparentForMouseEvents, true);

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addWidget(nvg, 1);
  if (Hardware::EON()) {
    inavi_split_spacer = new QWidget(split_wrapper);
    split->addWidget(inavi_split_spacer);
    inavi_split_spacer->hide();
  }

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  if (Hardware::EON()) {
    logger_hint = new QLabel(tr("CPU usage has stayed at 90% or higher.\nKeep driving logs on for debugging.\nOtherwise, turn them off when parked."), this);
    inavi_hint = new QLabel(tr("Showing the map increases CPU usage.\nKeep iNavi in the background while driving."), this);
    for (auto *hint : {logger_hint, inavi_hint}) {
      hint->setAttribute(Qt::WA_TransparentForMouseEvents, true);
      hint->setAlignment(Qt::AlignCenter);
      hint->setStyleSheet("font-size: 34px; color: white; background: rgba(20, 20, 20, 215); border-radius: 16px; padding: 12px;");
      hint->adjustSize();
      hint->hide();
    }
    error_report_button = new QPushButton(tr("Error details"), this);
    error_report_button->setFixedSize(500, 90);
    error_report_button->setStyleSheet("font-size: 44px; color: white; background: #373737; border-radius: 14px;");
    error_report_button->hide();
    connect(error_report_button, &QPushButton::clicked, this, [this] {
      const auto &s = QUIState::ui_state;
      if (!s.scene.started || !C2ReportDialog::canOpenDiagnostics(s) || error_report_kind.isEmpty()) return;
      C2ReportDialog dialog(error_report_kind, error_report_message, this);
      dialog.exec();
    });
    hud_preview_bar = new QWidget(this);
    hud_preview_bar->setObjectName("hudPreviewBar");
    hud_preview_bar->setStyleSheet(R"(
      #hudPreviewBar { background-color: #202020; border-radius: 16px; }
      QComboBox, QPushButton {
        color: white; background-color: #393939; border: 0; border-radius: 10px;
        font-size: 31px; padding: 8px 14px;
      }
      QPushButton:checked { background-color: #385A49; }
      QComboBox QAbstractItemView { background-color: #282828; color: white; font-size: 31px; }
    )");
    auto *layout = new QHBoxLayout(hud_preview_bar);
    layout->setContentsMargins(12, 12, 12, 12);
    layout->setSpacing(8);
    hud_preview_choices = new QComboBox(hud_preview_bar);
    hud_preview_choices->setFixedSize(325, 68);
    hud_preview_choices->setMaxVisibleItems(8);
    const auto add = [this](const QString &name, HudPreview scenario) {
      hud_preview_choices->addItem(name, static_cast<int>(scenario));
    };
    add(tr("All indicators"), HudPreview::All);
    add(tr("Road speed limit"), HudPreview::RoadLimit);
    add(tr("Speed camera"), HudPreview::Camera);
    add(tr("Section camera"), HudPreview::Section);
    add(tr("Speed bump"), HudPreview::Bump);
    add(tr("Traffic signals"), HudPreview::Signals);
    add(tr("Navigation disconnected"), HudPreview::Disconnected);
    add(tr("Engaged steering"), HudPreview::WheelEngaged);
    add(tr("Standby steering"), HudPreview::WheelStandby);
    add(tr("Controls and recording"), HudPreview::Buttons);
    add(tr("Map and lane buttons"), HudPreview::MapButtons);
    add(tr("Auto hold"), HudPreview::AutoHold);
    add(tr("Gear P"), HudPreview::GearPark);
    add(tr("Gear R"), HudPreview::GearReverse);
    add(tr("Gear N"), HudPreview::GearNeutral);
    add(tr("Gear D"), HudPreview::GearDrive);
    add(tr("Gear M"), HudPreview::GearManual);
    add(tr("Gear B"), HudPreview::GearBrake);
    add(tr("Gear unavailable"), HudPreview::GearUnknown);
    auto *logs = new QPushButton(tr("Logs"), hud_preview_bar);
    auto *buttons = new QPushButton(tr("Buttons"), hud_preview_bar);
    auto *close = new QPushButton(tr("Close"), hud_preview_bar);
    for (auto *button : {logs, buttons, close}) button->setFixedSize(126, 68);
    logs->setCheckable(true);
    buttons->setCheckable(true);
    layout->addWidget(hud_preview_choices);
    layout->addWidget(logs);
    layout->addWidget(buttons);
    layout->addWidget(close);
    hud_preview_logs = logs;
    hud_preview_buttons = buttons;
    hud_preview_bar->hide();

    connect(hud_preview_choices, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
      auto &state = QUIState::ui_state;
      if (state.hud_preview == HudPreview::None || !state.canPreviewHud()) return;
      state.hud_preview = static_cast<HudPreview>(hud_preview_choices->itemData(index).toInt());
      nvg->update();
    });
    connect(logs, &QPushButton::toggled, this, [this](bool checked) {
      QUIState::ui_state.hud_preview_logs = checked;
      nvg->update();
    });
    connect(buttons, &QPushButton::toggled, this, [this](bool checked) {
      QUIState::ui_state.hud_preview_buttons = checked;
      nvg->update();
    });
    connect(close, &QPushButton::clicked, this, &OnroadWindow::closeHudPreview);
  }

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(this, &OnroadWindow::updateStateSignal, this, &OnroadWindow::updateState);
  QObject::connect(this, &OnroadWindow::offroadTransitionSignal, this, &OnroadWindow::offroadTransition);
}

bool OnroadWindow::showHudPreview() {
  auto &state = QUIState::ui_state;
  if (!hud_preview_bar || !state.canPreviewHud() || Params().getBool("IsOpenpilotViewEnabled")) return false;
  hud_preview_choices->setCurrentIndex(0);
  hud_preview_logs->setChecked(false);
  hud_preview_buttons->setChecked(true);
  state.hud_preview = HudPreview::All;
  alerts->updateAlert({}, bg);
  positionHudPreviewBar();
  hud_preview_bar->show();
  hud_preview_bar->raise();
  nvg->update();
  return true;
}

void OnroadWindow::closeHudPreview() {
  auto &state = QUIState::ui_state;
  if (state.hud_preview == HudPreview::None) return;
  state.hud_preview = HudPreview::None;
  stopInaviSession();
  hud_preview_bar->hide();
  nvg->update();
  emit hudPreviewClosed();
}

void OnroadWindow::positionHudPreviewBar() {
  if (!hud_preview_bar) return;
  hud_preview_bar->adjustSize();
  const bool split_visible = inavi_split_spacer && !inavi_split_spacer->isHidden();
  const int bar_center = split_visible ? width() / 4 : width() / 2;
  hud_preview_bar->move(bar_center - hud_preview_bar->width() / 2,
                        height() - hud_preview_bar->height() - (split_visible ? 170 : 18));
}

void OnroadWindow::resizeEvent(QResizeEvent *event) {
  QWidget::resizeEvent(event);
  positionHudPreviewBar();
  if (error_report_button) error_report_button->move((width() - error_report_button->width()) / 2, 35);
  if (inavi_split_spacer) inavi_split_spacer->setFixedWidth(qMax(0, (width() - 2 * bdr_s) / 2));
}

bool OnroadWindow::canShowInaviSplit(const UIState &s) const {
  if (!inavi_split_spacer || s.scene.navi_select != 2 || isMapVisible()) return false;
  return s.hud_preview != HudPreview::None ? s.canPreviewHud() : s.scene.started;
}

bool OnroadWindow::handleInaviSplitTap(QMouseEvent *event) {
  auto &state = QUIState::ui_state;
  if (!canShowInaviSplit(state) || geometry().x() > 0) return false;
  if (!inavi_stop_requested && (inavi_split_spacer->isHidden() || event->x() < width() / 2)) {
    inavi_split_requested = !inavi_split_requested;
    if (!inavi_split_requested && state.hud_preview == HudPreview::None) emit inaviSidebarRequested();
    updateInaviSplit();
  }
  event->accept();
  return true;
}

void OnroadWindow::stopInaviSession() {
  inavi_split_requested = false;
  if (inavi_session_active) inavi_stop_requested = true;
  updateInaviSplit();
}

void OnroadWindow::updateInaviViewport() {
  if (!inavi_split_spacer) return;
  const bool show = !inavi_stop_requested && (inavi_split_requested || inavi_split_open);
  QUIState::ui_state.inavi_split_active = show;
  nvg->setInaviSplitVisible(show);
  if (inavi_split_spacer->isHidden() == show) {
    inavi_split_spacer->setVisible(show);
    positionHudPreviewBar();
    nvg->update();
  }
}

void OnroadWindow::updateInaviSplit() {
  if (QUIState::ui_state.scene.navi_select != 2) {
    inavi_split_requested = false;
    if (inavi_session_active) inavi_stop_requested = true;
  }
  updateInaviViewport();
  if (!inavi_split_spacer || inavi_split_process) return;

  auto &state = QUIState::ui_state;
  auto &scene = state.scene;
  const bool stopping = inavi_stop_requested;
  const bool opening = inavi_split_requested;
  const bool parked = !scene.ignition;
  QString action;
  QString destination;
  if (stopping) {
    if (inavi_stop_retry.isValid() && inavi_stop_retry.elapsed() < 1000) return;
    action = "stop";
  } else if (opening && inavi_split_open) {
    if (inavi_expanded_stack.isEmpty() && (!inavi_destination_poll.isValid() || inavi_destination_poll.elapsed() >= 1000)) {
      inavi_destination_poll.start();
      destination = QString::fromStdString(Params().get("ExternalNaviDestination"));
      if (destination.isEmpty()) last_inavi_destination.clear();
      if (!destination.isEmpty() && destination != last_inavi_destination) action = "destination";
    }
  } else if (opening || inavi_split_open) {
    action = opening ? "open" : "close";
  } else if (scene.started && !scene.navi_on_boot && scene.navi_select == 2 && isVisible() &&
             state.hud_preview == HudPreview::None && state.sm->frame - scene.started_frame > 5 * UI_FREQ) {
    Params params;
    const bool preview = state.is_OpenpilotViewEnabled && parked;
    if (!params.getBool("OpkrRunNaviOnBoot") ||
        (!preview && (!params.getBool("ControlsReady") || params.get("CarParams").empty()))) return;
    scene.navi_on_boot = true;
    action = "background";
  }
  if (action.isEmpty()) {
    if (!inavi_session_active || (inavi_android_window_poll.isValid() && inavi_android_window_poll.elapsed() < 1000)) return;
    inavi_android_window_poll.start();
    action = "restore";
  }
  if (action == "open" || action == "background") inavi_session_active = true;
  auto *process = new QProcess(this);
  inavi_split_process = process;
  const auto finish = [this, process, action, destination](bool ok) {
    auto &scene = QUIState::ui_state.scene;
    if (action == "stop") {
      if (ok) {
        inavi_session_active = false;
        inavi_stop_requested = false;
        inavi_stop_retry.invalidate();
        inavi_split_open = false;
        inavi_expanded_stack.clear();
        last_inavi_destination.clear();
        inavi_destination_poll.invalidate();
        scene.map_is_running = false;
        scene.map_on_top = false;
        scene.map_on_overlay = false;
        scene.navi_on_boot = false;
        Params().putBool("OpkrMapEnable", false);
      } else {
        inavi_stop_retry.start();
      }
    } else if (action == "destination") {
      if (ok) last_inavi_destination = destination;
    } else if (action == "restore") {
      if (ok) inavi_expanded_stack = QString::fromLatin1(process->readAllStandardOutput()).trimmed();
    } else if (ok) {
      inavi_split_open = action == "open";
      if (inavi_split_open && inavi_split_requested) inavi_hint_time.start();
      inavi_expanded_stack.clear();
      scene.map_is_running = true;
      scene.map_on_top = false;
      scene.map_on_overlay = !inavi_split_open;
      scene.navi_on_boot = true;
      if (action == "background") Params().putBool("OpkrMapEnable", true);
    } else if (action == "open") {
      inavi_split_requested = false;
    }
    if (!ok && !(action == "destination" && process->exitCode() == 75)) {
      qWarning().noquote() << "iNavi command failed:" << action << process->readAllStandardError();
    }
    inavi_split_process = nullptr;
    process->deleteLater();
    updateInaviViewport();
    if (inavi_stop_requested || ((ok || action == "restore") && inavi_split_open != inavi_split_requested)) updateInaviSplit();
  };
  connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          [finish](int code, QProcess::ExitStatus status) { finish(code == 0 && status == QProcess::NormalExit); });
  connect(process, &QProcess::errorOccurred, this,
          [finish](QProcess::ProcessError error) { if (error == QProcess::FailedToStart) finish(false); });

  process->start("/system/bin/sh", {ANDROID_NAVIGATION_WINDOW_SCRIPT, action,
                 "inavi", parked ? "1" : "0", destination, inavi_expanded_stack,
                 inavi_split_open ? "split" : "background"});
}

void OnroadWindow::updateLoggerHint(const UIState &s, const Alert &alert) {
  if (!logger_hint || (logger_hint_time.isValid() && logger_hint->isHidden())) return;
  if (!s.scene.started || s.is_OpenpilotViewEnabled || s.hud_preview != HudPreview::None) {
    high_cpu_time.invalidate();
    logger_hint->hide();
    return;
  }

  // Only count fresh device samples. A UI stall must not count as sustained load.
  if (cpu_sample_age.isValid() && cpu_sample_age.elapsed() > 2000) high_cpu_time.invalidate();
  const bool sample = s.sm->updated("deviceState");
  if (sample) {
    cpu_sample_age.start();
    if (s.scene.cpuPerc < 90) high_cpu_time.invalidate();
    else if (!high_cpu_time.isValid()) high_cpu_time.start();
  }
  const bool clear = alert.size == cereal::ControlsState::AlertSize::NONE &&
                     s.scene.controls_state.getAlertSize() == cereal::ControlsState::AlertSize::NONE;
  if (logger_hint_time.isValid()) {
    if (!clear || logger_hint_time.elapsed() >= 10000) logger_hint->hide();
    if (sample && !Params().getBool("OpkrEnableLogger")) logger_hint->hide();
  } else if (sample && clear && isVisible() && high_cpu_time.isValid() && high_cpu_time.elapsed() >= 15000) {
    Params params;
    if (!params.getBool("OpkrEnableLogger") || params.getBool("C2LoggerRebootRequired")) {
      high_cpu_time.invalidate();
      return;
    }
    logger_hint_time.start();
    logger_hint->show();
    logger_hint->raise();
  }
}

void OnroadWindow::updateState(const UIState &s) {
  if (inavi_split_requested && !canShowInaviSplit(s)) {
    inavi_split_requested = false;
  }
  updateInaviSplit();
  Alert alert = Alert::get(*(s.sm), s.scene.started_frame);
  updateLoggerHint(s, alert);
  if (inavi_hint) {
    if (inavi_hint_time.isValid()) {
      if (!inavi_split_requested || !inavi_split_open || !s.scene.started || !isVisible() ||
          s.hud_preview != HudPreview::None || !logger_hint->isHidden() || inavi_hint_time.elapsed() >= 3000 ||
          (!s.is_OpenpilotViewEnabled && (alert.size != cereal::ControlsState::AlertSize::NONE ||
                                         s.scene.controls_state.getAlertSize() != cereal::ControlsState::AlertSize::NONE))) {
        inavi_hint_time.invalidate();
        inavi_hint->hide();
      } else if (inavi_hint->isHidden()) {
        inavi_hint->show();
        inavi_hint->raise();
      }
    }
    QLabel *hint = logger_hint->isHidden() ? inavi_hint : logger_hint;
    if (!hint->isHidden()) {
      hint->move(nvg->mapTo(this, QPoint((nvg->width() - hint->width()) / 2,
                                        nvg->height() - hint->height() - 24)));
    }
  }
  if (s.hud_preview != HudPreview::None) {
    if (s.canPreviewHud()) return;
    closeHudPreview();
  }
  QColor bgColor = bg_colors[s.status];
  if (error_report_button) {
    if (s.sm->frame % UI_FREQ == 0) tmux_error_available = QFileInfo::exists("/data/log/error.txt");
    // Controls alerts use event/category. The event name is independent of UI language.
    static const QSet<QString> reportable_events = {
      "controlsUnresponsive", "processNotRunning", "commIssue", "commIssueAvgFreq",
      "cameraMalfunction", "roadCameraError", "driverCameraError", "wideRoadCameraError",
      "modeldLagging", "plannerError", "canError", "usbError", "radarFault", "lowMemory", "overheat",
    };
    const QString event = alert.type.section('/', 0, 0);
    const bool reportable = reportable_events.contains(event) ||
                            (event == "controlsWaiting" && s.sm->frame - s.scene.started_frame >= 15 * UI_FREQ);
    const QString report_key = event == "processNotRunning" ? event + '/' + alert.text2 : event;
    if (s.sm->updated("controlsState") && !reportable) active_report_event.clear();
    if (s.scene.started && !s.is_OpenpilotViewEnabled && reportable && report_key != active_report_event && !report_capture &&
        (!report_capture_interval.isValid() || report_capture_interval.elapsed() >= 5000)) {
      active_report_event = report_key;
      report_capture_interval.start();
      report_capture = new QProcess(this);
      const auto message = C2ReportDialog::alertDetails(alert, s).toUtf8();
      connect(report_capture, &QProcess::started, this, [this, message] {
        report_capture->write(message);
        report_capture->closeWriteChannel();
      });
      const auto finish_capture = [this](bool saved) {
        if (saved && report_capture_interval.isValid()) report_snapshot_available = true;
        if (!saved) active_report_event.clear();
        report_capture->deleteLater();
        report_capture = nullptr;
      };
      connect(report_capture, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
              [finish_capture](int code, QProcess::ExitStatus exit_status) {
        finish_capture(code == 0 && exit_status == QProcess::NormalExit);
      });
      connect(report_capture, &QProcess::errorOccurred, this, [finish_capture](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart) finish_capture(false);
      });
      report_capture->start("python3", {"/data/openpilot/selfdrive/c2_error_report.py", "snapshot", "controls"});
    }
    const bool current_snapshot = report_snapshot_available && report_capture_interval.isValid() && !report_capture;
    const bool available = s.scene.started && C2ReportDialog::canOpenDiagnostics(s) &&
                           (reportable || current_snapshot || (tmux_error_available && s.scene.show_error));
    const bool newly_available = available && error_report_button->isHidden();
    error_report_button->setVisible(available);
    if (available) {
      error_report_kind = current_snapshot ? "snapshot" : (reportable ? "controls" : "process");
      error_report_message = reportable ? C2ReportDialog::alertDetails(alert, s) : QString{};
      if (newly_available) error_report_button->raise();
    }
  }
  if (s.sm->updated("controlsState") || !alert.equal({})) {
    if (alert.type == "controlsUnresponsive") {
      bgColor = bg_colors[STATUS_ALERT];
    }
    if (!QUIState::ui_state.is_OpenpilotViewEnabled) {
      alerts->updateAlert(alert, bgColor);
    }
  }
  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    update();
  }
}

bool OnroadWindow::canSwipeToSettings() const {
  const auto &state = QUIState::ui_state;
  return Hardware::EON() && state.scene.started && state.hud_preview == HudPreview::None &&
         !state.scene.map_on_top && !state.scene.live_tune_panel_enable;
}

void OnroadWindow::mousePressEvent(QMouseEvent* e) {
  const int swipe_start_width = width() / 2;
  if (!replaying_settings_tap && e->button() == Qt::LeftButton && e->x() >= 0 &&
      e->x() < swipe_start_width && canSwipeToSettings()) {
    settings_swipe_origin = e->pos();
    e->accept();
    return;
  }
  if (inavi_split_spacer && !inavi_split_spacer->isHidden() && e->x() >= width() / 2) {
    e->accept();
    return;
  }
  if (QUIState::ui_state.hud_preview != HudPreview::None) {
    handleInaviSplitTap(e);
    e->accept();
    return;
  }
  // propagation event to parent(HomeWindow)
  QWidget::mousePressEvent(e);

  const auto &scene = QUIState::ui_state.scene;
  if (rec_btn.ptInRect(e->x(), e->y()) || laneless_btn.ptInRect(e->x(), e->y()) ||
      monitoring_btn.ptInRect(e->x(), e->y()) || speedlimit_btn.ptInRect(e->x(), e->y()) ||
      stockui_btn.ptInRect(e->x(), e->y()) || tuneui_btn.ptInRect(e->x(), e->y()) ||
      mapbox_btn.ptInRect(e->x(), e->y()) || scene.map_on_top || scene.live_tune_panel_enable) {
    return;
  }
  if (handleInaviSplitTap(e)) return;
  if (map != nullptr) {
    bool sidebarVisible = geometry().x() > 0;
    map->setVisible(!sidebarVisible && !map->isVisible());
    if (map->isVisible()) {
      QUIState::ui_state.scene.mapbox_running = true;
    } else {
      QUIState::ui_state.scene.mapbox_running = false;
    }
  }
}

void OnroadWindow::mouseReleaseEvent(QMouseEvent *e) {
  if (!settings_swipe_origin || e->button() != Qt::LeftButton) {
    QWidget::mouseReleaseEvent(e);
    return;
  }
  const QPoint origin = *settings_swipe_origin;
  settings_swipe_origin.reset();
  const QPoint delta = e->pos() - origin;
  e->accept();
  if (!canSwipeToSettings()) return;
  if (delta.x() >= qMax(160, width() / 8) && std::abs(delta.y()) <= delta.x() / 2) {
    inavi_split_requested = false;
    updateInaviSplit();
    emit settingsSwipeRequested();
  } else if (delta.manhattanLength() <= qMax(24, QApplication::startDragDistance())) {
    QMouseEvent press(QEvent::MouseButtonPress, QPointF(origin), QPointF(mapToGlobal(origin)),
                      Qt::LeftButton, Qt::LeftButton, e->modifiers());
    replaying_settings_tap = true;
    QApplication::sendEvent(this, &press);
    replaying_settings_tap = false;
  }
}

void OnroadWindow::offroadTransition(bool offroad) {
  if (offroad) {
    settings_swipe_origin.reset();
    if (logger_hint) logger_hint->hide();
    logger_hint_time.invalidate();
    if (inavi_hint) inavi_hint->hide();
    inavi_hint_time.invalidate();
    high_cpu_time.invalidate();
    cpu_sample_age.invalidate();
    report_capture_interval.invalidate();
    report_snapshot_available = false;
    active_report_event.clear();
    stopInaviSession();
  }
#ifdef ENABLE_MAPS
  if (!offroad) {
    QString token = QString::fromStdString(Params().get("dp_mapbox_token_sk"));
    if (map == nullptr && !token.isEmpty() && Params().getBool("MapboxEnabled")) {
      QMapboxGLSettings settings;

      // // Valid for 4 weeks since we can't swap tokens on the fly
      // QString token = MAPBOX_TOKEN.isEmpty() ? CommaApi::create_jwt({}, 4 * 7 * 24 * 3600) : MAPBOX_TOKEN;

      if (!Hardware::PC()) {
        settings.setCacheDatabasePath("/data/mbgl-cache.db");
      }
      settings.setApiBaseUrl(MAPS_HOST);
      settings.setCacheDatabaseMaximumSize(20 * 1024 * 1024);
      settings.setAccessToken(token.trimmed());

      MapWindow * m = new MapWindow(settings);
      m->setFixedWidth(topWidget(this)->width() / 2);
      QObject::connect(this, &OnroadWindow::offroadTransitionSignal, m, &MapWindow::offroadTransition);
      split->addWidget(m, 0, Qt::AlignRight);
      map = m;
    }
  }
#endif

  alerts->updateAlert({}, bg);

  // update stream type
  bool wide_cam = Hardware::TICI() && Params().getBool("EnableWideCamera");
  nvg->setStreamType(wide_cam ? VISION_STREAM_RGB_WIDE_ROAD : VISION_STREAM_RGB_ROAD);
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.fillRect(rect(), QColor(bg.red(), bg.green(), bg.blue(), 255));
}

// ***** onroad widgets *****

// OnroadAlerts
void OnroadAlerts::updateAlert(const Alert &a, const QColor &color) {
  if (!alert.equal(a) || color != bg) {
    alert = a;
    bg = color;
    update();
  }
}

void OnroadAlerts::paintEvent(QPaintEvent *event) {
  if (alert.size == cereal::ControlsState::AlertSize::NONE) {
    return;
  }
  static std::map<cereal::ControlsState::AlertSize, const int> alert_sizes = {
    {cereal::ControlsState::AlertSize::SMALL, 271},
    {cereal::ControlsState::AlertSize::MID, 420},
    {cereal::ControlsState::AlertSize::FULL, height()},
  };
  int h = alert_sizes[alert.size];
  QRect r = QRect(0, height() - h, width(), h);

  QPainter p(this);

  // draw background + gradient
  p.setPen(Qt::NoPen);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  p.setBrush(QBrush(bg));
  p.drawRect(r);

  QLinearGradient g(0, r.y(), 0, r.bottom());
  g.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.05));
  g.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0.35));

  p.setCompositionMode(QPainter::CompositionMode_DestinationOver);
  p.setBrush(QBrush(g));
  p.fillRect(r, g);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  // text
  const QPoint c = r.center();
  p.setPen(QColor(0xff, 0xff, 0xff));
  p.setRenderHint(QPainter::TextAntialiasing);
  if (alert.size == cereal::ControlsState::AlertSize::SMALL) {
    configFont(p, "Open Sans", 74, "SemiBold");
    p.drawText(r, Qt::AlignCenter, alert.text1);
  } else if (alert.size == cereal::ControlsState::AlertSize::MID) {
    configFont(p, "Open Sans", 88, "Bold");
    p.drawText(QRect(0, c.y() - 125, width(), 150), Qt::AlignHCenter | Qt::AlignTop, alert.text1);
    configFont(p, "Open Sans", 66, "Regular");
    const QString text2 = alert.type.startsWith("processNotRunning/")
                          ? p.fontMetrics().elidedText(alert.text2, Qt::ElideRight, qMax(0, width() - 80))
                          : alert.text2;
    p.drawText(QRect(0, c.y() + 21, width(), 90), Qt::AlignHCenter, text2);
  } else if (alert.size == cereal::ControlsState::AlertSize::FULL) {
    bool l = alert.text1.length() > 15;
    configFont(p, "Open Sans", l ? 132 : 177, "Bold");
    p.drawText(QRect(0, r.y() + (l ? 240 : 270), width(), 600), Qt::AlignHCenter | Qt::TextWordWrap, alert.text1);
    configFont(p, "Open Sans", 88, "Regular");
    p.drawText(QRect(0, r.height() - (l ? 361 : 420), width(), 300), Qt::AlignHCenter | Qt::TextWordWrap, alert.text2);
  }
}

void NvgWindow::initializeGL() {
  CameraViewWidget::initializeGL();
  qInfo() << "OpenGL version:" << QString((const char*)glGetString(GL_VERSION));
  qInfo() << "OpenGL vendor:" << QString((const char*)glGetString(GL_VENDOR));
  qInfo() << "OpenGL renderer:" << QString((const char*)glGetString(GL_RENDERER));
  qInfo() << "OpenGL language version:" << QString((const char*)glGetString(GL_SHADING_LANGUAGE_VERSION));

  ui_nvg_init(&QUIState::ui_state);
  prev_draw_t = millis_since_boot();
  setBackgroundColor(bg_colors[STATUS_DISENGAGED]);
}

void NvgWindow::paintGL() {
  CameraViewWidget::paintGL();
  ui_draw(&QUIState::ui_state, width(), height(), inavi_split_visible);

  double cur_draw_t = millis_since_boot();
  double dt = cur_draw_t - prev_draw_t;
  if (dt > 66) {
    // warn on sub 15fps
    LOGW("slow frame time: %.2f", dt);
  }
  prev_draw_t = cur_draw_t;
}

void NvgWindow::showEvent(QShowEvent *event) {
  CameraViewWidget::showEvent(event);
  ui_update_params(&QUIState::ui_state);
  prev_draw_t = millis_since_boot();
}
