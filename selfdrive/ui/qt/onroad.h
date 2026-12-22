#pragma once

#include <optional>

#include <QComboBox>
#include <QElapsedTimer>
#include <QPushButton>
#include <QStackedLayout>
#include <QWidget>

#include "selfdrive/ui/qt/widgets/cameraview.h"
#include "selfdrive/ui/ui.h"


// ***** onroad widgets *****

class OnroadAlerts : public QWidget {
  Q_OBJECT

public:
  OnroadAlerts(QWidget *parent = 0) : QWidget(parent) {};
  void updateAlert(const Alert &a, const QColor &color);

protected:
  void paintEvent(QPaintEvent*) override;

private:
  QColor bg;
  Alert alert = {};
};

// container window for the NVG UI
class NvgWindow : public CameraViewWidget {
  Q_OBJECT

public:
  explicit NvgWindow(VisionStreamType type, QWidget* parent = 0) : CameraViewWidget("camerad", type, true, parent) {}
  void setInaviSplitVisible(bool visible) { inavi_split_visible = visible; }

protected:
  void paintGL() override;
  void initializeGL() override;
  void showEvent(QShowEvent *event) override;
  double prev_draw_t = 0;

private:
  bool inavi_split_visible = false;
};

// container for all onroad widgets
class QProcess;
class QLabel;

class OnroadWindow : public QWidget {
  Q_OBJECT

public:
  OnroadWindow(QWidget* parent = 0);
  bool isMapVisible() const { return map && map->isVisible(); }
  bool showHudPreview();

private:
  void paintEvent(QPaintEvent *event);
  void mousePressEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void resizeEvent(QResizeEvent *event) override;
  void closeHudPreview();
  void positionHudPreviewBar();
  bool canShowInaviSplit(const UIState &s) const;
  bool handleInaviSplitTap(QMouseEvent *event);
  bool canSwipeToSettings() const;
  void stopInaviSession();
  void updateInaviSplit();
  void updateInaviViewport();
  void updateLoggerHint(const UIState &s, const Alert &alert);
  QLabel *logger_hint = nullptr;
  QLabel *inavi_hint = nullptr;
  QElapsedTimer inavi_hint_time;
  QElapsedTimer high_cpu_time;
  QElapsedTimer cpu_sample_age;
  QElapsedTimer logger_hint_time;
  QWidget *hud_preview_bar = nullptr;
  QPushButton *error_report_button = nullptr;
  QString error_report_kind;
  QString error_report_message;
  QString active_report_event;
  bool report_snapshot_available = false;
  QElapsedTimer report_capture_interval;
  QProcess *report_capture = nullptr;
  bool tmux_error_available = false;
  std::optional<QPoint> settings_swipe_origin;
  bool replaying_settings_tap = false;
  QComboBox *hud_preview_choices = nullptr;
  QPushButton *hud_preview_logs = nullptr;
  QPushButton *hud_preview_buttons = nullptr;
  OnroadAlerts *alerts;
  NvgWindow *nvg;
  QWidget *inavi_split_spacer = nullptr;
  QProcess *inavi_split_process = nullptr;
  bool inavi_split_requested = false;
  bool inavi_split_open = false;
  bool inavi_session_active = false;
  bool inavi_stop_requested = false;
  QElapsedTimer inavi_stop_retry;
  QElapsedTimer inavi_android_window_poll;
  QString inavi_expanded_stack;
  QString last_inavi_destination;
  QElapsedTimer inavi_destination_poll;
  QColor bg = bg_colors[STATUS_DISENGAGED];
  QWidget *map = nullptr;
  QHBoxLayout* split;

signals:
  void updateStateSignal(const UIState &s);
  void hudPreviewClosed();
  void inaviSidebarRequested();
  void settingsSwipeRequested();
  void offroadTransitionSignal(bool offroad);

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
