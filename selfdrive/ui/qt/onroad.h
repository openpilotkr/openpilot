#pragma once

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

class OnroadWindow : public QWidget {
  Q_OBJECT

public:
  OnroadWindow(QWidget* parent = 0);
  bool isMapVisible() const { return map && map->isVisible(); }
  bool showHudPreview();

private:
  void paintEvent(QPaintEvent *event);
  void mousePressEvent(QMouseEvent* e) override;
  void resizeEvent(QResizeEvent *event) override;
  void closeHudPreview();
  void positionHudPreviewBar();
  bool canShowInaviSplit(const UIState &s) const;
  bool handleInaviSplitTap(QMouseEvent *event);
  void stopInaviSession();
  void updateInaviSplit();
  void updateInaviViewport();
  QWidget *hud_preview_bar = nullptr;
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
  bool inavi_checking_android_window = false;
  QElapsedTimer inavi_android_window_poll;
  QString inavi_expanded_stack;
  QString last_inavi_destination;
  QElapsedTimer inavi_destination_poll;
  bool show_sidebar_after_inavi_close = false;
  QColor bg = bg_colors[STATUS_DISENGAGED];
  QWidget *map = nullptr;
  QHBoxLayout* split;

signals:
  void updateStateSignal(const UIState &s);
  void hudPreviewClosed();
  void inaviSplitClosedByTap();
  void offroadTransitionSignal(bool offroad);

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
