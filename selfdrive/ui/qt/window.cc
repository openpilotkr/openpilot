#include "selfdrive/ui/qt/window.h"

#include <QFontDatabase>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QProcess>
#include <QTimer>

#include "selfdrive/hardware/hw.h"
#include "selfdrive/common/params.h"
#include "selfdrive/ui/qt/widgets/input.h"

MainWindow::MainWindow(QWidget *parent) : QWidget(parent) {
  main_layout = new QStackedLayout(this);
  main_layout->setMargin(0);

  homeWindow = new HomeWindow(this);
  main_layout->addWidget(homeWindow);
  QObject::connect(homeWindow, &HomeWindow::openSettings, this, &MainWindow::openSettings);
  QObject::connect(homeWindow, &HomeWindow::closeSettings, this, &MainWindow::closeSettings);
  QObject::connect(&qs, &QUIState::uiUpdate, homeWindow, &HomeWindow::update);
  QObject::connect(&qs, &QUIState::offroadTransition, homeWindow, &HomeWindow::offroadTransition);
  QObject::connect(&qs, &QUIState::offroadTransition, homeWindow, &HomeWindow::offroadTransitionSignal);

  settingsWindow = new SettingsWindow(this);
  main_layout->addWidget(settingsWindow);
  QObject::connect(settingsWindow, &SettingsWindow::closeSettings, this, &MainWindow::closeSettings);
  QObject::connect(&qs, &QUIState::offroadTransition, settingsWindow, &SettingsWindow::offroadTransition);
  QObject::connect(settingsWindow, &SettingsWindow::reviewTrainingGuide, [=]() {
    onboardingWindow->showTrainingGuide();
    main_layout->setCurrentWidget(onboardingWindow);
  });
  QObject::connect(settingsWindow, &SettingsWindow::showDriverView, [=] {
    homeWindow->showDriverView(true);
  });

  QObject::connect(settingsWindow, &SettingsWindow::showHudPreview, homeWindow, &HomeWindow::showHudPreview);

  onboardingWindow = new OnboardingWindow(this);
  main_layout->addWidget(onboardingWindow);
  QObject::connect(onboardingWindow, &OnboardingWindow::onboardingDone, [=]() {
    main_layout->setCurrentWidget(homeWindow);
  });
  if (!onboardingWindow->completed()) {
    main_layout->setCurrentWidget(onboardingWindow);
  }

  device.setAwake(true, true);
  QObject::connect(&qs, &QUIState::uiUpdate, &device, &Device::update);
  QObject::connect(&qs, &QUIState::offroadTransition, [=](bool offroad) {
    if (!offroad) {
      if (auto *notice = homeWindow->findChild<RichTextDialog *>("c2ReportNotice")) notice->reject();
      closeSettings();
    }
  });
  QObject::connect(&device, &Device::displayPowerChanged, [=]() {
     if(main_layout->currentWidget() != onboardingWindow) {
       Params().putBool("OpkrForceShutdownTrigger", true);
       closeSettings();
     }
  });

  // load fonts
  QFontDatabase::addApplicationFont("../assets/fonts/opensans_regular.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/opensans_bold.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/opensans_semibold.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-Black.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-Bold.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-ExtraBold.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-ExtraLight.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-Medium.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-Regular.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-SemiBold.ttf");
  QFontDatabase::addApplicationFont("../assets/fonts/Inter-Thin.ttf");

  // no outline to prevent the focus rectangle
  setStyleSheet(R"(
    * {
      font-family: Inter;
      outline: none;
    }
  )");
  setAttribute(Qt::WA_NoSystemBackground);
  if (Hardware::EON()) QTimer::singleShot(4000, this, &MainWindow::checkC2Notices);
}

void MainWindow::checkC2Notices() {
  if (!QFileInfo::exists("/data/.opkr-c2-report-sent") && !QFileInfo::exists("/data/.opkr-c2-report-token")) {
    QTimer::singleShot(60000, this, &MainWindow::checkC2Notices);
    return;
  }
  if (!Params().getBool("IsOffroad") || main_layout->currentWidget() != homeWindow || QApplication::activeModalWidget()) {
    QTimer::singleShot(60000, this, &MainWindow::checkC2Notices);
    return;
  }
  auto *process = new QProcess(this);
  const auto finished = [this, process](bool ok) {
    process->disconnect(this);
    const QJsonObject response = ok ? QJsonDocument::fromJson(process->readAllStandardOutput()).object() : QJsonObject{};
    process->deleteLater();
    if (response.value("status").toString() == "inactive") return;
    if (response.value("status").toString() != "ok" || main_layout->currentWidget() != homeWindow ||
        !Params().getBool("IsOffroad") || QApplication::activeModalWidget()) {
      QTimer::singleShot(60000, this, &MainWindow::checkC2Notices);
      return;
    }
    const auto notices = response.value("notices").toArray();
    for (const auto &entry : notices) {
      if (!Params().getBool("IsOffroad") || main_layout->currentWidget() != homeWindow) break;
      const auto item = entry.toObject();
      const QString reply = item.value("reply").toString().left(700);
      if (reply.isEmpty()) continue;
      const QString number = item.value("id").toString();
      const QString text = (tr("Update on error report %1").arg(number) + "\n\n" + reply).toHtmlEscaped().replace('\n', "<br>");
      RichTextDialog notice(text, RichTextDialog::tr("Ok"), homeWindow, 48);
      notice.setObjectName("c2ReportNotice");
      if (notice.exec() == QDialog::Accepted) {
        auto *ack = new QProcess(this);
        const auto data = QJsonDocument(QJsonObject{{"id", number}, {"notice", item.value("notice")}}).toJson(QJsonDocument::Compact);
        connect(ack, &QProcess::started, ack, [ack, data] { ack->write(data); ack->closeWriteChannel(); });
        connect(ack, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), ack, &QObject::deleteLater);
        connect(ack, &QProcess::errorOccurred, ack, [ack](QProcess::ProcessError error) {
          if (error == QProcess::FailedToStart) ack->deleteLater();
        });
        QTimer::singleShot(12000, ack, [ack] { if (ack->state() != QProcess::NotRunning) ack->kill(); });
        ack->start("python3", {"/data/openpilot/selfdrive/c2_error_report.py", "ack"});
      }
    }
  };
  connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          [finished](int code, QProcess::ExitStatus status) { finished(code == 0 && status == QProcess::NormalExit); });
  connect(process, &QProcess::errorOccurred, this, [finished](QProcess::ProcessError error) {
    if (error == QProcess::FailedToStart) finished(false);
  });
  QTimer::singleShot(12000, process, [process] { if (process->state() != QProcess::NotRunning) process->kill(); });
  process->start("python3", {"/data/openpilot/selfdrive/c2_error_report.py", "notices"});
}

void MainWindow::openSettings() {
  if (QUIState::ui_state.scene.autoScreenOff != -3) {
    QUIState::ui_state.scene.brightness_off = 100;
  }
  if (QUIState::ui_state.scene.do_not_disturb_mode > 0) {
    QUIState::ui_state.scene.do_not_disturb_mode = 0;
  }
  main_layout->setCurrentWidget(settingsWindow);
}

void MainWindow::closeSettings() {
  if (main_layout->currentWidget() == settingsWindow) {
    QUIState::ui_state.scene.navi_select = Params().getInt("OPKRNaviSelect", Hardware::EON() ? 2 : 0);
  }
  if (QUIState::ui_state.scene.brightness_off == 100) {
    QUIState::ui_state.scene.brightness_off = Params().getInt("OpkrUIBrightnessOff", 10);
  }
  if (QUIState::ui_state.scene.do_not_disturb_mode == 0) {
    QUIState::ui_state.scene.do_not_disturb_mode = Params().getInt("DoNotDisturbMode", 0);
  }
  main_layout->setCurrentWidget(homeWindow);

  if (QUIState::ui_state.scene.started) {
    homeWindow->showSidebar(false);
  }
}

bool MainWindow::eventFilter(QObject *obj, QEvent *event) {
  // wake screen on tap
  if (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::TouchBegin) {
    device.setAwake(true, true);
    Params().putBool("OpkrForceShutdownTrigger", false);
  }

#ifdef QCOM
  // filter out touches while in android activity
  const static QSet<QEvent::Type> filter_events({QEvent::MouseButtonPress, QEvent::MouseMove, QEvent::TouchBegin, QEvent::TouchUpdate, QEvent::TouchEnd});
  if (HardwareEon::launched_activity && filter_events.contains(event->type())) {
    HardwareEon::check_activity();
    if (HardwareEon::launched_activity) {
      return true;
    }
  }
#endif
  return false;
}
