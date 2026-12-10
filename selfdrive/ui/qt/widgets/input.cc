#include "selfdrive/ui/qt/widgets/input.h"

#include <algorithm>

#include <QPushButton>
#include <QCheckBox>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QButtonGroup>
#include <QProcess>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPointer>
#include <QRegularExpression>
#include <QScrollBar>
#include <QScroller>
#include <QSyntaxHighlighter>
#include <QTextDocument>
#include <QFileInfo>
#include <QJsonDocument>
#include <QTimer>

#include "selfdrive/hardware/hw.h"
#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/qt_window.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"


QDialogBase::QDialogBase(QWidget *parent) : QDialog(parent) {
  Q_ASSERT(parent != nullptr);
  parent->installEventFilter(this);

  setStyleSheet(R"(
    * {
      outline: none;
      color: white;
      font-family: Inter;
    }
    QDialogBase {
      background-color: black;
    }
    QPushButton {
      height: 160;
      font-size: 55px;
      font-weight: 400;
      border-radius: 10px;
      color: white;
      background-color: #333333;
    }
    QPushButton:pressed {
      background-color: #444444;
    }
  )");
}

bool QDialogBase::eventFilter(QObject *o, QEvent *e) {
  if (o == parent() && e->type() == QEvent::Hide) {
    reject();
  }
  return QDialog::eventFilter(o, e);
}

int QDialogBase::exec() {
  setMainWindow(this);
  return QDialog::exec();
}

InputDialog::InputDialog(const QString &title, QWidget *parent, const QString &subtitle, bool secret) : QDialogBase(parent) {
  main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(50, 55, 50, 50);
  main_layout->setSpacing(0);

  // build header
  QHBoxLayout *header_layout = new QHBoxLayout();

  QVBoxLayout *vlayout = new QVBoxLayout;
  header_layout->addLayout(vlayout);
  label = new QLabel(title, this);
  label->setStyleSheet("font-size: 90px; font-weight: bold;");
  vlayout->addWidget(label, 1, Qt::AlignTop | Qt::AlignLeft);

  if (!subtitle.isEmpty()) {
    sublabel = new QLabel(subtitle, this);
    sublabel->setStyleSheet("font-size: 55px; font-weight: light; color: #BDBDBD;");
    vlayout->addWidget(sublabel, 1, Qt::AlignTop | Qt::AlignLeft);
  }

  QPushButton* cancel_btn = new QPushButton(tr("Cancel"));
  cancel_btn->setFixedSize(386, 125);
  cancel_btn->setStyleSheet(R"(
    font-size: 48px;
    border-radius: 10px;
    color: #E4E4E4;
    background-color: #444444;
  )");
  header_layout->addWidget(cancel_btn, 0, Qt::AlignRight);
  QObject::connect(cancel_btn, &QPushButton::clicked, this, &InputDialog::reject);
  QObject::connect(cancel_btn, &QPushButton::clicked, this, &InputDialog::cancel);

  main_layout->addLayout(header_layout);

  // text box
  main_layout->addStretch(2);

  QWidget *textbox_widget = new QWidget;
  textbox_widget->setObjectName("textbox");
  QHBoxLayout *textbox_layout = new QHBoxLayout(textbox_widget);
  textbox_layout->setContentsMargins(50, 0, 50, 0);

  textbox_widget->setStyleSheet(R"(
    #textbox {
      margin-left: 50px;
      margin-right: 50px;
      border-radius: 0;
      border-bottom: 3px solid #BDBDBD;
    }
    * {
      border: none;
      font-size: 80px;
      font-weight: light;
      background-color: transparent;
    }
  )");

  line = new QLineEdit();
  line->setStyleSheet("lineedit-password-character: 8226; lineedit-password-mask-delay: 1500;");
  textbox_layout->addWidget(line, 1);

  if (secret) {
    eye_btn = new QPushButton();
    eye_btn->setCheckable(true);
    eye_btn->setFixedSize(150, 120);
    QObject::connect(eye_btn, &QPushButton::toggled, [=](bool checked) {
      if (checked) {
        eye_btn->setIcon(QIcon(ASSET_PATH + "img_eye_closed.svg"));
        eye_btn->setIconSize(QSize(81, 54));
        line->setEchoMode(QLineEdit::Password);
      } else {
        eye_btn->setIcon(QIcon(ASSET_PATH + "img_eye_open.svg"));
        eye_btn->setIconSize(QSize(81, 44));
        line->setEchoMode(QLineEdit::Normal);
      }
    });
    eye_btn->setChecked(true);
    textbox_layout->addWidget(eye_btn);
  }

  main_layout->addWidget(textbox_widget, 0, Qt::AlignBottom);
  main_layout->addSpacing(25);

  k = new Keyboard(this);
  QObject::connect(k, &Keyboard::emitEnter, this, &InputDialog::handleEnter);
  QObject::connect(k, &Keyboard::emitBackspace, this, [=]() {
    line->backspace();
  });
  QObject::connect(k, &Keyboard::emitKey, this, [=](const QString &key) {
    line->insert(key.left(1));
  });

  main_layout->addWidget(k, 2, Qt::AlignBottom);
}

QString InputDialog::getText(const QString &prompt, QWidget *parent, const QString &subtitle,
                             bool secret, int minLength, const QString &defaultText) {
  InputDialog d = InputDialog(prompt, parent, subtitle, secret);
  d.line->setText(defaultText);
  d.setMinLength(minLength);
  const int ret = d.exec();
  return ret ? d.text() : QString();
}

QString InputDialog::text() {
  return line->text();
}

void InputDialog::show() {
  setMainWindow(this);
}

void InputDialog::handleEnter() {
  if (line->text().length() >= minLength) {
    done(QDialog::Accepted);
    emitText(line->text());
  } else {
    setMessage(tr("Need at least %n character(s)!", "", minLength), false);
  }
}

void InputDialog::setMessage(const QString &message, bool clearInputField) {
  label->setText(message);
  if (clearInputField) {
    line->setText("");
  }
}

void InputDialog::setMinLength(int length) {
  minLength = length;
}

// ConfirmationDialog

ConfirmationDialog::ConfirmationDialog(const QString &prompt_text, const QString &confirm_text, const QString &cancel_text,
                                       QWidget *parent) : QDialogBase(parent) {
  QFrame *container = new QFrame(this);
  container->setStyleSheet("QFrame { border-radius: 0; background-color: #ECECEC; }");
  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(32, 120, 32, 32);

  QLabel *prompt = new QLabel(prompt_text, this);
  prompt->setWordWrap(true);
  prompt->setAlignment(Qt::AlignHCenter);
  prompt->setStyleSheet("font-size: 70px; font-weight: bold; color: black;");
  main_layout->addWidget(prompt, 1, Qt::AlignTop | Qt::AlignHCenter);

  // cancel + confirm buttons
  QHBoxLayout *btn_layout = new QHBoxLayout();
  btn_layout->setSpacing(30);
  main_layout->addLayout(btn_layout);

  if (cancel_text.length()) {
    QPushButton* cancel_btn = new QPushButton(cancel_text);
    btn_layout->addWidget(cancel_btn);
    QObject::connect(cancel_btn, &QPushButton::clicked, this, &ConfirmationDialog::reject);
  }

  if (confirm_text.length()) {
    QPushButton* confirm_btn = new QPushButton(confirm_text);
    btn_layout->addWidget(confirm_btn);
    QObject::connect(confirm_btn, &QPushButton::clicked, this, &ConfirmationDialog::accept);
  }

  QVBoxLayout *outer_layout = new QVBoxLayout(this);
  outer_layout->setContentsMargins(210, 170, 210, 170);
  outer_layout->addWidget(container);
}

bool ConfirmationDialog::alert(const QString &prompt_text, QWidget *parent) {
  ConfirmationDialog d = ConfirmationDialog(prompt_text, tr("Ok"), "", parent);
  return d.exec();
}

bool ConfirmationDialog::confirm(const QString &prompt_text, QWidget *parent) {
  ConfirmationDialog d = ConfirmationDialog(prompt_text, tr("Ok"), tr("Cancel"), parent);
  return d.exec();
}


// RichTextDialog

RichTextDialog::RichTextDialog(const QString &prompt_text, const QString &btn_text,
                               QWidget *parent, int text_size, const QString &cancel_text) : QDialogBase(parent) {
  QFrame *container = new QFrame(this);
  container->setStyleSheet("QFrame { background-color: #1B1B1B; }");
  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(20, 20, 20, 20);

  QLabel *prompt = new QLabel(prompt_text, this);
  prompt->setWordWrap(true);
  prompt->setAlignment(Qt::AlignLeft);
  prompt->setTextFormat(Qt::RichText);
  prompt->setStyleSheet(QString("font-size: %1px; font-weight: light; color: #C9C9C9; margin: 25px;").arg(text_size));
  auto *scroll = new ScrollView(prompt, this);
  enable_touch_scrollbar(scroll);
  main_layout->addWidget(scroll, 1, Qt::AlignTop);

  auto *buttons = new QHBoxLayout;
  if (!cancel_text.isEmpty()) {
    auto *cancel_btn = new QPushButton(cancel_text);
    buttons->addWidget(cancel_btn);
    connect(cancel_btn, &QPushButton::clicked, this, &QDialog::reject);
  }
  auto *confirm_btn = new QPushButton(btn_text);
  buttons->addWidget(confirm_btn);
  connect(confirm_btn, &QPushButton::clicked, this, &QDialog::accept);
  main_layout->addLayout(buttons);

  QVBoxLayout *outer_layout = new QVBoxLayout(this);
  outer_layout->setContentsMargins(10, 10, 10, 10);
  outer_layout->addWidget(container);
}

bool RichTextDialog::alert(const QString &prompt_text, QWidget *parent) {
  auto d = RichTextDialog(prompt_text, tr("Ok"), parent);
  return d.exec();
}


// MultiOptionDialog

MultiOptionDialog::MultiOptionDialog(const QString &prompt_text, const QStringList &l, const QString &current, QWidget *parent) : QDialogBase(parent) {
  QFrame *container = new QFrame(this);
  container->setStyleSheet(R"(
    QFrame { background-color: #1B1B1B; }
    #confirm_btn[enabled="false"] { background-color: #2B2B2B; }
    #confirm_btn:enabled { background-color: #465BEA; }
    #confirm_btn:enabled:pressed { background-color: #3049F4; }
  )");

  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(55, 50, 55, 50);

  QLabel *title = new QLabel(prompt_text, this);
  title->setStyleSheet("font-size: 70px; font-weight: 500;");
  main_layout->addWidget(title, 0, Qt::AlignLeft | Qt::AlignTop);
  main_layout->addSpacing(25);

  QWidget *listWidget = new QWidget(this);
  QVBoxLayout *listLayout = new QVBoxLayout(listWidget);
  listLayout->setSpacing(20);
  listWidget->setStyleSheet(R"(
    QPushButton {
      height: 135;
      padding: 0px 50px;
      text-align: left;
      font-size: 55px;
      font-weight: 300;
      border-radius: 10px;
      background-color: #4F4F4F;
    }
    QPushButton:checked { background-color: #465BEA; }
  )");

  QButtonGroup *group = new QButtonGroup(listWidget);
  group->setExclusive(true);

  QPushButton *confirm_btn = new QPushButton(tr("Select"));
  confirm_btn->setObjectName("confirm_btn");
  confirm_btn->setEnabled(false);

  for (const QString &s : l) {
    QPushButton *selectionLabel = new QPushButton(s);
    selectionLabel->setCheckable(true);
    selectionLabel->setChecked(s == current);
    QObject::connect(selectionLabel, &QPushButton::toggled, [=](bool checked) {
      if (checked) selection = s;
      if (selection != current) {
        confirm_btn->setEnabled(true);
      } else {
        confirm_btn->setEnabled(false);
      }
    });

    group->addButton(selectionLabel);
    listLayout->addWidget(selectionLabel);
  }

  ScrollView *scroll_view = new ScrollView(listWidget, this);
  scroll_view->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);

  main_layout->addWidget(scroll_view);
  main_layout->addStretch(1);
  main_layout->addSpacing(35);

  // cancel + confirm buttons
  QHBoxLayout *blayout = new QHBoxLayout;
  main_layout->addLayout(blayout);
  blayout->setSpacing(50);

  QPushButton *cancel_btn = new QPushButton(tr("Cancel"));
  QObject::connect(cancel_btn, &QPushButton::clicked, this, &ConfirmationDialog::reject);
  QObject::connect(confirm_btn, &QPushButton::clicked, this, &ConfirmationDialog::accept);
  blayout->addWidget(cancel_btn);
  blayout->addWidget(confirm_btn);

  QVBoxLayout *outer_layout = new QVBoxLayout(this);
  outer_layout->setContentsMargins(50, 50, 50, 50);
  outer_layout->addWidget(container);
}

QString MultiOptionDialog::getSelection(const QString &prompt_text, const QStringList &l, const QString &current, QWidget *parent) {
  MultiOptionDialog d = MultiOptionDialog(prompt_text, l, current, parent);
  if (d.exec()) {
    return d.selection;
  }
  return "";
}


namespace {
class C2LogHighlight : public QSyntaxHighlighter {
public:
  using QSyntaxHighlighter::QSyntaxHighlighter;

  void highlightBlock(const QString &text) override {
    if (text.startsWith("[PROCESSES] ")) {
      static const QRegularExpression names(R"(([+-])[A-Za-z_][A-Za-z0-9_]*)");
      auto matches = names.globalMatch(text);
      while (matches.hasNext()) {
        const auto match = matches.next();
        QTextCharFormat format;
        format.setForeground(QColor(match.captured(1) == "+" ? "#83E6A0" : "#FF8787"));
        setFormat(match.capturedStart(), match.capturedLength(), format);
      }
      return;
    }
    const bool running = text.startsWith("[RUNNING]");
    if (running || text.startsWith("[STOPPED]") || text.contains("Traceback (most recent call last):")) {
      QTextCharFormat format;
      format.setForeground(QColor(running ? "#83E6A0" : "#FF8787"));
      format.setFontWeight(QFont::DemiBold);
      setFormat(0, text.size(), format);
    }
  }
};
}

QString C2ReportDialog::alertDetails(const Alert &alert, const UIState &s) {
  if (alert.type.isEmpty()) return {};
  const QString event = alert.type.section('/', 0, 0);
  QStringList lines = {alert.text1, alert.text2, "[" + event + ']'};
  if (event == "processNotRunning" && s.sm->alive("managerState") && s.sm->valid("managerState")) {
    QStringList process_status;
    for (const auto &process : (*s.sm)["managerState"].getManagerState().getProcesses()) {
      const QString name = process.getName().cStr();
      if (process.getRunning()) {
        process_status << '+' + name;
      } else if (process.getShouldBeRunning()) {
        process_status << '-' + name;
        if (lines.size() < 11) {
          lines << QString("[STOPPED] %1 (PID %2, exit %3)").arg(name).arg(process.getPid()).arg(process.getExitCode());
        }
      }
    }
    if (!process_status.isEmpty()) lines << "[PROCESSES] " + process_status.join(' ');
  }
  return lines.join('\n').trimmed();
}

bool C2ReportDialog::canOpenDiagnostics(const UIState &s) {
  if (!s.scene.started) return true;
  return s.sm && !s.is_OpenpilotViewEnabled &&
         !(s.sm->alive("controlsState") && (*s.sm)["controlsState"].getControlsState().getEnabled());
}

C2ReportDialog::C2ReportDialog(const QString &kind, const QString &message, QWidget *parent)
    : QDialogBase(parent), kind(kind) {
  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(48, 36, 48, 36);
  const bool preset = kind.startsWith("preset");
  const bool loading = kind == "preset-view" || kind == "preset-import";
  auto *heading = new QLabel(preset ? tr("Server parameter preset") : tr("Error details"), this);
  heading->setStyleSheet("font-size: 58px; font-weight: bold;");
  layout->addWidget(heading);

  if (!preset) {
    error_summary = new QLabel(this);
    error_summary->setTextFormat(Qt::PlainText);
    error_summary->setWordWrap(true);
    error_summary->setStyleSheet("font-size: 40px; color: #FFD080;");
    layout->addWidget(error_summary);
  }

  preview = new QPlainTextEdit(this);
  preview->setReadOnly(true);
  preview->setWordWrapMode(QTextOption::WrapAtWordBoundaryOrAnywhere);
  preview->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  preview->setStyleSheet("font-size: 48px; padding: 18px; background-color: transparent; border: none;");
  enable_touch_scrollbar(preview);
  QScroller::grabGesture(preview->viewport(), QScroller::LeftMouseButtonGesture);
  layout->addWidget(preview, 1);

  if (!preset) {
    new C2LogHighlight(preview->document());
    preview->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    auto *scroll_hint = new QLabel(this);
    scroll_hint->setStyleSheet("font-size: 38px; color: #D0D0D0;");
    auto *scrollbar = preview->verticalScrollBar();
    const auto update_hint = [this, scroll_hint, scrollbar] {
      scroll_hint->setVisible(!preview->document()->isEmpty());
      scroll_hint->setText(scrollbar->value() < scrollbar->maximum()
                            ? tr("More log lines below. Swipe up or drag the scrollbar.")
                            : tr("End of the log excerpt."));
    };
    connect(preview, &QPlainTextEdit::textChanged, scroll_hint, update_hint);
    connect(scrollbar, &QScrollBar::rangeChanged, scroll_hint, update_hint);
    connect(scrollbar, &QScrollBar::valueChanged, scroll_hint, update_hint);
    update_hint();
    layout->addWidget(scroll_hint);

    auto *state_check = new QTimer(this);
    connect(state_check, &QTimer::timeout, this, [this] {
      if (!canOpenDiagnostics(QUIState::ui_state)) reject();
    });
    state_check->start(100);
  }

  if (!preset && Hardware::EON()) {
    auto *route_options = new QHBoxLayout;
    route_log = new QCheckBox(tr("Attach driving log"), this);
    route_video = new QCheckBox(tr("Include front-camera video"), this);
    record_action = new QPushButton(tr("Enable driving log recording"), this);
    collect_recent = new QPushButton(tr("Collect recent drive"), this);
    const auto checkbox_style = R"(
      QCheckBox { font-size: 40px; spacing: 18px; }
      QCheckBox::indicator { width: 38px; height: 38px; border: 3px solid #D0D0D0; border-radius: 8px; }
      QCheckBox::indicator:checked { background: #3298F2; }
    )";
    for (auto *checkbox : {route_log, route_video}) {
      checkbox->setStyleSheet(checkbox_style);
      checkbox->hide();
      route_options->addWidget(checkbox);
    }
    for (auto *button : {record_action, collect_recent}) {
      button->setStyleSheet("font-size: 40px;");
      button->hide();
      route_options->addWidget(button);
    }
    route_options->addStretch(1);
    layout->addLayout(route_options);
    route_hint = new QLabel(this);
    route_progress = new QLabel(this);
    for (auto *label : {route_hint, route_progress}) {
      label->setTextFormat(Qt::PlainText);
      label->setWordWrap(true);
      label->setStyleSheet("font-size: 34px; color: #D0D0D0;");
      label->hide();
      layout->addWidget(label);
    }
    route_meter = new QProgressBar(this);
    route_meter->setRange(0, 100);
    route_meter->setTextVisible(false);
    route_meter->setFixedHeight(14);
    route_meter->hide();
    layout->addWidget(route_meter);
    connect(route_log, &QCheckBox::toggled, this, [this] {
      if (!route_log->isChecked()) route_video->setChecked(false);
      setRouteOptions();
    });
    connect(record_action, &QPushButton::clicked, this, &C2ReportDialog::enableRouteRecording);
    connect(collect_recent, &QPushButton::clicked, this, [this] { loadPreview("process"); });
    auto *route_timer = new QTimer(this);
    connect(route_timer, &QTimer::timeout, this, &C2ReportDialog::updateRouteProgress);
    route_timer->start(1000);
    updateRouteProgress();
  }

  status = new QLabel(this);
  status->setTextFormat(Qt::PlainText);
  status->setWordWrap(true);
  status->setStyleSheet("font-size: 46px;");
  layout->addWidget(status);

  auto *buttons = new QHBoxLayout;
  auto *close = new QPushButton(tr("Close"), this);
  action = new QPushButton(loading ? tr("Retrieve from server") :
                           (preset ? tr("Save to server") : tr("Send error log")), this);
  buttons->addWidget(close);
  buttons->addWidget(action);
  if (!preset) {
    auto *help = new QPushButton(tr("Troubleshooting"), this);
    buttons->addWidget(help);
    connect(help, &QPushButton::clicked, this, [this] {
      if (busy || !canOpenDiagnostics(QUIState::ui_state)) return;
      const auto guidance = errorGuidance();
      RichTextDialog dialog(guidance.join("<br><br>"), tr("Close"), this, 44);
      auto *state_check = new QTimer(&dialog);
      connect(state_check, &QTimer::timeout, &dialog, [&dialog] {
        if (!C2ReportDialog::canOpenDiagnostics(QUIState::ui_state)) dialog.reject();
      });
      state_check->start(100);
      dialog.exec();
    });
  }
  if (kind == "preset-import") {
    preset_one = new QPushButton(tr("To Preset 1"), this);
    preset_two = new QPushButton(tr("To Preset 2"), this);
    for (auto *button : {preset_one, preset_two}) {
      button->hide();
      buttons->addWidget(button);
    }
    connect(preset_one, &QPushButton::clicked, this, [this] { importPreset(1); });
    connect(preset_two, &QPushButton::clicked, this, [this] { importPreset(2); });
  }
  for (int index = 0; index < buttons->count(); ++index) {
    buttons->itemAt(index)->widget()->setStyleSheet("font-size: 60px;");
  }
  layout->addLayout(buttons);
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  connect(action, &QPushButton::clicked, this, &C2ReportDialog::transfer);

  if (loading) {
    preview->setPlainText(tr("Enter your preset code to open the settings saved on the server."));
  } else {
    loadPreview(kind, message);
  }
}

void C2ReportDialog::loadPreview(const QString &source, const QString &message) {
  if (busy) return;
  const bool preset = source.startsWith("preset");
  if (route_log) {
    route_log->setChecked(true);
    route_video->setChecked(true);
  }
  action->setEnabled(false);
  if (collect_recent) collect_recent->setEnabled(false);
  status->setText(tr("Preparing preview…"));
  run(preset ? QStringList{"preset"} : QStringList{"collect", source}, message.toUtf8(),
      [this, preset, source](const QJsonObject &data) {
    payload = data;
    if (!preset) kind = source;
    showPayload(data);
    const bool has_text = !data.value("message").toString().isEmpty() || !data.value("log").toString().isEmpty();
    if (preset) {
      const bool has_parameters = !data.value("parameters").toObject().isEmpty();
      action->setEnabled(has_parameters);
      status->setText(has_parameters ? tr("Saving replaces the server backup for this preset code.") :
                                        tr("No data is available to send."));
    } else {
      action->setEnabled(has_text);
      const auto segments = data.value("_route").toObject().value("segments").toArray();
      status->setText(has_text ? tr("Review the excerpt before sending it to opkr.o-r.kr.") :
                       (segments.isEmpty() ? tr("No data is available to send.") :
                                            tr("No text error was found. You can send the driving log.")));
      setRouteOptions();
    }
  });
}

void C2ReportDialog::setRouteOptions() {
  if (!route_log) return;
  Params params;
  const bool logger_enabled = params.getBool("OpkrEnableLogger");
  const bool pending = params.getBool("C2LoggerRebootRequired");
  const int segments = payload.value("_route").toObject().value("segments").toArray().size();
  const bool available = logger_enabled && !pending && segments > 0;
  const bool attaching = available && route_log->isChecked();
  record_action->setVisible(!logger_enabled);
  collect_recent->setVisible(logger_enabled && !pending && !available && kind != "preset");
  collect_recent->setEnabled(!busy);
  route_log->setVisible(available);
  route_video->setVisible(available);
  route_video->setEnabled(attaching && !busy);
  route_hint->setVisible(true);
  if (pending) {
    route_hint->setText(tr("Reboot to start recording, reproduce the issue, then send the report again."));
  } else if (!logger_enabled) {
    route_hint->setText(tr("Driving log recording is off."));
  } else if (!available) {
    route_hint->setText(tr("No segment was recorded for this report. Reproduce the issue or collect the most recent drive."));
  } else if (attaching) {
    route_hint->setText(tr("Segments: %1. Route data can contain location and still images. Video is optional.").arg(segments));
  } else {
    route_hint->setText(tr("Attach the recorded segment if the text log does not explain the issue."));
  }
  action->setEnabled(!busy && (attaching || !payload.value("message").toString().isEmpty() ||
                               !payload.value("log").toString().isEmpty()));
}

void C2ReportDialog::enableRouteRecording() {
  if (busy || !canOpenDiagnostics(QUIState::ui_state)) return;
  if (!ConfirmationDialog::confirm(tr("Turn on driving log recording? The setting takes effect after reboot."), this) ||
      !canOpenDiagnostics(QUIState::ui_state)) return;
  Params params;
  if (params.putBool("C2LoggerRebootRequired", true) != 0 || params.putBool("OpkrEnableLogger", true) != 0) {
    params.remove("C2LoggerRebootRequired");
    status->setText(tr("Could not save the driving log setting."));
    return;
  }
  setRouteOptions();
}

void C2ReportDialog::updateRouteProgress() {
  const QDir queue("/data/.opkr-c2-route-reports");
  const auto files = queue.entryList({"*.json"}, QDir::Files, QDir::Time);
  const QString name = route_receipt.isEmpty() ? (files.isEmpty() ? QString{} : files.first()) : route_receipt + ".json";
  QFile file(queue.absoluteFilePath(name));
  if (name.isEmpty() || !file.open(QIODevice::ReadOnly)) {
    route_progress->hide();
    route_meter->hide();
    return;
  }
  const auto data = QJsonDocument::fromJson(file.read(4096)).object();
  const auto state = data.value("state").toString();
  const double total = data.value("total").toDouble();
  const double sent = data.value("sent").toDouble();
  const int percent = total > 0 ? std::clamp(static_cast<int>(100 * sent / total), 0, 100) : 0;
  QString description;
  if (state == "waiting") description = tr("Waiting for the driving segment to finish.");
  else if (state == "preparing") description = tr("Preparing the driving files.");
  else if (state == "offroad") description = tr("The camera video will be compressed after driving ends.");
  else if (state == "encoding") description = tr("Compressing front-camera video.");
  else if (state == "uploading" && total > 0) {
    constexpr double mib = 1024 * 1024;
    description = percent == 100 ? tr("Verifying that the server saved the driving log.") :
                  tr("Uploading driving log · %1% (%2 / %3 MiB)")
                      .arg(percent).arg(sent / mib, 0, 'f', 1).arg(total / mib, 0, 'f', 1);
  } else if (state == "uploading") description = tr("Uploading the driving log.");
  else if (state == "retry") description = tr("Driving log upload will retry automatically.");
  else if (state == "uploaded") description = tr("Driving log uploaded.");
  else if (state == "uploaded_no_video") description = tr("Driving log uploaded. Some requested video is unavailable.");
  else if (state == "missing") description = tr("The selected driving segment could not be finalized or found.");
  else if (state == "too_large") description = tr("The driving log exceeds the server attachment size limit.");
  else if (state == "failed") description = tr("The driving log could not be uploaded.");
  if (description.isEmpty()) return;
  route_progress->setText(tr("%1 · %2").arg(data.value("receipt").toString()).arg(description));
  route_progress->show();
  route_meter->setVisible(state == "uploading" && total > 0);
  route_meter->setValue(percent);
}

void C2ReportDialog::run(const QStringList &arguments, const QByteArray &data,
                         const std::function<void(const QJsonObject &)> &completed) {
  auto *process = new QProcess(this);
  busy = true;
  connect(process, &QProcess::started, this, [process, data] {
    process->write(data);
    process->closeWriteChannel();
  });
  const auto finish = [this, process, completed](bool ok) {
    busy = false;
    const auto response = ok ? QJsonDocument::fromJson(process->readAllStandardOutput()).object() : QJsonObject{};
    process->disconnect(this);
    process->deleteLater();
    completed(response);
  };
  connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          [finish](int code, QProcess::ExitStatus exit_status) { finish(code == 0 && exit_status == QProcess::NormalExit); });
  connect(process, &QProcess::errorOccurred, this,
          [finish](QProcess::ProcessError error) { if (error == QProcess::FailedToStart) finish(false); });
  QTimer::singleShot(22000, process, [process] { if (process->state() != QProcess::NotRunning) process->kill(); });
  process->start("python3", QStringList{"/data/openpilot/selfdrive/c2_error_report.py"} + arguments);
}

QStringList C2ReportDialog::errorGuidance() const {
  static const QRegularExpression event_pattern(R"(\[([A-Za-z][A-Za-z0-9]*)\])");
  const QString event = event_pattern.match(payload.value("message").toString()).captured(1);
  QString summary;
  QString steps;
  if (event == "canError") {
    summary = tr("Vehicle CAN messages are missing or delayed.");
    steps = tr("Park safely and switch the vehicle off before checking the harness and CAN connectors. Verify that the selected vehicle and SCC/MDPS wiring match the installation. For 0x420 (1056), inspect SCC11 reception on the configured SCC bus. Do not bypass CAN checks. If it recurs, enable driving log recording and send a report.");
  }
  else if (event == "processNotRunning") {
    summary = tr("A required process has stopped.");
    steps = tr("Check the process names marked [STOPPED] or with a minus sign in [PROCESSES]. Save and send the error report before restarting the device while parked. If it recurs, include a driving log for analysis.");
  }
  else if (event == "controlsUnresponsive" || event == "controlsWaiting") {
    summary = tr("The control process is not responding or has not started.");
    steps = tr("Drive manually and park safely. Check for stopped processes or a traceback in the diagnostic log. Send the report before restarting the device while parked. If it recurs, include a driving log.");
  }
  else if (event == "commIssue" || event == "commIssueAvgFreq") {
    summary = tr("Communication between internal services is interrupted or delayed.");
    steps = tr("While parked, check for stopped processes, overheating and heavy background apps. Send the error report, then restart the device. Include a driving log if it recurs.");
  }
  else if (event == "cameraMalfunction" || event == "roadCameraError" || event == "driverCameraError" || event == "wideRoadCameraError") {
    summary = tr("A camera is not providing valid frames.");
    steps = tr("Park safely and restart the device. Check the camera preview. If the error persists, send the report and request a camera or connector inspection with the device powered off.");
  }
  else if (event == "modeldLagging" || event == "plannerError") {
    summary = tr("Model processing is delayed or path planning has failed.");
    steps = tr("While parked, check device temperature and stop unnecessary apps. Send the report before restarting. If it recurs, attach a driving log and front-camera video.");
  }
  else if (event == "usbError") {
    summary = tr("Communication with the vehicle interface is interrupted.");
    steps = tr("Park and power off before checking the USB cable, connectors and interface power. Replace a damaged cable. If it recurs, send the error report.");
  }
  else if (event == "radarFault") {
    summary = tr("The radar reported a fault or its data is unavailable.");
    steps = tr("Check the vehicle radar warning and whether the radar cover is obstructed. While parked, verify the vehicle selection and radar wiring settings. If the vehicle warning persists, request a vehicle inspection. Send a driving log for analysis.");
  }
  else if (event == "lowMemory") {
    summary = tr("The device is running low on memory.");
    steps = tr("While parked, close unnecessary apps and restart the device. If it recurs, send the diagnostic log and driving log.");
  }
  else if (event == "overheat") {
    summary = tr("The device temperature is too high.");
    steps = tr("Park safely and let the device cool. Check ventilation, the cooling fan and direct sunlight. Resume use after the temperature returns to normal. If it recurs, request a cooling-system inspection.");
  }
  else {
    summary = tr("Review the error message and diagnostic log below.");
    steps = tr("The exact cause cannot be determined from this message alone. While parked, enable driving log recording, reproduce the issue and send a report. Attach front-camera video when the road scene is relevant.");
  }
  if (!event.isEmpty()) summary += "\n" + tr("Event: %1").arg(event);
  return {summary, steps};
}

void C2ReportDialog::showPayload(const QJsonObject &data) {
  if (error_summary) error_summary->setText(errorGuidance().first());
  QStringList lines;
  const auto revision = data.value("revision").toString();
  if (!revision.isEmpty()) lines << tr("Git revision %1").arg(revision);
  if (kind.startsWith("preset")) {
    const auto parameters = data.value("parameters").toObject();
    for (auto it = parameters.constBegin(); it != parameters.constEnd(); ++it) lines << it.key() + " = " + it.value().toString();
  } else {
    lines << data.value("message").toString() << data.value("log").toString();
  }
  preview->setPlainText(lines.join('\n').trimmed());
}

void C2ReportDialog::transfer() {
  const bool preset = kind.startsWith("preset");
  if (busy || (!preset && !canOpenDiagnostics(QUIState::ui_state))) return;
  const bool loading = kind == "preset-view" || kind == "preset-import";
  QString code;
  if (preset) {
    code = InputDialog::getText(tr("Preset identification code"), this,
                                tr("Enter your own code (4–64 letters, numbers, - or _), or a recovery code."), true, 4).trimmed();
    if (code.isEmpty()) return;
  }
  const bool attaching = !preset && route_log && route_log->isVisible() && route_log->isChecked();
  if (!preset && !attaching) {
    if (!ConfirmationDialog::confirm(tr("Only the tmux diagnostic log will be sent. The actual driving log will not be sent. Enable driving log recording for detailed analysis.\n\nSend without a driving log?"), this)) return;
  }
  if (!preset && !canOpenDiagnostics(QUIState::ui_state)) return;
  action->setEnabled(false);
  if (preset_one) {
    preset_one->hide();
    preset_two->hide();
  }
  status->setText(loading ? tr("Retrieving settings…") : tr("Sending…"));
  const QJsonObject request{{"report", payload}, {"token", code},
                            {"drive_log", attaching},
                            {"video", attaching && route_video && route_video->isChecked()}};
  if (route_log) route_log->setEnabled(false);
  if (route_video) route_video->setEnabled(false);
  run({loading ? "view" : "send"}, QJsonDocument(request).toJson(QJsonDocument::Compact),
      [this](const QJsonObject &data) { result(data); });
}

void C2ReportDialog::importPreset(int slot) {
  if (busy || !ConfirmationDialog::confirm(tr("Replace local Preset %1 with these settings?").arg(slot), this)) return;
  run({"import", QString::number(slot)}, QJsonDocument(payload.value("parameters").toObject()).toJson(QJsonDocument::Compact),
      [this](const QJsonObject &data) { result(data); });
}

void C2ReportDialog::result(const QJsonObject &data) {
  const auto outcome = data.value("status").toString();
  if (route_log && outcome != "sent") {
    route_log->setEnabled(true);
    setRouteOptions();
  } else {
    action->setEnabled(outcome != "sent");
  }
  if (outcome == "sent") {
    const auto receipt = data.value("receipt").toString();
    status->setText(tr("Saved on server. Reference %1").arg(receipt));
    if (route_progress && data.value("drive").toString() == "waiting") {
      route_receipt = receipt;
      updateRouteProgress();
    } else if (data.value("drive").toString() == "failed") {
      status->setText(tr("Error report %1 saved, but the driving log could not be queued.").arg(receipt));
      route_log->setEnabled(true);
      setRouteOptions();
    }
    const auto recovery_code = data.value("recovery_code").toString();
    if (!recovery_code.isEmpty()) {
      preview->setPlainText(tr("Keep this recovery code to retrieve your settings on a replacement C2.\n\n%1").arg(recovery_code));
    } else if (data.value("recovery_revoked").toBool()) {
      preview->setPlainText(tr("The recovery code was revoked. You can still use your personal code on this C2."));
    }
  } else if (outcome == "loaded") {
    payload = data;
    showPayload(data);
    status->setText(tr("Server settings retrieved."));
    if (preset_one) {
      preset_one->show();
      preset_two->show();
    }
  } else if (outcome == "imported") {
    status->setText(tr("Saved %1 settings to the local preset.").arg(data.value("count").toInt()));
  } else if (outcome == "token") {
    status->setText(tr("The code is invalid or revoked. Enter another code."));
  } else if (outcome == "report_auth") {
    status->setText(tr("The server could not authenticate this C2 for error reporting."));
  } else if (outcome == "preset_format") {
    status->setText(tr("Use 4–64 letters, numbers, - or _ for the preset code."));
  } else if (outcome == "registration") {
    status->setText(kind.startsWith("preset") ? tr("Register this C2 before using a personal preset code.")
                                              : tr("Register this C2 before sending error logs."));
  } else if (outcome == "missing") {
    status->setText(tr("No settings have been saved for this code."));
  } else if (outcome == "limited") {
    status->setText(tr("The server limit was reached. Try again later."));
  } else if (outcome == "drive_missing") {
    status->setText(tr("The selected driving log is no longer available."));
  } else if (outcome == "drive_queue_full") {
    status->setText(tr("Please wait for the pending driving logs to upload."));
  } else if (outcome == "offroad") {
    status->setText(tr("Save to a local preset while off-road."));
  } else {
    status->setText(tr("Could not complete the request. Check the connection and try again."));
  }
}

// Update Info

UpdateInfoDialog::UpdateInfoDialog(const QString &summary, const QVector<Commit> &commits,
                               QWidget *parent) : QDialogBase(parent) {
  QFrame *container = new QFrame(this);
  container->setStyleSheet("QFrame { background-color: #1B1B1B; }");
  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(32, 32, 32, 32);

  QLabel *title = new QLabel(tr("UPDATE"), this);
  title->setAlignment(Qt::AlignHCenter);
  title->setStyleSheet("font-size: 70px; font-weight: bold; color: #AEFF82;");
  main_layout->addWidget(title, 0, Qt::AlignTop | Qt::AlignHCenter);

  QLabel *prompt = new QLabel(summary, this);
  prompt->setTextFormat(Qt::PlainText);
  prompt->setWordWrap(true);
  prompt->setAlignment(Qt::AlignLeft);
  prompt->setStyleSheet("font-size: 50px; font-weight: light; color: #FFFFFF; margin: 45px;");
  auto *summary_view = new ScrollView(prompt, this);
  enable_touch_scrollbar(summary_view);
  main_layout->addWidget(summary_view, 1);

  QHBoxLayout *btn_layout = new QHBoxLayout();
  btn_layout->setSpacing(30);
  main_layout->addLayout(btn_layout);

  auto *cancel_btn = new QPushButton(tr("Cancel"));
  auto *detail_btn = new QPushButton(tr("Detail"));
  auto *confirm_btn = new QPushButton(tr("Update"));
  btn_layout->addWidget(cancel_btn);
  btn_layout->addWidget(detail_btn);
  btn_layout->addWidget(confirm_btn);
  connect(cancel_btn, &QPushButton::clicked, this, &UpdateInfoDialog::reject);
  connect(detail_btn, &QPushButton::clicked, this, [this, commits]() { showCommits(commits); });
  connect(confirm_btn, &QPushButton::clicked, this, &UpdateInfoDialog::accept);

  QVBoxLayout *outer_layout = new QVBoxLayout(this);
  outer_layout->setContentsMargins(30, 30, 30, 30);
  outer_layout->addWidget(container);
}

void UpdateInfoDialog::showCommits(const QVector<Commit> &commits) {
  class CommitListDialog : public QDialogBase {
  public:
    explicit CommitListDialog(QWidget *parent) : QDialogBase(parent) {}
  } dialog(this);
  auto *layout = new QVBoxLayout(&dialog);
  layout->setContentsMargins(45, 35, 45, 35);
  auto *title = new QLabel(tr("Update commits"), &dialog);
  title->setStyleSheet("font-size: 58px; font-weight: bold; color: #AEFF82;");
  layout->addWidget(title);

  auto *list = new QListWidget(&dialog);
  list->setStyleSheet("QListWidget { background-color: #1B1B1B; font-size: 42px; }"
                      "QListWidget::item { padding: 14px; border-bottom: 1px solid #505050; }");
  list->setWordWrap(true);
  list->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  list->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  QScroller::grabGesture(list->viewport(), QScroller::LeftMouseButtonGesture);
  enable_touch_scrollbar(list);
  for (const auto &commit : commits) {
    list->addItem(commit.subject + '\n' + commit.date + "  " + commit.hash);
  }
  layout->addWidget(list, 1);
  connect(list, &QListWidget::itemClicked, &dialog, [&dialog, list, &commits](QListWidgetItem *item) {
    const auto &commit = commits.at(list->row(item));
    QString text = "<b>" + commit.subject.toHtmlEscaped() + "</b><br>" +
                   (commit.date + "  " + commit.hash).toHtmlEscaped();
    if (!commit.body.isEmpty()) {
      text += "<br><br>" + commit.body.toHtmlEscaped().replace('\n', "<br>");
    }
    if (!commit.files.isEmpty()) {
      text += "<br><br><b>" + tr("Changed files (%1)").arg(commit.files.size()) + "</b><br>" +
              commit.files.mid(0, 10).join('\n').toHtmlEscaped().replace('\n', "<br>");
      if (commit.files.size() > 10) {
        text += "<br>" + tr("And %1 more files").arg(commit.files.size() - 10);
      }
    }
    RichTextDialog::alert(text, &dialog);
  });
  auto *back_btn = new QPushButton(tr("Back"), &dialog);
  connect(back_btn, &QPushButton::clicked, &dialog, &QDialog::accept);
  layout->addWidget(back_btn);
  dialog.exec();
}

bool UpdateInfoDialog::confirm(const QString &summary, const QVector<Commit> &commits, QWidget *parent) {
  UpdateInfoDialog d(summary, commits, parent);
  return d.exec();
}

GitProgressDialog::GitProgressDialog(const QString &title, QWidget *parent) : QDialogBase(parent) {
  setWindowModality(Qt::WindowModal);
  setWindowFlag(Qt::WindowCloseButtonHint, false);
  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(120, 80, 120, 80);
  layout->addStretch();
  auto *heading = new QLabel(title, this);
  heading->setStyleSheet("font-size: 65px; font-weight: bold;");
  layout->addWidget(heading);
  stage = new QLabel(tr("Preparing Git operation…"), this);
  stage->setStyleSheet("font-size: 48px;");
  layout->addWidget(stage);
  progress = new QProgressBar(this);
  progress->setRange(0, 0);
  progress->setMinimumHeight(45);
  layout->addWidget(progress);
  detail = new QLabel(this);
  detail->setTextFormat(Qt::PlainText);
  detail->setWordWrap(true);
  detail->setStyleSheet("font-size: 36px;");
  layout->addWidget(detail);
  layout->addStretch();
}

void GitProgressDialog::reject() {
  if (parentWidget() && !parentWidget()->isVisible()) QDialogBase::reject();
}

QString GitProgressDialog::target() {
  return Hardware::EON() ? "c2" : "any";
}

void GitProgressDialog::readProgress(const QByteArray &data) {
  pending += data;
  pending.replace('\r', '\n');
  int newline;
  while ((newline = pending.indexOf('\n')) >= 0) {
    const QString line = QString::fromLocal8Bit(pending.left(newline)).trimmed();
    pending.remove(0, newline + 1);
    if (line.isEmpty()) continue;
    if (line.startsWith("OPKR_GIT_")) {
      progress->setRange(0, 0);
      detail->clear();
      errorDetail.clear();
      if (line == "OPKR_GIT_FETCH") stage->setText(tr("Connecting to Git and downloading…"));
      else if (line == "OPKR_GIT_VALIDATE") stage->setText(tr("Verifying the Git revision…"));
      else if (line == "OPKR_GIT_APPLY") stage->setText(tr("Applying changes…"));
      else if (line == "OPKR_GIT_FORCE") stage->setText(tr("Checkout failed. Overwriting with the remote branch…"));
      else if (line == "OPKR_GIT_REBOOT") stage->setText(tr("Rebooting the device…"));
      else if (line == "OPKR_GIT_INCOMPATIBLE") errorDetail = tr("This branch does not have a verified C2 build target.");
      else if (line == "OPKR_GIT_STALE") errorDetail = tr("The Git revision changed. Reload and try again.");
      continue;
    }
    detail->setText(line.right(240));
    if (line.contains("fatal:", Qt::CaseInsensitive) || line.contains("error:", Qt::CaseInsensitive) ||
        (errorDetail.isEmpty() && !line.contains('%'))) {
      errorDetail = line.right(300);
    }
    static const QRegularExpression percent("(\\d{1,3})%");
    const auto match = percent.match(line);
    if (match.hasMatch()) {
      progress->setRange(0, 100);
      progress->setValue(qBound(0, match.captured(1).toInt(), 100));
    }
  }
}

void GitProgressDialog::run(QWidget *parent, const QString &title, const QStringList &args, Completion completion) {
  static QPointer<GitProgressDialog> active;
  if (active) {
    completion(false, {}, tr("Another Git operation is running."), parent->isVisible());
    return;
  }
  auto *dialog = new GitProgressDialog(title, parent);
  active = dialog;
  auto *process = new QProcess(dialog);
  connect(process, &QProcess::readyReadStandardError, dialog, [dialog, process]() {
    dialog->readProgress(process->readAllStandardError());
  });
  const auto finish = [dialog, process, completion](bool success, const QString &processError) {
    process->disconnect(dialog);
    dialog->readProgress(process->readAllStandardError() + '\n');
    const bool visible = dialog->isVisible() && dialog->parentWidget()->isVisible();
    const QString error = processError.isEmpty() ? dialog->errorDetail : processError;
    const QByteArray output = process->readAllStandardOutput();
    dialog->hide();
    active.clear();
    dialog->deleteLater();
    completion(success, output, error, visible);
  };
  connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), dialog,
          [finish](int code, QProcess::ExitStatus status) { finish(code == 0 && status == QProcess::NormalExit, {}); });
  connect(process, &QProcess::errorOccurred, dialog, [process, finish](QProcess::ProcessError error) {
    if (error == QProcess::FailedToStart) finish(false, process->errorString());
  });
  setMainWindow(dialog);
  process->start("/usr/bin/bash", QStringList{"/data/openpilot/selfdrive/assets/addon/script/git_ui.sh"} + args);
}

GitPullCancel::GitPullCancel(const QStringList &commits, QWidget *parent) : QDialogBase(parent) {
  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(60, 60, 60, 60);
  auto *title = new QLabel(tr("Select a commit you want to go back and then press Ok to apply"), this);
  title->setStyleSheet("font-size: 50px; font-weight: bold; color: #AEFF82;");
  layout->addWidget(title);
  auto *list = new QListWidget;
  list->setStyleSheet("font-size: 45px; color: #FFFFFF;");
  for (const auto &entry : commits) {
    const QString hash = entry.section(',', 0, 0);
    auto *item = new QListWidgetItem(hash.left(10) + entry.mid(hash.size()), list);
    item->setData(Qt::UserRole, hash);
  }
  layout->addWidget(new ScrollView(list, this), 1);

  auto *buttons = new QHBoxLayout;
  layout->addLayout(buttons);
  auto *ok = new QPushButton(tr("Ok"), this);
  auto *cancel = new QPushButton(tr("Cancel"), this);
  buttons->addWidget(ok);
  buttons->addWidget(cancel);
  ok->setEnabled(false);
  connect(list, &QListWidget::currentItemChanged, this, [ok](QListWidgetItem *item) { ok->setEnabled(item != nullptr); });
  connect(ok, &QPushButton::clicked, this, [this, list]() {
    const auto *item = list->currentItem();
    if (!item) return;
    const QString hash = item->data(Qt::UserRole).toString();
    if (ConfirmationDialog::confirm(tr("This will run below command: git reset --hard ") + hash.left(10), this)) {
      selection = hash;
      accept();
    }
  });
  connect(cancel, &QPushButton::clicked, this, &GitPullCancel::reject);
}

QString GitPullCancel::select(const QStringList &commits, QWidget *parent) {
  GitPullCancel dialog(commits, parent);
  return dialog.exec() == QDialog::Accepted ? dialog.selection : QString();
}
