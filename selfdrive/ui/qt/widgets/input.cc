#include "selfdrive/ui/qt/widgets/input.h"

#include <QPushButton>
#include <QButtonGroup>
#include <QProcess>
#include <QProgressBar>
#include <QPointer>
#include <QRegularExpression>
#include <QScroller>

#include "selfdrive/hardware/hw.h"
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
                               QWidget *parent) : QDialogBase(parent) {
  QFrame *container = new QFrame(this);
  container->setStyleSheet("QFrame { background-color: #1B1B1B; }");
  QVBoxLayout *main_layout = new QVBoxLayout(container);
  main_layout->setContentsMargins(20, 20, 20, 20);

  QLabel *prompt = new QLabel(prompt_text, this);
  prompt->setWordWrap(true);
  prompt->setAlignment(Qt::AlignLeft);
  prompt->setTextFormat(Qt::RichText);
  prompt->setStyleSheet("font-size: 40px; font-weight: light; color: #C9C9C9; margin: 25px;");
  auto *scroll = new ScrollView(prompt, this);
  enable_touch_scrollbar(scroll);
  main_layout->addWidget(scroll, 1, Qt::AlignTop);

  // confirm button
  QPushButton* confirm_btn = new QPushButton(btn_text);
  main_layout->addWidget(confirm_btn);
  QObject::connect(confirm_btn, &QPushButton::clicked, this, &QDialog::accept);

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
