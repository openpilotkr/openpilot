#pragma once

#include <functional>

#include <QDialog>
#include <QLabel>
#include <QJsonObject>
#include <QLineEdit>
#include <QString>
#include <QVBoxLayout>
#include <QWidget>
#include <QListWidget>
#include <QVector>

#include "selfdrive/ui/qt/widgets/keyboard.h"
#include "selfdrive/common/params.h"

struct Alert;
struct UIState;
class QPlainTextEdit;
class QCheckBox;
class QProgressBar;
class QPushButton;

class QDialogBase : public QDialog {
  Q_OBJECT

protected:
  QDialogBase(QWidget *parent);
  bool eventFilter(QObject *o, QEvent *e) override;

public slots:
  int exec() override;
};

class InputDialog : public QDialogBase {
  Q_OBJECT

public:
  explicit InputDialog(const QString &title, QWidget *parent, const QString &subtitle = "", bool secret = false);
  static QString getText(const QString &title, QWidget *parent, const QString &substitle = "",
                         bool secret = false, int minLength = -1, const QString &defaultText = "");
  QString text();
  void setMessage(const QString &message, bool clearInputField = true);
  void setMinLength(int length);
  void show();

private:
  int minLength;
  QLineEdit *line;
  Keyboard *k;
  QLabel *label;
  QLabel *sublabel;
  QVBoxLayout *main_layout;
  QPushButton *eye_btn;

private slots:
  void handleEnter();

signals:
  void cancel();
  void emitText(const QString &text);
};

class ConfirmationDialog : public QDialogBase {
  Q_OBJECT

public:
  explicit ConfirmationDialog(const QString &prompt_text, const QString &confirm_text,
                              const QString &cancel_text, QWidget* parent);
  static bool alert(const QString &prompt_text, QWidget *parent);
  static bool confirm(const QString &prompt_text, QWidget *parent);
};

// larger ConfirmationDialog for rich text
class RichTextDialog : public QDialogBase {
  Q_OBJECT

public:
  explicit RichTextDialog(const QString &prompt_text, const QString &btn_text, QWidget *parent, int text_size = 40,
                          const QString &cancel_text = {});
  static bool alert(const QString &prompt_text, QWidget *parent);
};

class MultiOptionDialog : public QDialogBase {
  Q_OBJECT

public:
  explicit MultiOptionDialog(const QString &prompt_text, const QStringList &l, const QString &current, QWidget *parent);
  static QString getSelection(const QString &prompt_text, const QStringList &l, const QString &current, QWidget *parent);
  QString selection;
};

class C2ReportDialog : public QDialogBase {
  Q_OBJECT

public:
  explicit C2ReportDialog(const QString &kind, const QString &message, QWidget *parent);
  static bool canOpenDiagnostics(const UIState &s);
  static QString alertDetails(const Alert &alert, const UIState &s);

private:
  void run(const QStringList &arguments, const QByteArray &payload,
           const std::function<void(const QJsonObject &)> &completed);
  void transfer();
  void importPreset(int slot);
  void loadPreview(const QString &source, const QString &message = {});
  void setRouteOptions();
  void enableRouteRecording();
  void updateRouteProgress();
  QStringList errorGuidance() const;
  void showPayload(const QJsonObject &data);
  void result(const QJsonObject &data);

  QString kind;
  QJsonObject payload;
  QPlainTextEdit *preview;
  QLabel *status;
  QLabel *error_summary = nullptr;
  QPushButton *action;
  QPushButton *preset_one = nullptr;
  QPushButton *preset_two = nullptr;
  QPushButton *record_action = nullptr;
  QPushButton *collect_recent = nullptr;
  QCheckBox *route_log = nullptr;
  QCheckBox *route_video = nullptr;
  QLabel *route_hint = nullptr;
  QLabel *route_progress = nullptr;
  QProgressBar *route_meter = nullptr;
  QString route_receipt;
  bool busy = false;
};

// UpdateInfoDialog
class UpdateInfoDialog : public QDialogBase {
  Q_OBJECT

public:
  struct Commit {
    QString hash, date, subject, body;
    QStringList files;
  };

  explicit UpdateInfoDialog(const QString &summary, const QVector<Commit> &commits, QWidget *parent);
  static bool confirm(const QString &summary, const QVector<Commit> &commits, QWidget *parent);

private:
  void showCommits(const QVector<Commit> &commits);
};

class GitProgressDialog : public QDialogBase {
  Q_OBJECT

public:
  using Completion = std::function<void(bool, const QByteArray &, const QString &, bool)>;
  static void run(QWidget *parent, const QString &title, const QStringList &args, Completion completion);
  static QString target();

  void reject() override;

private:
  GitProgressDialog(const QString &title, QWidget *parent);
  void readProgress(const QByteArray &data);
  QLabel *stage;
  QLabel *detail;
  QProgressBar *progress;
  QByteArray pending;
  QString errorDetail;
};

// Git Pull Restore
class GitPullCancel : public QDialogBase {
  Q_OBJECT

public:
  static QString select(const QStringList &commits, QWidget *parent);

private:
  GitPullCancel(const QStringList &commits, QWidget *parent);
  QString selection;
};
