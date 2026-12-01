#include <array>

#include <QByteArray>
#include <QLabel>
#include <QPixmap>
#include <QProgressBar>
#include <QSocketNotifier>
#include <QVariantAnimation>
#include <QWidget>
#include <QHostAddress>
#include <QNetworkInterface>
#include <QAbstractSocket>
#include <QElapsedTimer>
#include <QTimer>

constexpr int spinner_fps = 30;
constexpr QSize spinner_size = QSize(360, 360);

class TrackWidget : public QWidget  {
  Q_OBJECT
public:
  TrackWidget(QWidget *parent = nullptr);

private:
  void paintEvent(QPaintEvent *event) override;
  std::array<QPixmap, spinner_fps> track_imgs;
  QVariantAnimation m_anim;
};

class Spinner : public QWidget {
  Q_OBJECT

public:
  explicit Spinner(QWidget *parent = 0);

private:
  QLabel *text;
  QWidget *progress_row;
  QProgressBar *progress_bar;
  QLabel *progress_label;
  QSocketNotifier *notifier;
  QLabel *ip_label;
  QLabel *bt_label;
  QLabel *build_detail;
  QByteArray pending_input;
  QElapsedTimer btElapsed;
  QElapsedTimer compile_elapsed;
  QTimer status_timer;
  qint64 work_started_at = -1;
  int weighted_progress = -1;
  qint64 estimate_updated_at = 0;
  qint64 estimated_total_seconds = 0;

  void update_status();
  void show_message(const QByteArray &line);
  void show_build_file(const QByteArray &file);

public slots:
  void update(int n);
};
