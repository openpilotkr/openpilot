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
  QProgressBar *progress_bar;
  QSocketNotifier *notifier;
  QLabel *ip_label;
  QLabel *bt_label;
  QLabel *build_detail;
  QByteArray pending_input;
  QElapsedTimer btElapsed;
  QElapsedTimer compile_elapsed;
  QTimer status_timer;
  qint64 compile_estimate = 0;

  void update_status();
  void show_message(const QByteArray &line);

public slots:
  void update(int n);
};
