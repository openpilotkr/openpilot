#include "selfdrive/ui/qt/spinner.h"

#include <cerrno>
#include <cstdio>
#include <unistd.h>

#include <QApplication>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QPainter>
#include <QString>
#include <QTransform>
#include <QTimer>

#include "selfdrive/hardware/hw.h"
#include "selfdrive/ui/qt/qt_window.h"

TrackWidget::TrackWidget(QWidget *parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);
  setFixedSize(spinner_size);

  // pre-compute all the track imgs. make this a gif instead?
  QPixmap comma_img = QPixmap("../assets/img_spinner_comma.png").scaled(spinner_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  QPixmap track_img = QPixmap("../assets/img_spinner_track.png").scaled(spinner_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);

  QTransform transform(1, 0, 0, 1, width() / 2, height() / 2);
  QPixmap pm(spinner_size);
  QPainter p(&pm);
  p.setRenderHint(QPainter::SmoothPixmapTransform);
  for (int i = 0; i < track_imgs.size(); ++i) {
    p.resetTransform();
    p.fillRect(0, 0, spinner_size.width(), spinner_size.height(), Qt::black);
    p.drawPixmap(0, 0, comma_img);
    p.setTransform(transform.rotate(360 / spinner_fps));
    p.drawPixmap(-width() / 2, -height() / 2, track_img);
    track_imgs[i] = pm.copy();
  }

  m_anim.setDuration(1000);
  m_anim.setStartValue(0);
  m_anim.setEndValue(int(track_imgs.size() -1));
  m_anim.setLoopCount(-1);
  m_anim.start();
  connect(&m_anim, SIGNAL(valueChanged(QVariant)), SLOT(update()));
}

void TrackWidget::paintEvent(QPaintEvent *event) {
  QPainter painter(this);
  painter.drawPixmap(0, 0, track_imgs[m_anim.currentValue().toInt()]);
}

// Spinner

Spinner::Spinner(QWidget *parent) : QWidget(parent) {
  btElapsed.start();
  QGridLayout *main_layout = new QGridLayout(this);
  main_layout->setSpacing(0);
  main_layout->setMargin(200);

  main_layout->addWidget(new TrackWidget(this), 0, 0, Qt::AlignHCenter | Qt::AlignVCenter);

  text = new QLabel();
  text->setWordWrap(true);
  text->setVisible(false);
  text->setAlignment(Qt::AlignCenter);
  main_layout->addWidget(text, 1, 0, Qt::AlignHCenter);

  progress_row = new QWidget();
  auto *progress_layout = new QHBoxLayout(progress_row);
  progress_layout->setContentsMargins(0, 0, 0, 0);
  progress_layout->setSpacing(26);
  progress_bar = new QProgressBar();
  progress_bar->setRange(0, 100);
  progress_bar->setTextVisible(false);
  progress_bar->setFixedHeight(20);
  progress_layout->addWidget(progress_bar);
  progress_label = new QLabel();
  progress_label->setObjectName("buildPercentage");
  progress_label->setFixedWidth(160);
  progress_layout->addWidget(progress_label);
  progress_row->hide();
  main_layout->addWidget(progress_row, 1, 0, Qt::AlignHCenter);

  build_detail = new QLabel();
  build_detail->setObjectName("buildDetail");
  build_detail->setAlignment(Qt::AlignCenter);
  build_detail->setTextFormat(Qt::PlainText);
  build_detail->setFixedSize(1280, 84);
  build_detail->setVisible(false);
  main_layout->addWidget(build_detail, 2, 0, Qt::AlignHCenter);

  ip_label = new QLabel();
  ip_label->setObjectName("buildIp");
  main_layout->addWidget(ip_label, 0, 0, Qt::AlignRight | Qt::AlignTop);

  bt_label = new QLabel();
  bt_label->setObjectName("buildElapsed");
  main_layout->addWidget(bt_label, 0, 0, Qt::AlignLeft | Qt::AlignTop);

  setStyleSheet(R"(
    Spinner {
      background-color: black;
    }
    QLabel {
      color: white;
      font-size: 80px;
      background-color: transparent;
    }
    QLabel#buildDetail, QLabel#buildIp, QLabel#buildElapsed, QLabel#buildPercentage {
      font-size: 60px;
    }
    QProgressBar {
      background-color: #373737;
      width: 1000px;
      border solid white;
      border-radius: 10px;
    }
    QProgressBar::chunk {
      border-radius: 10px;
      background-color: white;
    }
  )");

  notifier = new QSocketNotifier(fileno(stdin), QSocketNotifier::Read);
  QObject::connect(notifier, &QSocketNotifier::activated, this, &Spinner::update);

  QObject::connect(&status_timer, &QTimer::timeout, this, &Spinner::update_status);
  status_timer.setTimerType(Qt::PreciseTimer);
  status_timer.start(1000);
  update_status();
}

void Spinner::update_status() {
  const auto format_time = [](qint64 seconds) {
    return QString("%1:%2").arg(seconds / 60, 2, 10, QChar('0')).arg(seconds % 60, 2, 10, QChar('0'));
  };
  if (compile_elapsed.isValid()) {
    const auto elapsed_ms = compile_elapsed.elapsed();
    const auto elapsed = elapsed_ms / 1000;
    const auto work_seconds = work_started_at >= 0 ? (elapsed_ms - work_started_at) / 1000 : 0;
    const int progress = progress_bar->value();
    const int estimate_progress = weighted_progress >= 0 ? weighted_progress : 10 * progress;
    QString estimated = "--:--";
    constexpr qint64 estimate_interval = 5;
    if (progress_bar->maximum() == 100 && progress < 100 && estimate_progress > 0) {
      if (work_seconds - estimate_updated_at >= estimate_interval) {
        const auto remaining = (work_seconds * (1000 - estimate_progress) + estimate_progress - 1) / estimate_progress;
        // Keep the total ahead of the elapsed time until the next estimate refresh.
        estimated_total_seconds = elapsed + qMax(remaining, estimate_interval);
        estimate_updated_at = work_seconds;
      }
      if (estimated_total_seconds > elapsed) estimated = "~" + format_time(estimated_total_seconds);
    }
    bt_label->setText(format_time(elapsed) + "/" + estimated);
  } else {
    bt_label->setText(format_time(btElapsed.elapsed() / 1000));
  }

  QString wifi_ip, other_ip;
  for (const auto &interface : QNetworkInterface::allInterfaces()) {
    const auto flags = interface.flags();
    if (!flags.testFlag(QNetworkInterface::IsUp) || flags.testFlag(QNetworkInterface::IsLoopBack)) continue;
    for (const auto &entry : interface.addressEntries()) {
      const auto address = entry.ip();
      if (address.protocol() != QAbstractSocket::IPv4Protocol || address.isNull() || address.toIPv4Address() == 0 ||
          address.isInSubnet(QHostAddress("169.254.0.0"), 16)) continue;

      if (interface.name().startsWith("wlan") || interface.name().startsWith("wifi")) {
        wifi_ip = address.toString();
      } else if (other_ip.isEmpty()) {
        other_ip = address.toString();
      }
    }
  }
  const QString ip = wifi_ip.isEmpty() ? other_ip : wifi_ip;
  ip_label->setText(ip.isEmpty() ? "IP: --" : "IP: " + ip);
}

void Spinner::show_message(const QByteArray &line) {
  if (line.isEmpty()) return;

  if (line == "build-time: 0") {
    compile_elapsed.start();
    work_started_at = -1;
    weighted_progress = -1;
    estimate_updated_at = 0;
    estimated_total_seconds = 0;
    status_timer.start();
    text->hide();
    progress_bar->setRange(0, 0);
    progress_label->setText("--%");
    progress_row->show();
    build_detail->hide();
    update_status();
    return;
  }
  if (line == "build-work-start" && compile_elapsed.isValid()) {
    work_started_at = compile_elapsed.elapsed();
    return;
  }
  static const QByteArray weight_prefix = "build-weighted-progress: ";
  if (line.startsWith(weight_prefix)) {
    bool number = false;
    const int weight = line.mid(weight_prefix.size()).toInt(&number);
    if (number && weight >= 0 && weight < 1000) weighted_progress = weight;
    return;
  }
  static const QByteArray file_prefix = "build-file: ";
  if (line.startsWith(file_prefix)) {
    show_build_file(line.mid(file_prefix.size()));
    return;
  }

  static const QByteArray prefix = "build-progress: ";
  const int separator = line.indexOf('\t');
  const bool detailed = line.startsWith(prefix) && separator >= prefix.size();
  bool number = false;
  int progress = (detailed ? line.mid(prefix.size(), separator - prefix.size()) : line).toInt(&number);

  text->setVisible(!number);
  progress_row->setVisible(number);
  if (number) {
    progress_bar->setRange(0, 100);
    progress_bar->setValue(qBound(0, progress, 100));
    progress_label->setText(QString::number(progress_bar->value()) + "%");
    if (detailed) show_build_file(line.mid(separator + 1));
  } else {
    text->setText(QString::fromUtf8(line));
    build_detail->hide();
  }
}

void Spinner::show_build_file(const QByteArray &file) {
  build_detail->setVisible(!file.isEmpty());
  build_detail->setText(build_detail->fontMetrics().elidedText(QString::fromUtf8(file), Qt::ElideMiddle, build_detail->width()));
}

void Spinner::update(int n) {
  char buffer[4096];
  const auto count = HANDLE_EINTR(read(n, buffer, sizeof(buffer)));
  if (count <= 0) {
    notifier->setEnabled(false);
    return;
  }

  pending_input.append(buffer, static_cast<int>(count));
  int end;
  while ((end = pending_input.indexOf('\n')) >= 0) {
    show_message(pending_input.left(end));
    pending_input.remove(0, end + 1);
  }
}

int main(int argc, char *argv[]) {
  initApp();
  QApplication a(argc, argv);
  Spinner spinner;
  setMainWindow(&spinner);
  return a.exec();
}
