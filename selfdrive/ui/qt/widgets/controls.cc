#include "selfdrive/ui/qt/widgets/controls.h"

#include <cmath>
#include <cstdlib>
#include <QPainter>
#include <QStyleOption>
#include <QTextDocument>

#include "selfdrive/ui/qt/widgets/input.h"

QFrame *horizontal_line(QWidget *parent) {
  QFrame *line = new QFrame(parent);
  line->setFrameShape(QFrame::StyledPanel);
  line->setStyleSheet(R"(
    margin-left: 40px;
    margin-right: 40px;
    border-width: 1px;
    border-bottom-style: solid;
    border-color: gray;
  )");
  line->setFixedHeight(2);
  return line;
}

AbstractControl::AbstractControl(const QString &title, const QString &desc, const QString &icon, QWidget *parent) : QFrame(parent) {
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);

  QVBoxLayout *main_layout = new QVBoxLayout(this);
  main_layout->setMargin(0);

  hlayout = new QHBoxLayout;
  hlayout->setMargin(0);
  hlayout->setSpacing(20);

  auto *leading = new QWidget(this);
  leading->setFixedSize(80, 80);
  auto *leading_layout = new QHBoxLayout(leading);
  leading_layout->setContentsMargins(0, 0, 0, 0);
  hlayout->addWidget(leading);

  if (desc.isEmpty() && !icon.isEmpty()) {
    icon_label = new QLabel(leading);
    icon_label->setPixmap(QPixmap(icon).scaledToWidth(80, Qt::SmoothTransformation));
    icon_label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    leading_layout->addWidget(icon_label);
  }

  help_button = new QPushButton("?", leading);
  help_button->setFixedSize(80, 80);
  help_button->setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border: 2px solid #747474;
      border-radius: 40px;
      color: #E4E4E4;
      background-color: #343434;
      font-size: 46px;
      font-weight: 600;
      text-align: center;
    }
    QPushButton:pressed, QPushButton:focus { background-color: #4A4A4A; }
  )");
  leading_layout->addWidget(help_button);

  title_label = new ElidedLabel(this);
  title_label->setTextFormat(Qt::PlainText);
  title_label->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  title_label->setFixedHeight(100);
  title_label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  title_label->setStyleSheet("font-size: 50px; font-weight: 400;");
  hlayout->addWidget(title_label, 1);
  setTitle(title);
  setDescription(desc);
  main_layout->addLayout(hlayout);

  connect(help_button, &QPushButton::clicked, this, [this]() {
    emit showDescription();
    if (description.trimmed().isEmpty()) return;
    const QString body = Qt::mightBeRichText(description) ? description :
                         QString("<p>%1</p>").arg(description.toHtmlEscaped().replace("\n", "<br>"));
    const QString prompt = QString("<h2>%1</h2>%2").arg(title_label->text().toHtmlEscaped(), body);
    RichTextDialog dialog(prompt, tr("Close"), this);
    dialog.exec();
  });
}

void AbstractControl::setDescription(const QString &desc) {
  description = desc;
  help_button->setVisible(!description.isEmpty() && !title_label->text().isEmpty());
  if (icon_label) icon_label->setVisible(description.isEmpty());
}

void AbstractControl::setTitle(const QString &title, bool show_label) {
  title_label->setText(title);
  title_label->setVisible(show_label && !title.isEmpty());
#ifndef QT_NO_ACCESSIBILITY
  help_button->setAccessibleName(tr("Help for %1").arg(title));
#endif
  help_button->setVisible(!description.isEmpty() && !title.isEmpty());
}

//  MenuControl

MenuControl::MenuControl( const QString &str_param, const QString &title, const QString &desc, const QString &icon, QWidget *parent ) 
  : AbstractControl( title, desc, icon, parent )
{
  m_nDelta = 10;
  m_nMax = 100;
  m_nMin = 0;
  m_nValue = 0;

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  auto str = QString::fromStdString( params.get( str_param.toStdString() ) );
  float value = str.toDouble();
  m_dValue = value;

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");

  btnminus.setFixedSize(150, 100);
  btnminus.setText("－");
  hlayout->addWidget(&btnminus);
  
  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    m_dValue -= m_nDelta;
    if (m_dValue < m_nMin) {
      m_dValue = m_nMin;
    }
    QString values = QString::number(m_dValue);
    params.put( str_param.toStdString() , values.toStdString());

    refresh();
  });


  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setFixedSize(150, 100);
  btnplus.setText("＋");
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    m_dValue += m_nDelta;
    if (m_dValue > m_nMax) {
      m_dValue = m_nMax;
    }
    QString values = QString::number(m_dValue);
    params.put( str_param.toStdString(), values.toStdString());
    refresh();
  });
  refresh();
}

void MenuControl::refresh() 
{
  QString values = QString::number( m_dValue );

  int count = m_strList.size();
  if( count > 0 )
  {
    int  nMenu = m_dValue;
    
    if( 0 <= nMenu && nMenu <= count )
      values = m_strList[nMenu];
  }
  else if( !m_strValue.isEmpty() )
  {
   // float  fDelta = std::abs(m_nValue - m_dValue);
   // printf( "MenuControl %f  %f \n", m_nValue, fDelta);
    if( m_nValue == m_dValue  )
        values = m_strValue;
  }


  label.setText( values );
}

void MenuControl::SetString( const QString strList )
{
  m_strList = strList.split(",");
}

void MenuControl::SetString( float nValue, const QString str )
{
  m_nValue = nValue;
  m_strValue = str;
}

// controls
ButtonControl::ButtonControl(const QString &title, const QString &text, const QString &desc, QWidget *parent,
                             int button_text_size)
  : AbstractControl(title, desc, "", parent) {
  btn.setText(text);
  btn.setStyleSheet(QString(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: %1px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #4a4a4a;
    }
    QPushButton:disabled {
      color: #33E4E4E4;
    }
  )").arg(button_text_size));
  btn.setFixedSize(250, 100);
  QObject::connect(&btn, &QPushButton::clicked, this, &ButtonControl::clicked);
  hlayout->addWidget(&btn);
}



ToggleControl::ToggleControl(const QString &title, const QString &desc, const QString &icon, const QString &param, QWidget *parent)
    : ToggleControl(title, desc, icon, false, parent) {
  state_param = param.toStdString();
}

void ToggleControl::showEvent(QShowEvent *event) {
  AbstractControl::showEvent(event);
  if (!state_param.empty()) {
    toggle.setPosition(Params().getBool(state_param));
  }
}

// ElidedLabel

ElidedLabel::ElidedLabel(QWidget *parent) : ElidedLabel({}, parent) {}

ElidedLabel::ElidedLabel(const QString &text, QWidget *parent) : QLabel(text.trimmed(), parent) {
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
  setMinimumWidth(1);
}

void ElidedLabel::resizeEvent(QResizeEvent* event) {
  QLabel::resizeEvent(event);
  lastText_ = elidedText_ = "";
}

void ElidedLabel::paintEvent(QPaintEvent *event) {
  const QString curText = text();
  if (curText != lastText_) {
    elidedText_ = fontMetrics().elidedText(curText, Qt::ElideRight, contentsRect().width());
    lastText_ = curText;
  }

  QPainter painter(this);
  drawFrame(&painter);
  QStyleOption opt;
  opt.initFrom(this);
  style()->drawItemText(&painter, contentsRect(), alignment(), opt.palette, isEnabled(), elidedText_, foregroundRole());
}
