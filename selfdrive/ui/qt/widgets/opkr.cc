#include <algorithm>
#include <iterator>

#include <QHBoxLayout>
#include <QTextStream>
#include <QFile>
#include <QNetworkReply>

#include <QProcess>
#include <QRegularExpression>
#include <QTemporaryDir>
#include <QDir>
#include <QAction>
#include <QAbstractItemView>
#include <QMenu>
#include <QDateTime>
#include <QVBoxLayout>

#include "selfdrive/common/params.h"
#include "selfdrive/hardware/hw.h"

#include "selfdrive/ui/qt/api.h"
#include "selfdrive/ui/qt/offroad/settings.h"
#include "selfdrive/ui/qt/widgets/input.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"

#include "selfdrive/ui/qt/widgets/opkr.h"


CLateralControlGroup::CLateralControlGroup() : CGroupWidget( tr("Lateral Control(Reboot)") ) 
{
  QString str_param = "LateralControlMethod";

  auto str = QString::fromStdString( params.get( str_param.toStdString() ) );
  int value = str.toInt();
  m_nMethod = value;     


  // label
  method_label = new QPushButton("method"); // .setAlignment(Qt::AlignVCenter|Qt::AlignHCenter);
  method_label->setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
  )");
  method_label->setFixedSize(420, 100);
  auto *help = new AbstractControl("", tr("Selects the steering algorithm. PID, INDI, LQR and TORQUE each have their own tuning values. MULTI selects among them by speed or steering angle. Restart C2 to apply a method change."));
  help->setTitle(tr("Lateral Control(Reboot)"), false);
  help->setFixedWidth(80);
  hlayout->addWidget(help, 0, Qt::AlignVCenter);
  hlayout->addWidget(method_label);
  connect(method_label, &QPushButton::clicked, [=]() {
    m_nMethod += 1;
    if( m_nMethod >= LAT_ALL )
      m_nMethod = 0;

    QString values = QString::number(m_nMethod);
    params.put( str_param.toStdString(), values.toStdString());      
    refresh();
  });

  FramePID( CreateBoxLayout(LAT_PID) );
  FrameINDI( CreateBoxLayout(LAT_INDI) );
  FrameLQR( CreateBoxLayout(LAT_LQR) );
  FrameTORQUE( CreateBoxLayout(LAT_TOROUE));
  FrameMULTI( CreateBoxLayout(LAT_MULTI) );

  refresh();
}

void  CLateralControlGroup::FramePID(QVBoxLayout *layout)
{
  // QVBoxLayout *pBoxLayout = CreateBoxLayout(LAT_PID);

    layout->addWidget(new PidKp());
    layout->addWidget(new PidKi());
    layout->addWidget(new PidKd());
    layout->addWidget(new PidKf());
}


void  CLateralControlGroup::FrameINDI(QVBoxLayout *layout)
{
 //  QVBoxLayout *pBoxLayout = CreateBoxLayout(LAT_INDI);
   
    layout->addWidget(new InnerLoopGain());
    layout->addWidget(new OuterLoopGain());
    layout->addWidget(new TimeConstant());
    layout->addWidget(new ActuatorEffectiveness());
}

void  CLateralControlGroup::FrameLQR(QVBoxLayout *layout)
{
 //  QVBoxLayout *layout = CreateBoxLayout(LAT_LQR);
   
    layout->addWidget(new Scale());
    layout->addWidget(new LqrKi());
    layout->addWidget(new DcGain());
}


void  CLateralControlGroup::FrameTORQUE(QVBoxLayout *layout)
{
  // QVBoxLayout *layout = CreateBoxLayout(LAT_TOROUE);
   
    layout->addWidget(new TorqueMaxLatAccel());
    layout->addWidget(new TorqueKp());
    layout->addWidget(new TorqueKf());
    layout->addWidget(new TorqueKi());
    layout->addWidget(new TorqueFriction());
    layout->addWidget(new TorqueUseAngle());
    layout->addWidget(new TorqueAngDeadZone());
}



void  CLateralControlGroup::FrameMULTI(QVBoxLayout *layout)
{
  // QVBoxLayout *layout = CreateBoxLayout(LAT_MULTI);
    layout->addWidget(new MultipleLatSelect());
    layout->addWidget(new MultipleLateralSpeed());
    layout->addWidget(new MultipleLateralAngle());

    layout->addWidget(new AbstractControl("[3.TORQUE]", tr("Controls steering torque from the requested lateral acceleration. The fields below tune the response, feedforward and friction compensation."),"../assets/offroad/icon_shell.png"));
    FrameTORQUE( layout );
    layout->addWidget(new AbstractControl("[2.LQR]", tr("Uses a vehicle model and feedback to calculate steering. The fields below adjust the model gain, accumulated error correction and output scale."),"../assets/offroad/icon_shell.png"));
    FrameLQR( layout );
    layout->addWidget(new AbstractControl("[1.INDI]", tr("Uses measured steering response to correct the steering command. The fields below tune the angle and steering-rate feedback loops and the actuator model."),"../assets/offroad/icon_shell.png"));
    FrameINDI( layout );
    layout->addWidget(new AbstractControl("[0.PID]", tr("Uses current steering angle error, accumulated error and the rate of change to correct steering. The fields below tune these effects and the feedforward contribution."),"../assets/offroad/icon_shell.png"));
    FramePID( layout );
}


void CLateralControlGroup::refresh( int nID )
{
  CGroupWidget::refresh( m_nMethod );
 

  QString  str;
  switch( m_nMethod )
  {
    case LAT_PID : str = "0.PID"; break;
    case LAT_INDI : str = "1.INDI";  break;
    case LAT_LQR : str = "2.LQR";  break;
    case LAT_TOROUE : str = "3.TORQUE";  break;
    case LAT_MULTI : str = "4.MULTI";  break;
  }

  method_label->setText( str ); 
}


CLongControlGroup::CLongControlGroup() : CGroupWidget( tr("Long Control") ) 
{
   QVBoxLayout *pBoxLayout = CreateBoxLayout();

  //pBoxLayout->addWidget(new LabelControl("〓〓〓〓〓〓〓【 LONGCONTROL 】〓〓〓〓〓〓〓", ""));
  pBoxLayout->addWidget(new CustomTRToggle());
  pBoxLayout->addWidget(new CruiseGapTR());
  pBoxLayout->addWidget(new DynamicTRGap());
  pBoxLayout->addWidget(new DynamicTRUD());
  pBoxLayout->addWidget(new DynamicTRBySpeed());
  pBoxLayout->addWidget(new RadarLongHelperOption());
  pBoxLayout->addWidget(new StoppingDistAdjToggle());
  pBoxLayout->addWidget(new StoppingDist());
  pBoxLayout->addWidget(new E2ELongToggle());
  pBoxLayout->addWidget(new StopAtStopSignToggle());
  pBoxLayout->addWidget(new StockDecelonCamToggle());
  //pBoxLayout->addWidget(new RadarDisableToggle());
  //pBoxLayout->addWidget(new UseRadarTrackToggle());
}


CPandaGroup::CPandaGroup() : CGroupWidget( tr("Panda Values") ) 
{
   QVBoxLayout *pBoxLayout = CreateBoxLayout();

  pBoxLayout->addWidget(new MaxSteer());
  pBoxLayout->addWidget(new MaxRTDelta());
  pBoxLayout->addWidget(new MaxRateUp());
  pBoxLayout->addWidget(new MaxRateDown());


  const char* p_edit_go = "/data/openpilot/selfdrive/assets/addon/script/p_edit.sh ''";
  auto peditbtn = new ButtonControl(tr("Change Panda Values"), tr("RUN"));
  QObject::connect(peditbtn, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Apply the changed panda value. Do you want to proceed? It automatically reboots."), this)){
      std::system(p_edit_go);
    }
  });
  pBoxLayout->addWidget(peditbtn);
}  


CGitGroup::CGitGroup(void *p) : CGroupWidget( tr("Git Branch Change") ) 
{
   QVBoxLayout *pBoxLayout = CreateBoxLayout();



  auto gitresetbtn = new ButtonControl(tr("Git Reset"), tr("RUN"));
  connect(gitresetbtn, &ButtonControl::clicked, this, [this]() {
    if (!ConfirmationDialog::confirm(tr("Apply the latest commitment details of Remote Git after forced initialization of local changes. Do you want to proceed?"), this)) return;
    GitProgressDialog::run(this, tr("Git Reset"), {"reset", GitProgressDialog::target()},
                           [this](bool success, const QByteArray &, const QString &error, bool visible) {
      if (!success && visible) ConfirmationDialog::alert(tr("Git Reset failed.") + "\n" + error, this);
    });
  });

  auto gitpullcanceltbtn = new ButtonControl(tr("GitPull Restore"), tr("RUN"));
  connect(gitpullcanceltbtn, &ButtonControl::clicked, this, [this]() {
    GitProgressDialog::run(this, tr("GitPull Restore"), {"history"},
                           [this](bool success, const QByteArray &output, const QString &error, bool visible) {
      if (!visible) return;
      const auto commits = QString::fromUtf8(output).trimmed().split('\n', QString::SkipEmptyParts);
      if (!success || commits.isEmpty()) {
        ConfirmationDialog::alert(tr("Could not read the local Git history.") + "\n" + error, this);
        return;
      }
      const QString commit = GitPullCancel::select(commits, this);
      if (commit.isEmpty()) return;
      GitProgressDialog::run(this, tr("GitPull Restore"), {"restore", commit},
                             [this](bool success, const QByteArray &, const QString &error, bool visible) {
        if (!success && visible) ConfirmationDialog::alert(tr("GitPull Restore failed.") + "\n" + error, this);
      });
    });
  });

  pBoxLayout->addWidget( new SwitchOpenpilot() ); // opkr
  pBoxLayout->addWidget( new BranchSelectCombo() ); // opkr

  pBoxLayout->addWidget( gitresetbtn );
  pBoxLayout->addWidget( gitpullcanceltbtn );  
}

CUtilWidget::CUtilWidget( void *p ) : CGroupWidget( tr("Util Program") ) 
{
   QVBoxLayout *pBoxLayout = CreateBoxLayout();

   SoftwarePanel *parent = (SoftwarePanel*)p;

  const char* panda_flashing = "/data/openpilot/selfdrive/assets/addon/script/panda_flashing.sh";
  auto pandaflashingtbtn = new ButtonControl(tr("Panda Flashing(OLD)"), tr("RUN"));
  QObject::connect(pandaflashingtbtn, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Panda's green LED blinks quickly during panda flashing. Never turn off or disconnect the device arbitrarily. Do you want to proceed?"), this)) {
      std::system(panda_flashing);
    }
  });

  const char* panda_flashing_new = "/data/openpilot/panda/board/recover.sh";
  auto pandaflashingtbtn_new = new ButtonControl(tr("Panda Flashing(NEW)"), tr("RUN"));
  QObject::connect(pandaflashingtbtn_new, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Panda's green LED blinks quickly during panda flashing. Never turn off or disconnect the device arbitrarily. Do you want to proceed?"), this)) {
      std::system(panda_flashing_new);
    }
  });

  const char* open_settings = "am start -a android.intent.action.MAIN -n com.android.settings/.Settings";
  auto open_settings_btn = new ButtonControl(tr("Open Android Settings"), tr("RUN"));
  QObject::connect(open_settings_btn, &ButtonControl::clicked, [=]() {
    emit parent->closeSettings();
    std::system(open_settings);
  });
  const char* softkey = "am start com.gmd.hidesoftkeys/com.gmd.hidesoftkeys.MainActivity";
  auto softkey_btn = new ButtonControl(tr("SoftKey RUN/SET"), tr("RUN"));
  QObject::connect(softkey_btn, &ButtonControl::clicked, [=]() {
    emit parent->closeSettings();
    std::system(softkey);
  });
  auto mixplorer_btn = new ButtonControl(tr("RUN Mixplorer"), tr("RUN"));
  QObject::connect(mixplorer_btn, &ButtonControl::clicked, [=]() {
	  emit parent->closeSettings();
    std::system("/data/openpilot/selfdrive/assets/addon/script/run_mixplorer.sh");
  });
  auto harness_relay = new ButtonControl(tr("Remove Dash Err on Boot"), tr("RUN"));
  QObject::connect(harness_relay, &ButtonControl::clicked, [=]() {if (ConfirmationDialog::confirm(tr("Try to run this if you have dash errors on boot. This is caused by relay switch."), this)) {
    std::system("cp -f /data/openpilot/panda/board/main_relay.c /data/openpilot/panda/board/main.c");
    std::system("reboot");}});
  pBoxLayout->addWidget( pandaflashingtbtn );
  pBoxLayout->addWidget( pandaflashingtbtn_new );
  pBoxLayout->addWidget( harness_relay );
  pBoxLayout->addWidget( open_settings_btn );
  pBoxLayout->addWidget( softkey_btn );
  pBoxLayout->addWidget( mixplorer_btn );
}
CPresetWidget::CPresetWidget() : CGroupWidget( tr("Parameter Preset") ) 
{
  QVBoxLayout *pBoxLayout = CreateBoxLayout();
/*
  MenuControl *pMenu1 = new MenuControl( 
    "OpkrMaxSteeringAngle",
    "Driver to Steer Angle",
    "mprove the edge between the driver and the openpilot.",
    "../assets/offroad/icon_shell.png"    
    );
  pMenu1->SetControl( 10, 180, 5 );
  m_pBoxLayout->addWidget( pMenu1 );
*/
  // preset1 buttons
  QHBoxLayout *presetone_layout = new QHBoxLayout();
  presetone_layout->setSpacing(50);

  QPushButton *presetoneload_btn = new QPushButton(tr("Load Preset1"));
  presetoneload_btn->setStyleSheet("height: 120px;border-radius: 15px;background-color: #393939;");
  presetone_layout->addWidget(presetoneload_btn);
  connect(presetoneload_btn, &QPushButton::clicked, this, [this] { loadPreset(1); });

  QPushButton *presetonesave_btn = new QPushButton(tr("Save Preset1"));
  presetonesave_btn->setStyleSheet("height: 120px;border-radius: 15px;background-color: #393939;");
  presetone_layout->addWidget(presetonesave_btn);
  QObject::connect(presetonesave_btn, &QPushButton::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Do you want to save Preset1?"), this)) {
      QProcess::execute("/data/openpilot/selfdrive/assets/addon/script/save_preset1.sh");
    }
  });

  // preset2 buttons
  QHBoxLayout *presettwo_layout = new QHBoxLayout();
  presettwo_layout->setSpacing(50);

  QPushButton *presettwoload_btn = new QPushButton(tr("Load Preset2"));
  presettwoload_btn->setStyleSheet("height: 120px;border-radius: 15px;background-color: #393939;");
  presettwo_layout->addWidget(presettwoload_btn);
  connect(presettwoload_btn, &QPushButton::clicked, this, [this] { loadPreset(2); });

  QPushButton *presettwosave_btn = new QPushButton(tr("Save Preset2"));
  presettwosave_btn->setStyleSheet("height: 120px;border-radius: 15px;background-color: #393939;");
  presettwo_layout->addWidget(presettwosave_btn);
  QObject::connect(presettwosave_btn, &QPushButton::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Do you want to save Preset2?"), this)) {
      QProcess::execute("/data/openpilot/selfdrive/assets/addon/script/save_preset2.sh");
    }
  });

  auto paraminit_btn = new ButtonControl(tr("Parameters Init"), tr("RUN"));
  QObject::connect(paraminit_btn, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Initialize parameters. Changes in the EON menu are changed to the initial set value. Do you want to proceed?"), this)){
      QProcess::execute("/data/openpilot/selfdrive/assets/addon/script/init_param.sh");
    }
  });

  pBoxLayout->addLayout( presetone_layout );
  pBoxLayout->addLayout( presettwo_layout );
  if (Hardware::EON()) {
    const QVector<QPair<QString, QString>> server_actions = {
      {tr("Save user settings to server"), "preset"},
      {tr("View saved settings on server"), "preset-view"},
      {tr("Retrieve settings from server"), "preset-import"},
    };
    for (const auto &entry : server_actions) {
      auto *button = new ButtonControl(entry.first, tr("OPEN"), {}, nullptr, 44);
      connect(button, &ButtonControl::clicked, this, [this, mode = entry.second] {
        if (!Params().getBool("IsOffroad")) {
          ConfirmationDialog::alert(tr("Open server presets while off-road."), this);
          return;
        }
        C2ReportDialog dialog(mode, {}, this);
        dialog.exec();
      });
      pBoxLayout->addWidget(button);
    }
  }
  pBoxLayout->addWidget( paraminit_btn );


  main_layout->addStretch();
  refresh();
}

void CPresetWidget::loadPreset(int slot) {
  QFile file(QString("/data/preset%1").arg(slot));
  if (!file.open(QIODevice::ReadOnly)) {
    ConfirmationDialog::alert(tr("Could not read Preset %1. Save a preset first.").arg(slot), this);
    return;
  }
  const QByteArray contents = file.readAll();
  file.close();
  QStringList parameters;
  for (const QString &line : QString::fromUtf8(contents).split('\n')) {
    const int separator = line.indexOf(':');
    if (separator > 0) {
      parameters.append(QString("%1 = %2").arg(line.left(separator).trimmed(), line.mid(separator + 1).trimmed()).toHtmlEscaped());
    }
  }
  if (parameters.isEmpty()) {
    ConfirmationDialog::alert(tr("Preset %1 has no settings to load.").arg(slot), this);
    return;
  }

  const QString heading = tr("Preset %1 · %2 settings").arg(slot).arg(parameters.size());
  RichTextDialog review("<b>" + heading.toHtmlEscaped() + "</b><br><br>" + parameters.join("<br>"),
                        tr("Load preset"), this, 48, tr("Cancel"));
  if (review.exec() != QDialog::Accepted) return;

  if (!file.open(QIODevice::ReadOnly) || file.readAll() != contents) {
    ConfirmationDialog::alert(tr("Preset %1 changed. Review it again before loading.").arg(slot), this);
    return;
  }
  file.close();
  if (QProcess::execute(QString("/data/openpilot/selfdrive/assets/addon/script/load_preset%1.sh").arg(slot), {}) != 0) {
    ConfirmationDialog::alert(tr("Could not apply Preset %1.").arg(slot), this);
    return;
  }
  ConfirmationDialog::alert(tr("Applied %1 settings from Preset %2.").arg(parameters.size()).arg(slot), this);
}

void CPresetWidget::refresh( int nID )
{
  CGroupWidget::refresh( nID );

  
}



static const QString openpilot_path = "/data/openpilot";

static void reboot_after_branch_change() {
  QFile::remove(openpilot_path + "/prebuilt");
  QFile compiling("/data/opkr_compiling");
  if (compiling.open(QIODevice::WriteOnly)) compiling.close();
  QProcess::startDetached("reboot", QStringList{});
}

SwitchOpenpilot::SwitchOpenpilot() : ButtonControl(tr("Change Repo/Branch"), "", tr("Change to another open pilot code. You can change it by entering ID/repository/branch.")) {
  QObject::connect(this, &ButtonControl::clicked, [this]() {
    const QString user = InputDialog::getText(tr("First: Input the Git ID."), this, "github.com/<ID>/<Repository>.git -b <Branch>", false, 1, "openpilotkr");
    if (user.isEmpty()) return;
    const QString repo = InputDialog::getText(tr("Second: Input the repository."), this, "github.com/" + user + "/<Repository>.git -b <Branch>", false, 1, "openpilot");
    if (repo.isEmpty()) return;
    const QString branch = InputDialog::getText(tr("Last: Input the branch name."), this, "github.com/" + user + "/" + repo + ".git -b <Branch>", false, 1, Hardware::EON() ? "OPKR_C2" : "OPKR");
    if (branch.isEmpty()) return;
    static const QRegularExpression github_name("^[A-Za-z0-9_.-]+$");
    if (!github_name.match(user).hasMatch() || !github_name.match(repo).hasMatch()) {
      ConfirmationDialog::alert(tr("Check the GitHub owner, repository, and branch."), this);
      return;
    }
    const QString url = "https://github.com/" + user + "/" + repo + ".git";
    if (!ConfirmationDialog::confirm(tr("This will download the branch and takes a little time.") + "\n" +
                                     url + "\n" + tr("Branch: ") + branch, this)) return;

    QTemporaryDir candidate("/data/openpilot_candidate_XXXXXX");
    if (!candidate.isValid()) {
      ConfirmationDialog::alert(tr("Could not prepare a temporary installation directory."), this);
      return;
    }
    const QString candidatePath = candidate.path();
    candidate.setAutoRemove(false);
    setEnabled(false);
    GitProgressDialog::run(this, tr("Change Repo/Branch"), {"clone", GitProgressDialog::target(), url, branch, candidatePath},
                           [this, candidatePath](bool success, const QByteArray &, const QString &detail, bool visible) {
      setEnabled(true);
      QString error;
      if (!success) {
        error = tr("Could not download the selected branch.") + "\n" + detail;
      } else if (visible) {
        QDir dir;
        const QString backup = openpilot_path + "_" + QDateTime::currentDateTime().toString("yyyyMMddHHmmsszzz");
        if (!dir.rename(openpilot_path, backup)) {
          error = tr("Could not move the current installation.");
        } else if (!dir.rename(candidatePath, openpilot_path)) {
          const bool restored = dir.rename(backup, openpilot_path);
          error = restored ? tr("Could not install the selected branch.") :
                             tr("Could not restore the current installation. Backup: %1").arg(backup);
        } else {
          reboot_after_branch_change();
          return;
        }
      }
      QDir(candidatePath).removeRecursively();
      if (visible) ConfirmationDialog::alert(error, this);
    });
  });
  setText(tr("CHANGE"));
}


GitHash::GitHash() : AbstractControl(tr("Commit (Local/Remote)"), "", "") {

  QString lhash = QString::fromStdString(params.get("GitCommit").substr(0, 10));
  QString rhash = QString::fromStdString(params.get("GitCommitRemote").substr(0, 10));
  hlayout->addStretch(1);
  
  local_hash.setText(QString::fromStdString(params.get("GitCommit").substr(0, 10)));
  remote_hash.setText(QString::fromStdString(params.get("GitCommitRemote").substr(0, 10)));
  //local_hash.setAlignment(Qt::AlignVCenter);
  remote_hash.setAlignment(Qt::AlignVCenter);
  local_hash.setStyleSheet("color: #aaaaaa");
  if (lhash == rhash) {
    remote_hash.setStyleSheet("color: #aaaaaa");
  } else {
    remote_hash.setStyleSheet("color: #0099ff");
  }
  hlayout->addWidget(&local_hash);
  hlayout->addWidget(&remote_hash);
}

OpenpilotView::OpenpilotView() : AbstractControl(tr("Driving Camera"),
    tr("Preview the driving camera or use UI Preview to inspect sample navigation and vehicle indicators while parked.")) {
  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");

  btnc.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");

  btn.setFixedSize(220, 100);
  btnc.setFixedSize(220, 100);
  hlayout->addWidget(&btnc);
  hlayout->addWidget(&btn);
  if (Hardware::EON()) {
    hud_button.setText(tr("UI Preview"));
    hud_button.setFixedSize(220, 100);
    hud_button.setStyleSheet(btn.styleSheet());
    hlayout->addWidget(&hud_button);
    connect(&hud_button, &QPushButton::clicked, this, &OpenpilotView::showHudPreview);
  }

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    bool stat = params.getBool("IsOpenpilotViewEnabled");
    if (stat) {
      params.putBool("IsOpenpilotViewEnabled", false);
      QUIState::ui_state.scene.cal_view = false;
    } else {
      params.putBool("IsOpenpilotViewEnabled", true);
      QUIState::ui_state.scene.cal_view = false;
    }
    refresh();
  });
  QObject::connect(&btnc, &QPushButton::clicked, [=]() {
    bool stat = params.getBool("IsOpenpilotViewEnabled");
    if (stat) {
      params.putBool("IsOpenpilotViewEnabled", false);
      QUIState::ui_state.scene.cal_view = false;
    } else {
      params.putBool("IsOpenpilotViewEnabled", true);
      QUIState::ui_state.scene.cal_view = true;
    }
    refresh();
  });
  refresh();
}

void OpenpilotView::showEvent(QShowEvent *event) {
  AbstractControl::showEvent(event);
  refresh();
}

void OpenpilotView::refresh() {
  bool param = params.getBool("IsOpenpilotViewEnabled");
  QString car_param = QString::fromStdString(params.get("CarParams"));
  hud_button.setEnabled(!param && QUIState::ui_state.canPreviewHud());
  if (param) {
    btn.setText(tr("UNVIEW"));
    btnc.setText(tr("UNVIEW"));
  } else {
    btn.setText(tr("PREVIEW"));
    btnc.setText(tr("CALVIEW"));
  }
  if (car_param.length()) {
    btn.setEnabled(false);
    btnc.setEnabled(false);
  } else {
    btn.setEnabled(true);
    btnc.setEnabled(true);
  }
}

CarSelectCombo::CarSelectCombo() : AbstractControl("", tr("Select the exact vehicle model to use for identification and matching vehicle settings. Clear a manual selection to use automatic identification."), "") {
  setTitle(tr("Vehicle Selection"));
  combobox.setStyleSheet(R"(
    combobox-popup: 0;
    color: white;
    background-color: #393939;
    selection-background-color: #111;
    selection-color: yellow;
    border: 1px solid #555;
    border-radius: 12px;
    font-size: 42px;
    padding-left: 16px;
  )");

  combobox.addItem(tr("Select Your Car"));
  QFile carlistfile("/data/params/d/CarList");
  if (carlistfile.open(QIODevice::ReadOnly)) {
    QTextStream carname(&carlistfile);
    while (!carname.atEnd()) {
      QString line = carname.readLine();
      combobox.addItem(line);
    }
    carlistfile.close();
  }

  combobox.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  combobox.setMinimumContentsLength(12);
  combobox.setMaximumWidth(700);
  combobox.setFixedHeight(86);
  combobox.setMaxVisibleItems(8);
  combobox.view()->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  enable_touch_scrollbar(combobox.view());

  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");

  btn.setFixedSize(150, 100);

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    if (btn.text() == "UNSET") {
      if (ConfirmationDialog::confirm(tr("Do you want to unset?"), this)) {
        params.remove("CarModel");
        combobox.setCurrentIndex(0);
        refresh();
      }
    }
  });

  //combobox.view()->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);

  hlayout->addWidget(&combobox, 3);
  hlayout->addWidget(&btn);

  QObject::connect(&combobox, static_cast<void(QComboBox::*)(int)>(&QComboBox::activated), [=](int index)
  {
    combobox.itemData(combobox.currentIndex());
    QString str = combobox.currentText();
    if (combobox.currentIndex() != 0) {
      if (ConfirmationDialog::confirm(tr("Press OK to set your car as") + "\n" + str, this)) {
        params.put("CarModel", str.toStdString());
        int indi_cars[] = {8, 32, 39, 40, 41, 42, 43, 44, 45}; //R-MDPS type such as Genesis, Sonata Turbo, Sorento, Mohave
        int selected_car = combobox.currentIndex();
        bool go_indi = std::find(std::begin(indi_cars), std::end(indi_cars), selected_car) != std::end(indi_cars);
        if (go_indi) {
          params.put("LateralControlMethod", "1");
        }
      }
    }
    refresh();
  });
  refresh();
}

void CarSelectCombo::refresh() {
  QString selected_carname = QString::fromStdString(params.get("CarModel"));
  int index = combobox.findText(selected_carname);
  if (index >= 0) combobox.setCurrentIndex(index);
  if (selected_carname.length()) {
    btn.setEnabled(true);
    btn.setText(tr("UNSET"));
  } else {
    btn.setEnabled(false);
    btn.setText(tr("SET"));
  }
}

BranchSelectCombo::BranchSelectCombo() : ButtonControl("", tr("RELOAD"), tr("Choose the repository branch to install on the C2. The list is filtered to compatible code. The switch fetches the selected branch and restarts the device after applying it.")) {
  setTitle(tr("Software Branch"), false);
  combobox.setStyleSheet(R"(
    combobox-popup: 0;
    color: white;
    background-color: #393939;
    selection-background-color: #111;
    selection-color: yellow;
    border: 1px solid #555;
    border-radius: 12px;
    font-size: 42px;
    padding-left: 16px;
  )");

  combobox.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  combobox.setMinimumContentsLength(12);
  combobox.setMaximumWidth(760);
  combobox.setFixedHeight(86);
  combobox.setMaxVisibleItems(8);
  combobox.view()->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  enable_touch_scrollbar(combobox.view());
  combobox.addItem(tr("Select Branch you want to change"));

  connect(this, &ButtonControl::clicked, this, &BranchSelectCombo::refresh);
  hlayout->insertWidget(hlayout->count() - 1, &combobox, 1);
  hlayout->insertStretch(hlayout->count() - 1);

  connect(&combobox, QOverload<int>::of(&QComboBox::activated), this, [this](int index) {
    if (index == 0) return;
    const QString branch = combobox.itemText(index);
    combobox.setCurrentIndex(0);
    const QString current = QString::fromStdString(params.get("GitBranch"));
    if (branch == current) {
      ConfirmationDialog::alert(tr("Your branch is already") + " <" + current + ">.", this);
      return;
    }
    GitProgressDialog::run(this, tr("Changing branch"), {"checkout", GitProgressDialog::target(), branch},
                           [this](bool success, const QByteArray &, const QString &error, bool visible) {
      if (!success && visible) ConfirmationDialog::alert(tr("Could not check out the selected branch.") + "\n" + error, this);
    });
  });
}

void BranchSelectCombo::refresh() {
  GitProgressDialog::run(this, tr("Reloading branches"), {"branches", GitProgressDialog::target()},
                         [this](bool success, const QByteArray &refs, const QString &error, bool visible) {
    if (!success) {
      if (visible) ConfirmationDialog::alert(tr("Could not load branches.") + "\n" + error, this);
      return;
    }
    combobox.clear();
    combobox.addItem(tr("Select Branch you want to change"));
    for (const auto &line : refs.split('\n')) {
      const int offset = line.indexOf(' ');
      if (offset >= 0) combobox.addItem(QString::fromUtf8(line.mid(offset + 1)));
    }
  });
}

TimeZoneSelectCombo::TimeZoneSelectCombo() : AbstractControl("", tr("Select the time zone used for the C2 clock and local time display. Asia/Seoul matches Korean Standard Time."), "") {
  setTitle(tr("Time Zone"));
  combobox.setStyleSheet(R"(
    combobox-popup: 0;
    color: white;
    background-color: #393939;
    selection-background-color: #111;
    selection-color: yellow;
    border: 1px solid #555;
    border-radius: 12px;
    font-size: 42px;
    padding-left: 16px;
  )");

  combobox.addItem(tr("Select Your TimeZone"));
  QFile timezonelistfile("/data/openpilot/selfdrive/assets/addon/param/TimeZone");
  if (timezonelistfile.open(QIODevice::ReadOnly)) {
    QTextStream timezonename(&timezonelistfile);
    while (!timezonename.atEnd()) {
      QString line = timezonename.readLine();
      combobox.addItem(line);
    }
    timezonelistfile.close();
  }

  combobox.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  combobox.setMinimumContentsLength(12);
  combobox.setMaximumWidth(700);
  combobox.setFixedHeight(86);
  combobox.setMaxVisibleItems(8);
  combobox.view()->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  enable_touch_scrollbar(combobox.view());

  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");

  btn.setFixedSize(150, 100);

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    if (btn.text() == tr("UNSET")) {
      if (ConfirmationDialog::confirm(tr("Do you want to set default?"), this)) {
        params.put("OPKRTimeZone", "Asia/Seoul");
        refresh();
      }
    }
  });

  //combobox.view()->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);

  hlayout->addWidget(&combobox, 3);
  hlayout->addWidget(&btn);

  QObject::connect(&combobox, static_cast<void(QComboBox::*)(int)>(&QComboBox::activated), [=](int index)
  {
    combobox.itemData(combobox.currentIndex());
    QString str = combobox.currentText();
    if (combobox.currentIndex() != 0) {
      if (ConfirmationDialog::confirm(tr("Press OK to set your timezone as") + "\n" + str, this)) {
        params.put("OPKRTimeZone", str.toStdString());
      }
    }
    refresh();
  });
  refresh();
}

void TimeZoneSelectCombo::refresh() {
  QString selected_timezonename = QString::fromStdString(params.get("OPKRTimeZone"));
  if (selected_timezonename.isEmpty()) selected_timezonename = "Asia/Seoul";
  int index = combobox.findText(selected_timezonename);
  if (index >= 0) combobox.setCurrentIndex(index);
  btn.setEnabled(selected_timezonename != "Asia/Seoul");
  btn.setText(tr("UNSET"));
}

//UI
AutoShutdown::AutoShutdown() : AbstractControl(tr("EON AutoShutdown"), tr("EON is automatically turned off after the set time while the engine is turned off (offload) after driving (onload)."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoShutdown"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrAutoShutdown", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoShutdown"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 10) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("OpkrAutoShutdown", values.toStdString());
    refresh();
  });
  refresh();
}

void AutoShutdown::refresh() {
  QString option = QString::fromStdString(params.get("OpkrAutoShutdown"));
  if (option == "0") {
    label.setText(tr("AlwaysOn"));
  } else if (option == "1") {
    label.setText(tr("RightOff"));
  } else if (option == "2") {
    label.setText(tr("30sec"));
  } else if (option == "3") {
    label.setText(tr("1min"));
  } else if (option == "4") {
    label.setText(tr("3mins"));
  } else if (option == "5") {
    label.setText(tr("5mins"));
  } else if (option == "6") {
    label.setText(tr("10mins"));
  } else if (option == "7") {
    label.setText(tr("30mins"));
  } else if (option == "8") {
    label.setText(tr("1hour"));
  } else if (option == "9") {
    label.setText(tr("3hours"));
  } else if (option == "10") {
    label.setText(tr("5hours"));
  }
}

ForceShutdown::ForceShutdown() : AbstractControl(tr("EON ForceShutdown"), tr("If the screen is turned off while off-road without driving (on-road X), force it to turn off after a certain period of time. When a touch event occurs, the off time is reset."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrForceShutdown"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrForceShutdown", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrForceShutdown"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("OpkrForceShutdown", values.toStdString());
    refresh();
  });
  refresh();
}

void ForceShutdown::refresh() {
  QString option = QString::fromStdString(params.get("OpkrForceShutdown"));
  if (option == "0") {
    label.setText(tr("AlwaysOn"));
  } else if (option == "1") {
    label.setText(tr("1min"));
  } else if (option == "2") {
    label.setText(tr("3mins"));
  } else if (option == "3") {
    label.setText(tr("5mins"));
  } else if (option == "4") {
    label.setText(tr("10mins"));
  } else if (option == "5") {
    label.setText(tr("30mins"));
  }
}


VolumeControl::VolumeControl() : AbstractControl(tr("EON Volume Control(%)"), tr("Adjust the volume of EON. Android Default/Manual Settings"), "../assets/offroad/icon_shell.png") {

  effect.setSource(QUrl::fromLocalFile("/data/openpilot/selfdrive/assets/addon/sound/ding.wav"));
  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIVolumeBoost"));
    int value = str.toInt();
    value = value - 5;
    if (value <= -5) {
      value = -5;
    }
    QString values = QString::number(value);
    QUIState::ui_state.scene.nVolumeBoost = value;
    params.put("OpkrUIVolumeBoost", values.toStdString());
    playsound();
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIVolumeBoost"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    QUIState::ui_state.scene.nVolumeBoost = value;
    params.put("OpkrUIVolumeBoost", values.toStdString());
    playsound();
    refresh();
  });
  refresh();
}

void VolumeControl::refresh() {
  QString option = QString::fromStdString(params.get("OpkrUIVolumeBoost"));
  if (option == "0") {
    label.setText(tr("Default"));
  } else if (option == "-5") {
    label.setText(tr("Mute"));
  } else {
    label.setText(QString::fromStdString(params.get("OpkrUIVolumeBoost")));
  }
}

void VolumeControl::playsound() {
  float value = QUIState::ui_state.scene.nVolumeBoost;
  if (value > 1) {
    effect.setVolume(value * 0.01);
    effect.play();
  } else if (value >= 0) {
    effect.setVolume(0.5);
    effect.play();
  }
}

BrightnessControl::BrightnessControl() : AbstractControl(tr("EON Brightness Control(%)"), tr("Manually adjust the brightness of the EON screen."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIBrightness"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QUIState::ui_state.scene.brightness = value;
    QString values = QString::number(value);
    params.put("OpkrUIBrightness", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIBrightness"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 100) {
      value = 100;
    }
    QUIState::ui_state.scene.brightness = value;
    QString values = QString::number(value);
    params.put("OpkrUIBrightness", values.toStdString());
    refresh();
  });
  refresh();
}

void BrightnessControl::refresh() {
  QString option = QString::fromStdString(params.get("OpkrUIBrightness"));
  if (option == "0") {
    label.setText(tr("Auto"));
  } else {
    label.setText(QString::fromStdString(params.get("OpkrUIBrightness")));
  }
}

BrightnessOffControl::BrightnessOffControl() : AbstractControl(tr("Brightness at SCR Off(%)"), tr("When using the EON screen off function, the brightness is reduced according to the automatic brightness ratio."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIBrightnessOff"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QUIState::ui_state.scene.brightness_off = value;
    QString values = QString::number(value);
    params.put("OpkrUIBrightnessOff", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrUIBrightnessOff"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 100) {
      value = 100;
    }
    QUIState::ui_state.scene.brightness_off = value;
    QString values = QString::number(value);
    params.put("OpkrUIBrightnessOff", values.toStdString());
    refresh();
  });
  refresh();
}
void BrightnessOffControl::refresh() {
  QString option = QString::fromStdString(params.get("OpkrUIBrightnessOff"));
  if (option == "0") {
    label.setText(tr("Dark"));
  } else if (option == "5") {
    label.setText(tr("MinBr"));
  } else {
    label.setText(QString::fromStdString(params.get("OpkrUIBrightnessOff")));
  }
}
AutoScreenOff::AutoScreenOff() : AbstractControl(tr("EON SCR Off Timer"), tr("Turn off the EON screen or reduce brightness to protect the screen after driving starts. It automatically brightens or turns on when a touch or event occurs."), "../assets/offroad/icon_shell.png") 
{

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoScreenOff"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -3) {
      value = -3;
    }
    QUIState::ui_state.scene.autoScreenOff = value;
    QString values = QString::number(value);
    params.put("OpkrAutoScreenOff", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoScreenOff"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 10) {
      value = 10;
    }
    QUIState::ui_state.scene.autoScreenOff = value;
    QString values = QString::number(value);
    params.put("OpkrAutoScreenOff", values.toStdString());
    refresh();
  });
  refresh();
}
void AutoScreenOff::refresh() 
{
  QString option = QString::fromStdString(params.get("OpkrAutoScreenOff"));
  if (option == "-3") {
    label.setText(tr("AlwaysOn"));
  } else if (option == "-2") {
    label.setText(tr("5secs"));
  } else if (option == "-1") {
    label.setText(tr("15secs"));
  } else if (option == "0") {
    label.setText(tr("30secs"));
  } else {
    label.setText(QString::fromStdString(params.get("OpkrAutoScreenOff")) + tr("min(s)"));
  }
}
ChargingMin::ChargingMin() : AbstractControl(tr("BAT MinCharging Value"), tr("When the C2 battery falls below this percentage, charging can resume. Use a value lower than the maximum charging threshold."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrBatteryChargingMin"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 10) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("OpkrBatteryChargingMin", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrBatteryChargingMin"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 90) {
      value = 90;
    }
    QString values = QString::number(value);
    params.put("OpkrBatteryChargingMin", values.toStdString());
    refresh();
  });
  refresh();
}

void ChargingMin::refresh() {
  label.setText(QString::fromStdString(params.get("OpkrBatteryChargingMin")));
}

ChargingMax::ChargingMax() : AbstractControl(tr("BAT MaxCharging Value"), tr("When the C2 battery reaches this percentage, charging stops. The minimum threshold determines when charging can resume."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrBatteryChargingMax"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 10) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("OpkrBatteryChargingMax", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrBatteryChargingMax"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 90) {
      value = 90;
    }
    QString values = QString::number(value);
    params.put("OpkrBatteryChargingMax", values.toStdString());
    refresh();
  });
  refresh();
}

void ChargingMax::refresh() {
  label.setText(QString::fromStdString(params.get("OpkrBatteryChargingMax")));
}

RecordCount::RecordCount() : AbstractControl(tr("Number of Recorded Files"), tr("Sets the maximum number of recording files. Check file size and max recording count to not exceed your storage."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RecordingCount"));
    int value = str.toInt();
    value = value - 10;
    if (value <= 10) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("RecordingCount", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RecordingCount"));
    int value = str.toInt();
    value = value + 10;
    if (value >= 1000) {
      value = 1000;
    }
    QString values = QString::number(value);
    params.put("RecordingCount", values.toStdString());
    refresh();
  });
  refresh();
}

void RecordCount::refresh() {
  label.setText(QString::fromStdString(params.get("RecordingCount")));
}

RecordQuality::RecordQuality() : AbstractControl(tr("Recording Quality"), tr("Set the recording quality. Low/Mid/high definition/high definition/ultra-high definition."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RecordingQuality"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("RecordingQuality", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RecordingQuality"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("RecordingQuality", values.toStdString());
    refresh();
  });
  refresh();
}

void RecordQuality::refresh() {
  QString option = QString::fromStdString(params.get("RecordingQuality"));
  if (option == "0") {
    label.setText(tr("Low"));
  } else if (option == "1") {
    label.setText(tr("Mid"));
  } else if (option == "2") {
    label.setText(tr("High"));
  } else {
    label.setText(tr("U-High"));
  }
}

MonitoringMode::MonitoringMode() : AbstractControl(tr("Driver Monitoring Mode"), tr("Set the monitoring mode. In the case of preference/prevention of sleepiness and sleepiness prevention, you can send a warning message faster by adjusting (lowering) the threshold value below."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitoringMode"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitoringMode", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitoringMode"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 2) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitoringMode", values.toStdString());
    refresh();
  });
  refresh();
}

void MonitoringMode::refresh() {
  QString option = QString::fromStdString(params.get("OpkrMonitoringMode"));
  if (option == "0") {
    label.setText(tr("Default"));
  } else if (option == "1") {
    label.setText(tr("UnSleep"));
  }
}

MonitorEyesThreshold::MonitorEyesThreshold() : AbstractControl(tr("E2E EYE Threshold"), tr("Adjust the reference value for the eye detection range. Set the reference value for the value that suits you. When you close your eyes, you should set it lower than the distracted Eyes value. Default: 0.75"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorEyesThreshold"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorEyesThreshold", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorEyesThreshold"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorEyesThreshold", values.toStdString());
    refresh();
  });
  refresh();
}

void MonitorEyesThreshold::refresh() {
  auto strs = QString::fromStdString(params.get("OpkrMonitorEyesThreshold"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

NormalEyesThreshold::NormalEyesThreshold() : AbstractControl(tr("Normal EYE Threshold"), tr("Adjust the eye recognition reference value. Lower the value when the recognition rate is low. Default: 0.5"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorNormalEyesThreshold"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorNormalEyesThreshold", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorNormalEyesThreshold"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorNormalEyesThreshold", values.toStdString());
    refresh();
  });
  refresh();
}

void NormalEyesThreshold::refresh() {
  auto strs = QString::fromStdString(params.get("OpkrMonitorNormalEyesThreshold"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

BlinkThreshold::BlinkThreshold() : AbstractControl(tr("Blink Threshold"), tr("Adjust the recognition value for the degree of blinking. When you close your eyes, check BlinkProb and lower the value. Default: 0.5"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorBlinkThreshold"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorBlinkThreshold", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrMonitorBlinkThreshold"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("OpkrMonitorBlinkThreshold", values.toStdString());
    refresh();
  });
  refresh();
}

void BlinkThreshold::refresh() {
  auto strs = QString::fromStdString(params.get("OpkrMonitorBlinkThreshold"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

//Driving
CruisemodeSelInit::CruisemodeSelInit() : AbstractControl(tr("Cruise Start Mode"), tr("Set the cruise start mode. OP mode/dist+curve/dist only/curve only/one-way 1 lane/safetycam deceleration Only. op mode:no button speed control, dist+curve:use button speed control in the inter-vehicle distance and curve section, dist only:curve only:curve one-way speed only, one-way speed control"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseStatemodeSelInit"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("CruiseStatemodeSelInit", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseStatemodeSelInit"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 6) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("CruiseStatemodeSelInit", values.toStdString());
    refresh();
  });
  refresh();
}

void CruisemodeSelInit::refresh() {
  QString option = QString::fromStdString(params.get("CruiseStatemodeSelInit"));
  if (option == "0") {
    label.setText(tr("OP Stock"));
  } else if (option == "1") {
    label.setText(tr("Dist+Curv"));
  } else if (option == "2") {
    label.setText(tr("DistOnly"));
  } else if (option == "3") {
    label.setText(tr("CurvOnly"));
  } else if (option == "4") {
    label.setText(tr("OneWay"));
  } else {
    label.setText(tr("CamOnly"));
  }
}

LaneChangeSpeed::LaneChangeSpeed() : AbstractControl(tr("LaneChange On/Off/Spd"), tr("On/Off lane change(push (-) btn till Off value) and set the lane changeable speed. This value can be kph or mph."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrLaneChangeSpeed"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("OpkrLaneChangeSpeed", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrLaneChangeSpeed"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 101) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrLaneChangeSpeed", values.toStdString());
    refresh();
  });
  refresh();
}

void LaneChangeSpeed::refresh() {
  QString option = QString::fromStdString(params.get("OpkrLaneChangeSpeed"));
  if (option == "0") {
    label.setText(tr("Off"));
  } else {
    label.setText(QString::fromStdString(params.get("OpkrLaneChangeSpeed")));
  }
}

LaneChangeDelay::LaneChangeDelay() : AbstractControl(tr("LaneChange Delay"), tr("Set the delay time after turn signal operation before lane change."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoLaneChangeDelay"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrAutoLaneChangeDelay", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrAutoLaneChangeDelay"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("OpkrAutoLaneChangeDelay", values.toStdString());
    refresh();
  });
  refresh();
}

void LaneChangeDelay::refresh() {
  QString option = QString::fromStdString(params.get("OpkrAutoLaneChangeDelay"));
  if (option == "0") {
    label.setText(tr("Nudge"));
  } else if (option == "1") {
    label.setText(tr("RightNow"));
  } else if (option == "2") {
    label.setText(tr("0.5sec"));
  } else if (option == "3") {
    label.setText(tr("1sec"));
  } else if (option == "4") {
    label.setText(tr("1.5sec"));
  } else {
    label.setText(tr("2secs"));
  }
}

LeftCurvOffset::LeftCurvOffset() : AbstractControl(tr("LeftCurv Offset"), tr("Adjust the position of the vehicle in the curve section. (-value: move the car to the left, +value: move the car to the right)"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LeftCurvOffsetAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("LeftCurvOffsetAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LeftCurvOffsetAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("LeftCurvOffsetAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void LeftCurvOffset::refresh() {
  label.setText(QString::fromStdString(params.get("LeftCurvOffsetAdj")));
}

RightCurvOffset::RightCurvOffset() : AbstractControl(tr("RightCurv Offset"), tr("Adjust the position of the vehicle in the curve section. (-value: move the car to the left, +value: move the car to the right)"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RightCurvOffsetAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("RightCurvOffsetAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RightCurvOffsetAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("RightCurvOffsetAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void RightCurvOffset::refresh() {
  label.setText(QString::fromStdString(params.get("RightCurvOffsetAdj")));
}


SteerAngleCorrection::SteerAngleCorrection() : AbstractControl(tr("Str Angle Adjust"), tr("On the straight path, adjust the SteerAngle zero to zero the current steering angle. ex) Set it to 0.5 degrees Celsius for a straight line, and -0.5 degrees Celsius for -0.5 degrees Celsius."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSteerAngleCorrection"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("OpkrSteerAngleCorrection", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSteerAngleCorrection"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("OpkrSteerAngleCorrection", values.toStdString());
    refresh();
  });
  refresh();
}

void SteerAngleCorrection::refresh() {
  auto strs = QString::fromStdString(params.get("OpkrSteerAngleCorrection"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SpeedLimitOffset::SpeedLimitOffset() : AbstractControl(tr("SpeedLimit Offset"), tr("During safetycam deceleration, it decelerates by compensating for the difference between GPS speed and real speed."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn.setFixedSize(110, 100);
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btn);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSpeedLimitOffsetOption"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrSpeedLimitOffsetOption", values.toStdString());
    refresh();
  });

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSpeedLimitOffset"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -30) {
      value = -30;
    }
    QString values = QString::number(value);
    //QUIState::ui_state.speed_lim_off = value;
    params.put("OpkrSpeedLimitOffset", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSpeedLimitOffset"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 30) {
      value = 30;
    }
    QString values = QString::number(value);
    //QUIState::ui_state.speed_lim_off = value;
    params.put("OpkrSpeedLimitOffset", values.toStdString());
    refresh();
  });
  refresh();
}

void SpeedLimitOffset::refresh() {
  auto strs = QString::fromStdString(params.get("OpkrSpeedLimitOffsetOption"));
  if (strs == "0") {
    btn.setText("%");
  } else if (strs == "1") {
    btn.setText("±");
  } else if (strs == "2") {
    btn.setText("C");
  } else {
    btn.setText("D");}
  label.setText(QString::fromStdString(params.get("OpkrSpeedLimitOffset")));
}
RESChoice::RESChoice() : AbstractControl(tr("AutoRES Option"), tr("Sets the auto RES option. 1. Adjust the temporary cruise speed, 2. Adjust the set speed itself according to the presence or absence of a preceding car. 3. Adjust the cruise speed if there is a preceding car, and adjust the set speed if there is no preceding car. Please note that the automatic RES may not work well depending on the conditions."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResOption"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 2;
    }
    QString values = QString::number(value);
    params.put("AutoResOption", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResOption"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 3) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("AutoResOption", values.toStdString());
    refresh();
  });
  refresh();
}

void RESChoice::refresh() {
  QString option = QString::fromStdString(params.get("AutoResOption"));
  if (option == "0") {
    label.setText(tr("CruiseSet"));
  } else if (option == "1") {
    label.setText(tr("MaxSpeedSet"));
  } else {
    label.setText(tr("AUTO(LeadCar)"));
  }
}

AutoResCondition::AutoResCondition() : AbstractControl(tr("AutoRES Condition"), tr("Sets the automatic RES condition. When the brake is released/operated when the accelerator pedal is operated."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResCondition"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("AutoResCondition", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResCondition"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 2) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("AutoResCondition", values.toStdString());
    refresh();
  });
  refresh();
}

void AutoResCondition::refresh() {
  QString option = QString::fromStdString(params.get("AutoResCondition"));
  if (option == "0") {
    label.setText(tr("RelBrake"));
  } else {
    label.setText(tr("OnGas"));
  }
}

AutoResLimitTime::AutoResLimitTime() : AbstractControl(tr("AutoRES Allow(sec)"), tr("Adjust the automatic RES allowance time. Automatic RES operates only within the set time after the cruise is released."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResLimitTime"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("AutoResLimitTime", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoResLimitTime"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 60) {
      value = 60;
    }
    QString values = QString::number(value);
    params.put("AutoResLimitTime", values.toStdString());
    refresh();
  });
  refresh();
}

void AutoResLimitTime::refresh() {
  QString option = QString::fromStdString(params.get("AutoResLimitTime"));
  if (option == "0") {
    label.setText(tr("NoLimit"));
  } else {
    label.setText(QString::fromStdString(params.get("AutoResLimitTime")));
  }
  btnminus.setText("-");
  btnplus.setText("+");
}

AutoEnableSpeed::AutoEnableSpeed() : AbstractControl(tr("Auto Engage Spd(kph)"), tr("Set the automatic engage speed."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoEnableSpeed"));
    int value = str.toInt();
    value = value - 3;
    if (value <= -3) {
      value = -3;
    }
    QString values = QString::number(value);
    params.put("AutoEnableSpeed", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoEnableSpeed"));
    int value = str.toInt();
    value = value + 3;
    if (value >= 30) {
      value = 30;
    }
    QString values = QString::number(value);
    params.put("AutoEnableSpeed", values.toStdString());
    refresh();
  });
  refresh();
}

void AutoEnableSpeed::refresh() {
  QString option = QString::fromStdString(params.get("AutoEnableSpeed"));
  if (option == "-3") {
    label.setText(tr("atDGear"));
  } else if (option == "0") {
    label.setText(tr("atDepart"));
  } else {
    label.setText(QString::fromStdString(params.get("AutoEnableSpeed")));
  }
  btnminus.setText("-");
  btnplus.setText("+");
}

CamDecelDistAdd::CamDecelDistAdd() : AbstractControl(tr("SafetyCamDist Adj(%)"), tr("Reduce or increase the deceleration start distance during deceleration of the safety section (+ value: deceleration start from a long distance, -value: deceleration start at a short distance) = interpolation value X interpolation value X reduction/increase ratio according to difference between current speed and cam speed."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SafetyCamDecelDistGain"));
    int value = str.toInt();
    value = value - 5;
    if (value <= -100) {
      value = -100;
    }
    QString values = QString::number(value);
    params.put("SafetyCamDecelDistGain", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SafetyCamDecelDistGain"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("SafetyCamDecelDistGain", values.toStdString());
    refresh();
  });
  refresh();
}

void CamDecelDistAdd::refresh() {
  QString option = QString::fromStdString(params.get("SafetyCamDecelDistGain"));
  if (option == "0") {
    label.setText(tr("Default"));
  } else {
    label.setText(QString::fromStdString(params.get("SafetyCamDecelDistGain")));
  }
  btnminus.setText("-");
  btnplus.setText("+");
}

//Panda
MaxSteer::MaxSteer() : AbstractControl(tr("MAX_STEER"), tr("Sets the steering torque ceiling in the applicable Panda configuration. This is a hardware safety parameter. Use the approved limits for the vehicle and Panda firmware."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxSteer"));
    int value = str.toInt();
    value = value - 2;
    if (value <= 384) {
      value = 384;
    }
    QString values = QString::number(value);
    params.put("MaxSteer", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxSteer"));
    int value = str.toInt();
    value = value + 2;
    if (value >= 1024) {
      value = 1024;
    }
    QString values = QString::number(value);
    params.put("MaxSteer", values.toStdString());
    refresh();
  });
  refresh();
}

void MaxSteer::refresh() {
  label.setText(QString::fromStdString(params.get("MaxSteer")));
}

MaxRTDelta::MaxRTDelta() : AbstractControl(tr("RT_DELTA"), tr("Modify the panda RT_DELTA value. Press the Run button below to apply. It might be 7(DeltaDown)X16=112?"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRTDelta"));
    int value = str.toInt();
    value = value - 2;
    if (value <= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("MaxRTDelta", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRTDelta"));
    int value = str.toInt();
    value = value + 2;
    if (value >= 500) {
      value = 500;
    }
    QString values = QString::number(value);
    params.put("MaxRTDelta", values.toStdString());
    refresh();
  });
  refresh();
}

void MaxRTDelta::refresh() {
  label.setText(QString::fromStdString(params.get("MaxRTDelta")));
}

MaxRateUp::MaxRateUp() : AbstractControl(tr("MAX_RATE_UP"), tr("Sets the maximum increase in steering torque per Panda safety check. It affects how quickly steering torque can build. Use the limits for the vehicle and firmware."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRateUp"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 3) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("MaxRateUp", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRateUp"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 7) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("MaxRateUp", values.toStdString());
    refresh();
  });
  refresh();
}

void MaxRateUp::refresh() {
  label.setText(QString::fromStdString(params.get("MaxRateUp")));
}

MaxRateDown::MaxRateDown() : AbstractControl(tr("MAX_RATE_DOWN"), tr("Sets the maximum reduction in steering torque per Panda safety check. It affects how quickly steering torque can fall. Use the limits for the vehicle and firmware."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRateDown"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 7) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("MaxRateDown", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("MaxRateDown"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 15) {
      value = 15;
    }
    QString values = QString::number(value);
    params.put("MaxRateDown", values.toStdString());
    refresh();
  });
  refresh();
}

void MaxRateDown::refresh() {
  label.setText(QString::fromStdString(params.get("MaxRateDown")));
}

//튜닝
CameraOffset::CameraOffset() : AbstractControl(tr("CameraOffset"), tr("Sets the CameraOffset value. (+value:Move Left, -value:Move Right)"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CameraOffsetAdj"));
    int value = str.toInt();
    value = value - 5;
    if (value <= -1000) {
      value = -1000;
    }
    QString values = QString::number(value);
    params.put("CameraOffsetAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CameraOffsetAdj"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 1000) {
      value = 1000;
    }
    QString values = QString::number(value);
    params.put("CameraOffsetAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void CameraOffset::refresh() {
  auto strs = QString::fromStdString(params.get("CameraOffsetAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

PathOffset::PathOffset() : AbstractControl(tr("PathOffset"), tr("Sets the PathOffset value. (+value:Move left, -value:Move right)"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PathOffsetAdj"));
    int value = str.toInt();
    value = value - 5;
    if (value <= -1000) {
      value = -1000;
    }
    QString values = QString::number(value);
    params.put("PathOffsetAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PathOffsetAdj"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 1000) {
      value = 1000;
    }
    QString values = QString::number(value);
    params.put("PathOffsetAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void PathOffset::refresh() {
  auto strs = QString::fromStdString(params.get("PathOffsetAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SRBaseControl::SRBaseControl() : AbstractControl(tr("SteerRatio"), tr("Sets the baseline ratio between steering-wheel angle and front wheel angle used to calculate steering. Use a value suited to your vehicle."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btndigit.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnminus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnplus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btndigit.setFixedSize(100, 100);
  btnminus.setFixedSize(100, 100);
  btnplus.setFixedSize(100, 100);
  hlayout->addWidget(&btndigit);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);
  btndigit.setText("0.01");
  btnminus.setText("-");
  btnplus.setText("+");

  QObject::connect(&btndigit, &QPushButton::clicked, [=]() {
    digit = digit * 10;
    if (digit >= 11) {
      digit = 0.01;
    }
    QString level = QString::number(digit);
    btndigit.setText(level);
  });

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerRatioAdj"));
    int value = str.toInt();
    value = value - (digit*100);
    if (value <= 800) {
      value = 800;
    }
    QString values = QString::number(value);
    params.put("SteerRatioAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerRatioAdj"));
    int value = str.toInt();
    value = value + (digit*100);
    if (value >= 2000) {
      value = 2000;
    }
    QString values = QString::number(value);
    params.put("SteerRatioAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void SRBaseControl::refresh() {
  auto strs = QString::fromStdString(params.get("SteerRatioAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SRMaxControl::SRMaxControl() : AbstractControl(tr("SteerRatioMax"), tr("Sets the upper steering ratio used by the variable steering ratio configuration. The base steering ratio is configured separately."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btndigit.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnminus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnplus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btndigit.setFixedSize(100, 100);
  btnminus.setFixedSize(100, 100);
  btnplus.setFixedSize(100, 100);
  hlayout->addWidget(&btndigit);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);
  btndigit.setText("0.01");
  btnminus.setText("-");
  btnplus.setText("+");

  QObject::connect(&btndigit, &QPushButton::clicked, [=]() {
    digit = digit * 10;
    if (digit >= 11) {
      digit = 0.01;
    }
    QString level = QString::number(digit);
    btndigit.setText(level);
  });

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerRatioMaxAdj"));
    int value = str.toInt();
    value = value - (digit*100);
    if (value <= 800) {
      value = 800;
    }
    QString values = QString::number(value);
    params.put("SteerRatioMaxAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerRatioMaxAdj"));
    int value = str.toInt();
    value = value + (digit*100);
    if (value >= 2000) {
      value = 2000;
    }
    QString values = QString::number(value);
    params.put("SteerRatioMaxAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void SRMaxControl::refresh() {
  auto strs = QString::fromStdString(params.get("SteerRatioMaxAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SteerActuatorDelay::SteerActuatorDelay() : AbstractControl(tr("SteerActuatorDelay"), tr("Sets the estimated time between a steering command and vehicle response. The lateral planner uses this delay to predict where the car will be when steering takes effect."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerActuatorDelayAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("SteerActuatorDelayAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerActuatorDelayAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("SteerActuatorDelayAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void SteerActuatorDelay::refresh() {
  auto strs = QString::fromStdString(params.get("SteerActuatorDelayAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

// SteerRateCost::SteerRateCost() : AbstractControl(tr("SteerRateCost"), tr("Adjust the SteerRateCost value."), "../assets/offroad/icon_shell.png") {

//   label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
//   label.setStyleSheet("color: #e0e879");
//   hlayout->addWidget(&label);

//   btnminus.setStyleSheet(R"(
//     padding: 0;
//     border-radius: 50px;
//     font-size: 35px;
//     font-weight: 500;
//     color: #E4E4E4;
//     background-color: #393939;
//   )");
//   btnplus.setStyleSheet(R"(
//     padding: 0;
//     border-radius: 50px;
//     font-size: 35px;
//     font-weight: 500;
//     color: #E4E4E4;
//     background-color: #393939;
//   )");
//   btnminus.setFixedSize(150, 100);
//   btnplus.setFixedSize(150, 100);
//   btnminus.setText("－");
//   btnplus.setText("＋");
//   hlayout->addWidget(&btnminus);
//   hlayout->addWidget(&btnplus);

//   QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
//     auto str = QString::fromStdString(params.get("SteerRateCostAdj"));
//     int value = str.toInt();
//     value = value - 1;
//     if (value <= 1) {
//       value = 1;
//     }
//     QString values = QString::number(value);
//     params.put("SteerRateCostAdj", values.toStdString());
//     refresh();
//   });
  
//   QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
//     auto str = QString::fromStdString(params.get("SteerRateCostAdj"));
//     int value = str.toInt();
//     value = value + 1;
//     if (value >= 200) {
//       value = 200;
//     }
//     QString values = QString::number(value);
//     params.put("SteerRateCostAdj", values.toStdString());
//     refresh();
//   });
//   refresh();
// }

// void SteerRateCost::refresh() {
//   auto strs = QString::fromStdString(params.get("SteerRateCostAdj"));
//   int valuei = strs.toInt();
//   float valuef = valuei * 0.01;
//   QString valuefs = QString::number(valuef);
//   label.setText(QString::fromStdString(valuefs.toStdString()));
// }

SteerLimitTimer::SteerLimitTimer() : AbstractControl(tr("SteerLimitTimer"), tr("Sets how long steering can remain at its output limit before the controller reports sustained steering saturation."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerLimitTimerAdj"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("SteerLimitTimerAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerLimitTimerAdj"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 300) {
      value = 300;
    }
    QString values = QString::number(value);
    params.put("SteerLimitTimerAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void SteerLimitTimer::refresh() {
  auto strs = QString::fromStdString(params.get("SteerLimitTimerAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TireStiffnessFactor::TireStiffnessFactor() : AbstractControl(tr("TireStiffnessFactor"), tr("Scales the tire cornering stiffness in the vehicle model. It changes how much steering the model predicts for a given turn."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TireStiffnessFactorAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TireStiffnessFactorAdj", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TireStiffnessFactorAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("TireStiffnessFactorAdj", values.toStdString());
    refresh();
  });
  refresh();
}

void TireStiffnessFactor::refresh() {
  auto strs = QString::fromStdString(params.get("TireStiffnessFactorAdj"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SteerMax::SteerMax() : AbstractControl("", tr("SMBase is the base steering torque limit. SMMax is the upper limit for variable steering output when enabled. The vehicle and Panda safety limits still apply."), "") {
  setTitle(tr("Steering Output Limits"), false);

  labell1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell1.setText(tr("SMBase: "));
  hlayout->addWidget(&labell1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labell);
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(100, 100);
  btnplusl.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&btnplusl);

  labelr1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  labelr1.setText(tr("SMMax: "));
  hlayout->addWidget(&labelr1);
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labelr);
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setFixedSize(100, 100);
  btnplusr.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&btnplusr);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerMaxBaseAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("SteerMaxBaseAdj", values.toStdString());
    refreshl();
  });
  
  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerMaxAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerMaxBaseAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value > value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot exceed SteerMax") + "(" + str1 + ")", this);
    } else if (value >= 512) {
      value = 512;
    }
    QString values = QString::number(value);
    params.put("SteerMaxBaseAdj", values.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerMaxBaseAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerMaxAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value < value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot be less than SteerMaxBase") + "(" + str1 + ")", this);
    } else if (value <= 254) {
      value = 254;
    }
    QString values = QString::number(value);
    params.put("SteerMaxAdj", values.toStdString());
    refreshr();
  });
  
  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerMaxAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 1024) {
      value = 1024;
    }
    QString values = QString::number(value);
    params.put("SteerMaxAdj", values.toStdString());
    refreshr();
  });
  refreshl();
  refreshr();
}

void SteerMax::refreshl() {
  labell.setText(QString::fromStdString(params.get("SteerMaxBaseAdj")));
}

void SteerMax::refreshr() {
  labelr.setText(QString::fromStdString(params.get("SteerMaxAdj")));
}

SteerDeltaUp::SteerDeltaUp() : AbstractControl("", tr("DtUpBase sets how fast the steering output may increase per command. DtUpMax is the upper value used by variable steering rate. Higher settings allow quicker changes."), "") {
  setTitle(tr("Steering Increase Rate"), false);

  labell1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell1.setText(tr("DtUpBase: "));
  hlayout->addWidget(&labell1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labell);
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(100, 100);
  btnplusl.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&btnplusl);

  labelr1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  labelr1.setText(tr("DtUpMax: "));
  hlayout->addWidget(&labelr1);
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labelr);
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setFixedSize(100, 100);
  btnplusr.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&btnplusr);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerDeltaUpBaseAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 2) {
      value = 2;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaUpBaseAdj", values.toStdString());
    refreshl();
  });
  
  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerDeltaUpAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerDeltaUpBaseAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value > value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot exceed maximum DeltaUp value") + "(" + str1 + ")", this);
    } else if (value >= 7) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaUpBaseAdj", values.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerDeltaUpBaseAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerDeltaUpAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value < value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot be less than DeltaUp default value") + "(" + str1 + ")", this);
    } else if (value <= 3) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaUpAdj", values.toStdString());
    refreshr();
  });
  
  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerDeltaUpAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 7) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaUpAdj", values.toStdString());
    refreshr();
  });
  refreshl();
  refreshr();
}

void SteerDeltaUp::refreshl() {
  labell.setText(QString::fromStdString(params.get("SteerDeltaUpBaseAdj")));
}

void SteerDeltaUp::refreshr() {
  labelr.setText(QString::fromStdString(params.get("SteerDeltaUpAdj")));
}

SteerDeltaDown::SteerDeltaDown() : AbstractControl("", tr("DtDnBase sets how fast steering output may drop per command. DtDnMax is the upper value used by variable steering rate. Higher settings release torque more quickly."), "") {
  setTitle(tr("Steering Release Rate"), false);

  labell1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell1.setText(tr("DtDnBase: "));
  hlayout->addWidget(&labell1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labell);
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(100, 100);
  btnplusl.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&btnplusl);

  labelr1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  labelr1.setText(tr("DtDnMax: "));
  hlayout->addWidget(&labelr1);
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labelr);
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setFixedSize(100, 100);
  btnplusr.setFixedSize(100, 100);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&btnplusr);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerDeltaDownBaseAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 3) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaDownBaseAdj", values.toStdString());
    refreshl();
  });
  
  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerDeltaDownAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerDeltaDownBaseAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value > value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot exceed maximum DeltaDown value") + "(" + str1 + ")", this);
    } else if (value >= 15) {
      value = 15;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaDownBaseAdj", values.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    auto str1 = QString::fromStdString(params.get("SteerDeltaDownBaseAdj"));
    int value1 = str1.toInt();
    auto str = QString::fromStdString(params.get("SteerDeltaDownAdj"));
    int value = str.toInt();
    value = value - 1;
    if (value < value1) {
      value = value1;
      ConfirmationDialog::alert(tr("The value cannot be less than DeltaDown default value") + "(" + str1 + ")", this);
    } else if (value <= 7) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaDownAdj", values.toStdString());
    refreshr();
  });
  
  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerDeltaDownAdj"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 15) {
      value = 15;
    }
    QString values = QString::number(value);
    params.put("SteerDeltaDownAdj", values.toStdString());
    refreshr();
  });
  refreshl();
  refreshr();
}

void SteerDeltaDown::refreshl() {
  labell.setText(QString::fromStdString(params.get("SteerDeltaDownBaseAdj")));
}

void SteerDeltaDown::refreshr() {
  labelr.setText(QString::fromStdString(params.get("SteerDeltaDownAdj")));
}

SteerThreshold::SteerThreshold() : AbstractControl(tr("SteerThreshold"), tr("Sets the driver steering torque needed to detect that you are taking over the wheel. A lower threshold detects lighter input."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerThreshold"));
    int value = str.toInt();
    value = value - 10;
    if (value <= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("SteerThreshold", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("SteerThreshold"));
    int value = str.toInt();
    value = value + 10;
    if (value >= 300) {
      value = 300;
    }
    QString values = QString::number(value);
    params.put("SteerThreshold", values.toStdString());
    refresh();
  });
  refresh();
}

void SteerThreshold::refresh() {
  label.setText(QString::fromStdString(params.get("SteerThreshold")));
}

//제어
LateralControl::LateralControl() : AbstractControl(tr("LatControl(Reboot)"), tr("Set the steering control method(PID/INDI/LQR/TORQUE). Reboot Required."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  auto str = QString::fromStdString(params.get("LateralControlMethod"));
  latcontrol = str.toInt();  

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    latcontrol--;
    if (latcontrol < 0)  
        latcontrol = 4;

    QString latcontrols = QString::number(latcontrol);
    params.put("LateralControlMethod", latcontrols.toStdString());
    refresh();
  });

  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    latcontrol++;

    if (latcontrol > 4) 
      latcontrol = 0;
    
    QString latcontrols = QString::number(latcontrol);
    params.put("LateralControlMethod", latcontrols.toStdString());
    refresh();
  });
  refresh();
}

void LateralControl::refresh() 
{

  QString  str;
  switch( latcontrol )
  {
    case 0 : str = "0.PID"; break;
    case 1 : str = "1.INDI";  break;
    case 2 : str = "2.LQR";  break;
    case 3 : str = "3.TORQUE";  break;
    case 4 : str = "4.MULTI";  break;
  }

  label.setText( str );
}

PidKp::PidKp() : AbstractControl(tr("Kp"), tr("Sets the immediate correction for steering-angle error in PID mode. A larger value reacts more strongly to the current error."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKp"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("PidKp", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKp"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("PidKp", values.toStdString());
    refresh();
  });
  refresh();
}

void PidKp::refresh() {
  auto strs = QString::fromStdString(params.get("PidKp"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

PidKi::PidKi() : AbstractControl(tr("Ki"), tr("Sets how strongly PID steering corrects error that persists over time. A larger value removes steady offset faster and can increase oscillation."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKi"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("PidKi", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKi"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("PidKi", values.toStdString());
    refresh();
  });
  refresh();
}

void PidKi::refresh() {
  auto strs = QString::fromStdString(params.get("PidKi"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

PidKd::PidKd() : AbstractControl(tr("Kd"), tr("Sets how strongly PID steering reacts to the rate of change of angle error. More correction can damp quick changes and can amplify noisy measurements."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKd"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("PidKd", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKd"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 300) {
      value = 300;
    }
    QString values = QString::number(value);
    params.put("PidKd", values.toStdString());
    refresh();
  });
  refresh();
}

void PidKd::refresh() {
  auto strs = QString::fromStdString(params.get("PidKd"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

PidKf::PidKf() : AbstractControl(tr("Kf"), tr("Sets the feedforward contribution in PID steering. It applies steering based on the requested turn before angle error builds up."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKf"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("PidKf", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("PidKf"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("PidKf", values.toStdString());
    refresh();
  });
  refresh();
}

void PidKf::refresh() {
  auto strs = QString::fromStdString(params.get("PidKf"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.00001;
  QString valuefs = QString::number(valuef, 'f', 5);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

OuterLoopGain::OuterLoopGain() : AbstractControl(tr("OuterLoopGain"), tr("Sets how strongly the outer INDI loop corrects steering-angle error when choosing a target steering rate."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OuterLoopGain"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OuterLoopGain", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OuterLoopGain"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("OuterLoopGain", values.toStdString());
    refresh();
  });
  refresh();
}

void OuterLoopGain::refresh() {
  auto strs = QString::fromStdString(params.get("OuterLoopGain"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

InnerLoopGain::InnerLoopGain() : AbstractControl(tr("InnerLoopGain"), tr("Sets how strongly the inner INDI loop corrects the difference between requested and measured steering rate."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("InnerLoopGain"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("InnerLoopGain", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("InnerLoopGain"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("InnerLoopGain", values.toStdString());
    refresh();
  });
  refresh();
}

void InnerLoopGain::refresh() {
  auto strs = QString::fromStdString(params.get("InnerLoopGain"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TimeConstant::TimeConstant() : AbstractControl(tr("TimeConstant"), tr("Sets the response time used to filter the INDI steering actuator model. A larger value makes the modeled response slower."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TimeConstant"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TimeConstant", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TimeConstant"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("TimeConstant", values.toStdString());
    refresh();
  });
  refresh();
}

void TimeConstant::refresh() {
  auto strs = QString::fromStdString(params.get("TimeConstant"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

ActuatorEffectiveness::ActuatorEffectiveness() : AbstractControl(tr("ActuatorEffectiveness"), tr("Sets the estimated steering response to a given actuator command in INDI mode. The estimate affects how much output the controller requests."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("ActuatorEffectiveness"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("ActuatorEffectiveness", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("ActuatorEffectiveness"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 200) {
      value = 200;
    }
    QString values = QString::number(value);
    params.put("ActuatorEffectiveness", values.toStdString());
    refresh();
  });
  refresh();
}

void ActuatorEffectiveness::refresh() {
  auto strs = QString::fromStdString(params.get("ActuatorEffectiveness"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

Scale::Scale() : AbstractControl(tr("Scale"), tr("Scales the output of the LQR steering controller. It changes the amount of actuator command used for a calculated correction."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("Scale"));
    int value = str.toInt();
    value = value - 50;
    if (value <= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("Scale", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("Scale"));
    int value = str.toInt();
    value = value + 50;
    if (value >= 5000) {
      value = 5000;
    }
    QString values = QString::number(value);
    params.put("Scale", values.toStdString());
    refresh();
  });
  refresh();
}

void Scale::refresh() {
  label.setText(QString::fromStdString(params.get("Scale")));
}

LqrKi::LqrKi() : AbstractControl(tr("LqrKi"), tr("Sets how strongly the LQR controller corrects steering error that accumulates over time."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LqrKi"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("LqrKi", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LqrKi"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 100) {
      value = 100;
    }
    QString values = QString::number(value);
    params.put("LqrKi", values.toStdString());
    refresh();
  });
  refresh();
}

void LqrKi::refresh() {
  auto strs = QString::fromStdString(params.get("LqrKi"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

DcGain::DcGain() : AbstractControl(tr("DcGain"), tr("Sets the steady-state gain of the LQR vehicle model used to calculate the steering needed to hold a turn."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DcGain"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("DcGain", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DcGain"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 500) {
      value = 500;
    }
    QString values = QString::number(value);
    params.put("DcGain", values.toStdString());
    refresh();
  });
  refresh();
}

void DcGain::refresh() {
  auto strs = QString::fromStdString(params.get("DcGain"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.00001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueKp::TorqueKp() : AbstractControl(tr("Kp"), tr("Sets the immediate torque correction for lateral acceleration error. Increasing it makes torque respond more strongly to the current difference."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKp"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TorqueKp", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKp"));
    auto str1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
    int value = str.toInt();
    int max_lat_accel = str1.toInt();
    value = value + 1;
    if (value >= max_lat_accel) {
      value = max_lat_accel;
    }
    QString values = QString::number(value);
    params.put("TorqueKp", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueKp::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueKp"));
  auto strs1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
  float max_lat_accel = strs1.toInt() * 0.1;
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  float valuef1 = valuef/max_lat_accel;
  QString valuefs = QString::number(valuef) + "/" + QString::number(max_lat_accel) + "= " + QString::number(valuef1);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueKf::TorqueKf() : AbstractControl(tr("Kf"), tr("Scales the feedforward steering torque calculated from the requested lateral acceleration."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKf"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TorqueKf", values.toStdString());
    refresh();
  });
  
 QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKf"));
    auto str1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
    int value = str.toInt();
    int max_lat_accel = str1.toInt();
    value = value + 1;
    if (value >= max_lat_accel) {
      value = max_lat_accel;
    }
    QString values = QString::number(value);
    params.put("TorqueKf", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueKf::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueKf"));
  auto strs1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
  float max_lat_accel = strs1.toInt() * 0.1;
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  float valuef1 = valuef/max_lat_accel;
  QString valuefs = QString::number(valuef) + "/" + QString::number(max_lat_accel) + "= " + QString::number(valuef1);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueKi::TorqueKi() : AbstractControl(tr("Ki"), tr("Sets the torque correction for lateral acceleration error that persists over time. It helps remove a lasting bias through a turn."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKi"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TorqueKi", values.toStdString());
    refresh();
  });
  
 QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueKi"));
    auto str1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
    int value = str.toInt();
    int max_lat_accel = str1.toInt();
    value = value + 1;
    if (value >= max_lat_accel) {
      value = max_lat_accel;
    }
    QString values = QString::number(value);
    params.put("TorqueKi", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueKi::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueKi"));
  auto strs1 = QString::fromStdString(params.get("TorqueMaxLatAccel"));
  float max_lat_accel = strs1.toInt() * 0.1;
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  float valuef1 = valuef/max_lat_accel;
  QString valuefs = QString::number(valuef) + "/" + QString::number(max_lat_accel) + "= " + QString::number(valuef1);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueFriction::TorqueFriction() : AbstractControl(tr("Friction"), tr("Sets how much extra torque compensates for steering friction around a change in steering direction."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueFriction"));
    int value = str.toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("TorqueFriction", values.toStdString());
    refresh();
  });
  
 QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueFriction"));
    int value = str.toInt();
    value = value + 5;
    if (value >= 300) {
      value = 300;
    }
    QString values = QString::number(value);
    params.put("TorqueFriction", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueFriction::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueFriction"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.001;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueMaxLatAccel::TorqueMaxLatAccel() : AbstractControl(tr("MaxLatAccel"), tr("Sets the lateral acceleration associated with the steering torque range. It affects how the torque controller scales lateral acceleration into actuator output."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueMaxLatAccel"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("TorqueMaxLatAccel", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueMaxLatAccel"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("TorqueMaxLatAccel", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueMaxLatAccel::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueMaxLatAccel"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

TorqueAngDeadZone::TorqueAngDeadZone() : AbstractControl(tr("AngleDeadZone"), tr("Sets the steering-angle dead zone in degrees for torque control. Small angle errors inside this range receive less friction correction."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueAngDeadZone"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("TorqueAngDeadZone", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TorqueAngDeadZone"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("TorqueAngDeadZone", values.toStdString());
    refresh();
  });
  refresh();
}

void TorqueAngDeadZone::refresh() {
  auto strs = QString::fromStdString(params.get("TorqueAngDeadZone"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

CruiseGapTR::CruiseGapTR() : AbstractControl(tr("CruiseGap"), tr("Sets the desired following time in seconds for each cruise gap. A longer following time keeps more distance at the same speed. These values are used when Custom TR is enabled."), "") {
  QString dtr = QString::fromStdString(params.get("DynamicTRGap"));
  if (dtr == "0") {
    btn1.setStyleSheet(R"(
      padding: -10;
      border-radius: 35px;
      font-size: 30px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
      padding: -10;
      border-radius: 35px;
      font-size: 30px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
      padding: -10;
      border-radius: 35px;
      font-size: 30px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn4.setStyleSheet(R"(
      padding: -10;
      border-radius: 35px;
      font-size: 30px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
  } else {
    btn1.setStyleSheet(R"(
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
    btn4.setStyleSheet(R"(
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    )");
  }
  label1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label1.setStyleSheet("color: #e0e879");
  label2.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label2.setStyleSheet("color: #e0e879");
  label3.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label3.setStyleSheet("color: #e0e879");
  label4.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label4.setStyleSheet("color: #e0e879");
  label1a.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label2a.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label3a.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label4a.setAlignment(Qt::AlignVCenter|Qt::AlignRight);

  if (dtr != "1") {
    hlayout->addWidget(&label1a);
    hlayout->addWidget(&label1);
    if (dtr == "0") {
      btn1.setFixedSize(60, 100);
      label1a.setText("1:");
    } else {
      btn1.setFixedSize(100, 100);
      label1a.setText("1S:");
    }
    hlayout->addWidget(&btn1);
  }
  if (dtr != "2") {
    hlayout->addWidget(&label2a);
    hlayout->addWidget(&label2);
    if (dtr == "0") {
      btn2.setFixedSize(60, 100);
      label2a.setText("2:");
    } else {
      btn2.setFixedSize(100, 100);
      label2a.setText("2S:");
    }
    hlayout->addWidget(&btn2);
  }
  if (dtr != "3") {
    hlayout->addWidget(&label3a);
    hlayout->addWidget(&label3);
    if (dtr == "0") {
      btn3.setFixedSize(60, 100);
      label3a.setText("3:");
    } else {
      btn3.setFixedSize(100, 100);
      label3a.setText("3S:");
    }
    hlayout->addWidget(&btn3);
  }
  if (dtr != "4") {
    hlayout->addWidget(&label4a);
    hlayout->addWidget(&label4);
    if (dtr == "0") {
      btn4.setFixedSize(60, 100);
      label4a.setText("4:");
    } else {
      btn4.setFixedSize(100, 100);
      label4a.setText("4S:");
    }
    hlayout->addWidget(&btn4);
  }

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseGap1"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 13) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("CruiseGap1", values.toStdString());
    refresh1();
  });

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseGap2"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 16) {
      value = 8;
    }
    QString values = QString::number(value);
    params.put("CruiseGap2", values.toStdString());
    refresh2();
  });
  
  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseGap3"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 20) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("CruiseGap3", values.toStdString());
    refresh3();
  });

  QObject::connect(&btn4, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseGap4"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 30) {
      value = 12;
    }
    QString values = QString::number(value);
    params.put("CruiseGap4", values.toStdString());
    refresh4();
  });

  refresh1();
  refresh2();
  refresh3();
  refresh4();
}

void CruiseGapTR::refresh1() {
  auto strs = QString::fromStdString(params.get("CruiseGap1"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label1.setText(QString::fromStdString(valuefs.toStdString()));
  btn1.setText("▲");
}
void CruiseGapTR::refresh2() {
  auto strs = QString::fromStdString(params.get("CruiseGap2"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label2.setText(QString::fromStdString(valuefs.toStdString()));
  btn2.setText("▲");
}
void CruiseGapTR::refresh3() {
  auto strs = QString::fromStdString(params.get("CruiseGap3"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label3.setText(QString::fromStdString(valuefs.toStdString()));
  btn3.setText("▲");
}
void CruiseGapTR::refresh4() {
  auto strs = QString::fromStdString(params.get("CruiseGap4"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label4.setText(QString::fromStdString(valuefs.toStdString()));
  btn4.setText("▲");
}

DynamicTRGap::DynamicTRGap() : AbstractControl(tr("Use DynamicTR"), tr("Use DynamicTR and assign it to the corresponding gap and adjust TR by speed below."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DynamicTRGap"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 4;
    }
    QString values = QString::number(value);
    params.put("DynamicTRGap", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DynamicTRGap"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 5) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("DynamicTRGap", values.toStdString());
    refresh();
  });
  refresh();
}

void DynamicTRGap::refresh() {
  QString option = QString::fromStdString(params.get("DynamicTRGap"));
  if (option == "0") {
    label.setText(tr("UnUse"));
  } else if (option == "1") {
    label.setText(QString::fromStdString("■"));
  } else if (option == "2") {
    label.setText(QString::fromStdString("■■"));
  } else if (option == "3") {
    label.setText(QString::fromStdString("■■■"));
  } else {
    label.setText(QString::fromStdString("■■■■"));
  }
}

LCTimingFactor::LCTimingFactor() : AbstractControl("", tr("Sets the lane-line handoff rate after a lane change starts. Values at 30, 60, 80 and 110 km/h are factors in hundredths. For example, 40 at 60 km/h and 60 at 80 km/h give a value of 50 (factor 0.50) at 70 km/h. A higher value fades out the current lane lines more quickly. Lane Change Delay separately controls the wait after the turn signal."), "") {
  setTitle(tr("Lane Change Timing Values"), false);

  btn1.setStyleSheet(R"(
    padding: -10;
    border-radius: 35px;
    font-size: 30px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn2.setStyleSheet(R"(
    padding: -10;
    border-radius: 35px;
    font-size: 30px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn3.setStyleSheet(R"(
    padding: -10;
    border-radius: 35px;
    font-size: 30px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn4.setStyleSheet(R"(
    padding: -10;
    border-radius: 35px;
    font-size: 30px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  label1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label1.setStyleSheet("color: #e0e879");
  label2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label2.setStyleSheet("color: #e0e879");
  label3.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label3.setStyleSheet("color: #e0e879");
  label4.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label4.setStyleSheet("color: #e0e879");
  label1a.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label2a.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label3a.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label4a.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->setSpacing(12);
  hlayout->addWidget(&label1a);
  hlayout->addWidget(&label1);
  btn1.setFixedSize(50, 100);
  label1a.setText("30:");
  hlayout->addWidget(&btn1);
  hlayout->addWidget(&label2a);
  hlayout->addWidget(&label2);
  btn2.setFixedSize(50, 100);
  label2a.setText("60:");
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&label3a);
  hlayout->addWidget(&label3);
  btn3.setFixedSize(50, 100);
  label3a.setText("80:");
  hlayout->addWidget(&btn3);
  hlayout->addWidget(&label4a);
  hlayout->addWidget(&label4);
  btn4.setFixedSize(50, 100);
  label4a.setText("110:");
  hlayout->addWidget(&btn4);

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LCTimingFactor30"));
    int value = str.toInt();
    auto str2 = QString::fromStdString(params.get("LCTimingFactor60"));
    int value2 = str2.toInt();
    auto str_ud = QString::fromStdString(params.get("LCTimingFactorUD"));
    if (str_ud == "1") {
      value = value + 5;
    } else {
      value = value - 5;
    }
    if (value >= value2) {
      value = value2;
    } else if (value <= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("LCTimingFactor30", values.toStdString());
    refresh1();
  });

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LCTimingFactor60"));
    int value = str.toInt();
    auto str0 = QString::fromStdString(params.get("LCTimingFactor30"));
    int value0 = str0.toInt();
    auto str2 = QString::fromStdString(params.get("LCTimingFactor80"));
    int value2 = str2.toInt();
    auto str_ud = QString::fromStdString(params.get("LCTimingFactorUD"));
    if (str_ud == "1") {
      value = value + 5;
    } else {
      value = value - 5;
    }
    if (value >= value2) {
      value = value2;
    } else if (value <= value0) {
      value = value0;
    }
    QString values = QString::number(value);
    params.put("LCTimingFactor60", values.toStdString());
    refresh2();
  });
  
  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LCTimingFactor80"));
    int value = str.toInt();
    auto str0 = QString::fromStdString(params.get("LCTimingFactor60"));
    int value0 = str0.toInt();
    auto str2 = QString::fromStdString(params.get("LCTimingFactor110"));
    int value2 = str2.toInt();
    auto str_ud = QString::fromStdString(params.get("LCTimingFactorUD"));
    if (str_ud == "1") {
      value = value + 5;
    } else {
      value = value - 5;
    }
    if (value >= value2) {
      value = value2;
    } else if (value <= value0) {
      value = value0;
    }
    QString values = QString::number(value);
    params.put("LCTimingFactor80", values.toStdString());
    refresh3();
  });

  QObject::connect(&btn4, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LCTimingFactor110"));
    int value = str.toInt();
    auto str0 = QString::fromStdString(params.get("LCTimingFactor80"));
    int value0 = str0.toInt();
    auto str_ud = QString::fromStdString(params.get("LCTimingFactorUD"));
    if (str_ud == "1") {
      value = value + 5;
    } else {
      value = value - 5;
    }
    if (value <= value0) {
      value = value0;
    } else if (value >= 300) {
      value = 300;
    }
    QString values = QString::number(value);
    params.put("LCTimingFactor110", values.toStdString());
    refresh4();
  });

  refresh1();
  refresh2();
  refresh3();
  refresh4();
}

void LCTimingFactor::refresh1() {
  auto strs = QString::fromStdString(params.get("LCTimingFactor30"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label1.setText(QString::fromStdString(valuefs.toStdString()));
  btn1.setText("↕");
}
void LCTimingFactor::refresh2() {
  auto strs = QString::fromStdString(params.get("LCTimingFactor60"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label2.setText(QString::fromStdString(valuefs.toStdString()));
  btn2.setText("↕");
}
void LCTimingFactor::refresh3() {
  auto strs = QString::fromStdString(params.get("LCTimingFactor80"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label3.setText(QString::fromStdString(valuefs.toStdString()));
  btn3.setText("↕");
}
void LCTimingFactor::refresh4() {
  auto strs = QString::fromStdString(params.get("LCTimingFactor110"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label4.setText(QString::fromStdString(valuefs.toStdString()));
  btn4.setText("↕");
}

LCTimingFactorUD::LCTimingFactorUD() : AbstractControl(tr("LaneChange Time (km/h: value)"), tr("When changing lanes, adjust the timing of lane change for each speed. If you want a quick lane change, increase the value and lower the value if you want a slow lane change."), "../assets/offroad/icon_shell.png") {

  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn.setFixedSize(125, 100);
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn2.setFixedSize(150, 100);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btn);

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    bool stat = params.getBool("LCTimingFactorEnable");
    if (stat) {
      params.putBool("LCTimingFactorEnable", false);
    } else {
      params.putBool("LCTimingFactorEnable", true);
    }
    refresh2();
  });

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LCTimingFactorUD"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 2) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("LCTimingFactorUD", values.toStdString());
    refresh();
  });
  refresh();
  refresh2();
}

void LCTimingFactorUD::refresh() {
  auto strs = QString::fromStdString(params.get("LCTimingFactorUD"));
  if (strs == "1") {
    btn.setText("↑");
  } else {
    btn.setText("↓");
  }
}

void LCTimingFactorUD::refresh2() {
  bool param = params.getBool("LCTimingFactorEnable");
  if (param) {
    btn2.setText("ON");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
  } else {
    btn2.setText("OFF");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  }
}

LiveSRPercent::LiveSRPercent() : AbstractControl(tr("LiveSR Adjust(%)"), tr("When using LiveSR, the learned value is arbitrarily adjusted (%) and used. -Value:Lower from learned value, +Value:Lower from learned value"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LiveSteerRatioPercent"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("LiveSteerRatioPercent", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LiveSteerRatioPercent"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("LiveSteerRatioPercent", values.toStdString());
    refresh();
  });
  refresh();
}

void LiveSRPercent::refresh() {
  QString option = QString::fromStdString(params.get("LiveSteerRatioPercent"));
  if (option == "0") {
    label.setText(tr("Default"));
  } else {
    label.setText(QString::fromStdString(params.get("LiveSteerRatioPercent")));
  }
  btnminus.setText("-");
  btnplus.setText("+");
}







































































OCurvSpeedUD::OCurvSpeedUD() : AbstractControl(tr("OSMCurvDecel([TSL] [TargetSpeed])"), tr("Sets the cruise target to use at each curve speed reported by OSM. Use the paired input fields below to enter the reference and target lists."), "../assets/offroad/icon_shell.png") {
}

OCurvSpeed::OCurvSpeed() : ButtonControl("", tr("EDIT"), tr("The first list contains curve speeds from OSM map data. The second list contains cruise targets. For example, map speeds 40,50 and targets 45,60 give an interpolated target of 52.5 at a map speed of 45, which the controller uses as 52. Enter comma-separated lists of equal length, with the first list in increasing order. OSM curve deceleration needs data for the current road.")) {
  setTitle(tr("OSM Curve Speed Table"), false);
  edit1.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit2.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit1.setMaximumWidth(420);
  edit2.setMaximumWidth(420);
  edit1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  edit2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->insertWidget(hlayout->count() - 1, &edit1, 1);
  hlayout->insertWidget(hlayout->count() - 1, &edit2, 1);
  hlayout->insertStretch(hlayout->count() - 1);

  connect(this, &ButtonControl::clicked, this, [this]() {
    int list_count1 = 0;
    int list_count2 = 0;
    QString targetvalue1 = InputDialog::getText(tr("Set TSL values with comma"), this, tr("Valus are TSL"), false, 1, QString::fromStdString(params.get("OCurvSpeedC")));
    if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("OCurvSpeedC"))) {
      QStringList list1 = targetvalue1.split(",");
      list_count1 = list1.size();
      params.put("OCurvSpeedC", targetvalue1.toStdString());
      refresh();
    } else {
      QStringList list1 = QString::fromStdString(params.get("OCurvSpeedC")).split(",");
      list_count1 = list1.size();
    }
    QString targetvalue2 = InputDialog::getText(tr("Set TS values with comma"), this, "TSL: " + QString::fromStdString(params.get("OCurvSpeedC")), false, 1, QString::fromStdString(params.get("OCurvSpeedT")));
    if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("OCurvSpeedT"))) {
      QStringList list2 = targetvalue2.split(",");
      list_count2 = list2.size();
      params.put("OCurvSpeedT", targetvalue2.toStdString());
      refresh();
    } else {
      QStringList list2 = QString::fromStdString(params.get("OCurvSpeedT")).split(",");
      list_count2 = list2.size();
    }
    if (list_count1 != list_count2) {
      ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
    }
  });
  refresh();
}

void OCurvSpeed::refresh() {
  auto strs1 = QString::fromStdString(params.get("OCurvSpeedC"));
  auto strs2 = QString::fromStdString(params.get("OCurvSpeedT"));
  edit1.setText(QString::fromStdString(strs1.toStdString()));
  edit2.setText(QString::fromStdString(strs2.toStdString()));
}

GetOffAlert::GetOffAlert() : AbstractControl(tr("EON Detach Alert Sound"), tr("Device alert you a alarm to detach the EON when ignition off.(NO Alert/KOR/ENG)"), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrEnableGetoffAlert"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 2;
    }
    QString values = QString::number(value);
    params.put("OpkrEnableGetoffAlert", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrEnableGetoffAlert"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 3) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrEnableGetoffAlert", values.toStdString());
    refresh();
  });
  refresh();
}

void GetOffAlert::refresh() {
  QString option = QString::fromStdString(params.get("OpkrEnableGetoffAlert"));
  if (option == "0") {
    label.setText(tr("None"));
  } else if (option == "1") {
    label.setText(tr("KOR"));
  } else {
    label.setText(tr("ENG"));
  }
}

OPKRNaviSelect::OPKRNaviSelect() : AbstractControl(tr("Navigation Select"),
    tr("<p><b>External Navigation</b><br>Receives driving information from the modified TMAP or Naver Map app on your phone. "
       "C2 shows road speed limits, speed cameras and speed bumps, and available traffic lights with their remaining time.</p>"
       "<p><b>How to connect</b><br>Connect your phone and C2 to the same network, select External Navigation, "
       "then start safety driving or route guidance on the phone. If automatic discovery fails, enter the phone's IPv4 address "
       "under External Device IP. To use cruise button deceleration, enter the phone's IPv4 address and enable cruise "
       "button control. Turn on speed bump deceleration to include bumps.</p>"
       "<p>Navigation app guide<br>%1</p>")
        .arg(QStringLiteral("https://github.com/multikyd/navi_app"))) {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  const std::vector<int> options{0, 2, 7};
  const auto select = [this, options](int step) {
    const auto current = std::find(options.begin(), options.end(), params.getInt("OPKRNaviSelect", 0));
    const int count = options.size();
    const int index = current == options.end() ? 0 : std::distance(options.begin(), current);
    params.put("OPKRNaviSelect", std::to_string(options[(index + step + count) % count]));
    refresh();
  };
  QObject::connect(&btnminus, &QPushButton::clicked, [select]() { select(-1); });
  QObject::connect(&btnplus, &QPushButton::clicked, [select]() { select(1); });
  refresh();
}

void OPKRNaviSelect::refresh() {
  QString option = QString::fromStdString(params.get("OPKRNaviSelect"));
  if (option == "1" || option == "2") {
    label.setText(tr("iNavi"));
  } else if (option == "7") {
    label.setText(tr("External Navigation"));
  } else {
    label.setText(option == "0" || option.isEmpty() ? tr("None") : tr("Select navigation"));
  }
}


OPKRServerSelect::OPKRServerSelect() : AbstractControl(tr("API Server"), tr("Set API server to OPKR/Comma/User's"), "../assets/offroad/icon_shell.png") {
  btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn1.setFixedSize(250, 100);
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn2.setFixedSize(250, 100);
  btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn3.setFixedSize(250, 100);
  hlayout->addWidget(&btn1);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btn3);
  btn1.setText(tr("OPKR"));
  btn2.setText(tr("Comma"));
  btn3.setText(tr("User's"));

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    params.put("OPKRServer", "0");
    refresh();
  });
  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    params.put("OPKRServer", "1");
    if (ConfirmationDialog::alert(tr("You've chosen comma server. Your uploads might be ignored if you upload your data. I highly recommend you should reset the device to avoid be banned."), this)) {}
    refresh();
  });
  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    params.put("OPKRServer", "2");
    if (ConfirmationDialog::alert(tr("You've chosen own server. Please set your api host at the menu below."), this)) {}
    refresh();
  });
  refresh();
}

void OPKRServerSelect::refresh() {
  QString option = QString::fromStdString(params.get("OPKRServer"));
  if (option == "0") {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  } else if (option == "1") {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  } else {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
  }
}

OPKRServerAPI::OPKRServerAPI() : AbstractControl(tr("User's API"), tr("Set Your API server URL or IP"), "") {
  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);
  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn.setFixedSize(150, 100);
  hlayout->addWidget(&btn);

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    if (btn.text() == tr("SET")) {
      QString users_api_host = InputDialog::getText(tr("Input Your API without http://"), this);
      if (users_api_host.length() > 0) {
        QString cmd0 = tr("Your Input is") + "\n" + users_api_host + "\n" + tr("Press OK to apply&reboot");
        if (ConfirmationDialog::confirm(cmd0, this)) {
          params.put("OPKRServerAPI", users_api_host.toStdString());
          params.put("OPKRServer", "2");
          QProcess::execute("rm -f /data/params/d/DongleId");
          QProcess::execute("rm -f /data/params/d/IMEI");
          QProcess::execute("rm -f /data/params/d/HardwareSerial");
          QProcess::execute("reboot");
        }
      }
    } else if (btn.text() == tr("UNSET")) {
      if (ConfirmationDialog::confirm(tr("Do you want to unset? the API server gets back to OPKR server and Device will be rebooted now."), this)) {
        params.remove("OPKRServerAPI");
        params.put("OPKRServer", "0");
        QProcess::execute("rm -f /data/params/d/DongleId");
        QProcess::execute("rm -f /data/params/d/IMEI");
        QProcess::execute("rm -f /data/params/d/HardwareSerial");
        QProcess::execute("reboot");
      }
    }
  });
  refresh();
}

void OPKRServerAPI::refresh() {
  auto str = QString::fromStdString(params.get("OPKRServerAPI"));
  if (str.length() > 0) {
    label.setText(QString::fromStdString(params.get("OPKRServerAPI")));
    btn.setText(tr("UNSET"));
  } else {
    btn.setText(tr("SET"));
  }
}

OPKRMapboxStyle::OPKRMapboxStyle() : AbstractControl(tr("Mapbox Style"), tr("Selects the visual style for the built-in Mapbox map. Choose the comma style, the OPKR style, or the style configured in the custom Mapbox setting."), "../assets/offroad/icon_shell.png") {
  btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn1.setFixedSize(250, 100);
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn2.setFixedSize(250, 100);
  btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btn3.setFixedSize(250, 100);
  hlayout->addWidget(&btn1);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btn3);
  btn1.setText(tr("Comma"));
  btn2.setText(tr("OPKR"));
  btn3.setText(tr("User's"));

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    params.put("OPKRMapboxStyleSelect", "0");
    refresh();
  });
  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    params.put("OPKRMapboxStyleSelect", "1");
    refresh();
  });
  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    params.put("OPKRMapboxStyleSelect", "2");
    if (ConfirmationDialog::alert(tr("You've chosen own style. Please set your mapbox style to the param <MapboxStyleCustom>. File location: /data/params/d/MapboxStyleCustom"), this)) {}
    refresh();
  });
  refresh();
}

void OPKRMapboxStyle::refresh() {
  QString option = QString::fromStdString(params.get("OPKRMapboxStyleSelect"));
  if (option == "0") {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  } else if (option == "1") {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  } else {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
    btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
  }
}

RESCountatStandstill::RESCountatStandstill() : AbstractControl(tr("RES Count at Standstill"), tr("Comma Default: 25, this value cannot be acceptable at some cars. So adjust the number if you want to. It generates RES CAN messages when leadcar is moving. If departure is failed, increase the number. In opposite, if CAN error occurs, decrease the number."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RESCountatStandstill"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("RESCountatStandstill", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RESCountatStandstill"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("RESCountatStandstill", values.toStdString());
    refresh();
  });
  refresh();
}

void RESCountatStandstill::refresh() {
  label.setText(QString::fromStdString(params.get("RESCountatStandstill")));
  btnminus.setText("-");
  btnplus.setText("+");
}

SpeedLimitSignType::SpeedLimitSignType() : AbstractControl(tr("SafetyCam SignType"), tr("Chooses the circular or rectangular sign for the built-in navigation display. External navigation cameras always use a circular sign."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSpeedLimitSignType"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 1;
    }
    QString values = QString::number(value);
    params.put("OpkrSpeedLimitSignType", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("OpkrSpeedLimitSignType"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 2) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("OpkrSpeedLimitSignType", values.toStdString());
    refresh();
  });
  refresh();
}

void SpeedLimitSignType::refresh() {
  QString option = QString::fromStdString(params.get("OpkrSpeedLimitSignType"));
  if (option == "0") {
    label.setText(tr("Circle"));
  } else {
    label.setText(tr("Rectangle"));
  }
}

RadarLongHelperOption::RadarLongHelperOption() : AbstractControl(tr("Long Mode"), tr("Chooses which lead vehicle data longitudinal planning uses. Vision uses the camera model, Radar uses the vehicle radar, and OPKR combines those sources where supported."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RadarLongHelper"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 2;
    }
    QString values = QString::number(value);
    params.put("RadarLongHelper", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RadarLongHelper"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 3) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("RadarLongHelper", values.toStdString());
    refresh();
  });
  refresh();
}

void RadarLongHelperOption::refresh() {
  QString option = QString::fromStdString(params.get("RadarLongHelper"));
  if (option == "0") {
    label.setText(tr("Vision Only"));
  } else if (option == "1") {
    label.setText(tr("Radar Only"));
  } else {
    label.setText(tr("OPKR(Radar+Vision)"));
  }
}



CurvDecelSelect::CurvDecelSelect() : AbstractControl(tr("Curv Decel Option"), tr("Chooses how cruise adjusts speed for curves. Vision estimates curvature from the camera model. OSM uses map data and needs route coverage. Both uses the stricter available target."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CurvDecelOption"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("CurvDecelOption", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CurvDecelOption"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("CurvDecelOption", values.toStdString());
    refresh();
  });
  refresh();
}

void CurvDecelSelect::refresh() {
  QString option = QString::fromStdString(params.get("CurvDecelOption"));
  if (option == "0") {
    label.setText(tr("None"));
  } else if (option == "1") {
    label.setText(tr("Vision+OSM"));
  } else if (option == "2") {
    label.setText(tr("Vision Only"));
  } else {
    label.setText(tr("OSM Only"));
  }
}

AutoRESDelay::AutoRESDelay() : AbstractControl(tr("AutoRES Delay(sec)"), tr("Sets the wait in seconds before AutoRES resumes cruise during driving. The timer applies after the normal resume conditions are met and AutoRES is enabled."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoRESDelay"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("AutoRESDelay", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AutoRESDelay"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 20) {
      value = 20;
    }
    QString values = QString::number(value);
    params.put("AutoRESDelay", values.toStdString());
    refresh();
  });
  refresh();
}

void AutoRESDelay::refresh() {
  QString option = QString::fromStdString(params.get("AutoRESDelay"));
  if (option == "0") {
    label.setText(tr("No Delay"));
  } else {
    label.setText(QString::fromStdString(params.get("AutoRESDelay")));
  }
  btnminus.setText("-");
  btnplus.setText("+");
}

OSMCustomSpeedLimitUD::OSMCustomSpeedLimitUD() : AbstractControl(tr("CustomSpeedLimit([SL] [TargetSpeed])"), tr("Defines a custom target speed for each reported limit. Select the custom offset mode to apply the table. The controller interpolates targets for limits between entries."), "../assets/offroad/icon_shell.png") {
}

OSMCustomSpeedLimit::OSMCustomSpeedLimit() : ButtonControl("", tr("EDIT"), tr("Enter reported limits in the first list and the target for each limit in the second, using commas and the current speed unit. For example, limits 50,70 and targets 48,64 make a reported limit of 60 produce a target of 56. Use equal numbers of entries and keep the first list in increasing order. Select the custom speed limit offset mode to use the table.")) {
  setTitle(tr("Custom Speed Limit Table"), false);
  edit1.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit2.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit1.setMaximumWidth(420);
  edit2.setMaximumWidth(420);
  edit1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  edit2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->insertWidget(hlayout->count() - 1, &edit1, 1);
  hlayout->insertWidget(hlayout->count() - 1, &edit2, 1);
  hlayout->insertStretch(hlayout->count() - 1);

  connect(this, &ButtonControl::clicked, this, [this]() {
    int list_count1 = 0;
    int list_count2 = 0;
    QString targetvalue1 = InputDialog::getText(tr("Set SL values with comma"), this, tr("Values are kph or mph"), false, 1, QString::fromStdString(params.get("OSMCustomSpeedLimitC")));
    if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("OSMCustomSpeedLimitC"))) {
      QStringList list1 = targetvalue1.split(",");
      list_count1 = list1.size();
      params.put("OSMCustomSpeedLimitC", targetvalue1.toStdString());
      refresh();
    } else {
      QStringList list1 = QString::fromStdString(params.get("OSMCustomSpeedLimitC")).split(",");
      list_count1 = list1.size();
    }
    QString targetvalue2 = InputDialog::getText(tr("Set CTSL values with comma"), this, "SL: " + QString::fromStdString(params.get("OSMCustomSpeedLimitC")), false, 1, QString::fromStdString(params.get("OSMCustomSpeedLimitT")));
    if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("OSMCustomSpeedLimitT"))) {
      QStringList list2 = targetvalue2.split(",");
      list_count2 = list2.size();
      params.put("OSMCustomSpeedLimitT", targetvalue2.toStdString());
      refresh();
    } else {
      QStringList list2 = QString::fromStdString(params.get("OSMCustomSpeedLimitT")).split(",");
      list_count2 = list2.size();
    }
    if (list_count1 != list_count2) {
      ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
    }
  });
  refresh();
}

void OSMCustomSpeedLimit::refresh() {
  auto strs1 = QString::fromStdString(params.get("OSMCustomSpeedLimitC"));
  auto strs2 = QString::fromStdString(params.get("OSMCustomSpeedLimitT"));
  edit1.setText(QString::fromStdString(strs1.toStdString()));
  edit2.setText(QString::fromStdString(strs2.toStdString()));
}

DesiredCurvatureLimit::DesiredCurvatureLimit() : AbstractControl(tr("DesiredCurvatureLimit"), tr("Adjust DisiredCurvatureLimit, Default is 0.05(DT_MDL), For HKG, maybe 0.2 is preferred from user's experience. If the steering digs into inside on intersection, upper the value. And then it will limit your scope of steering angle. In case of opposite situation, lower the value. this is multiplier of desired curvature rate not real limit value."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btndigit.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnminus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btnplus.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 50px;
      font-size: 35px;
      font-weight: 500;
      color: #E4E4E4;
      background-color: #393939;
    }
    QPushButton:pressed {
      background-color: #ababab;
    }
  )");
  btndigit.setFixedSize(100, 100);
  btnminus.setFixedSize(100, 100);
  btnplus.setFixedSize(100, 100);
  hlayout->addWidget(&btndigit);
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);
  btndigit.setText("0.01");
  btnminus.setText("-");
  btnplus.setText("+");

  QObject::connect(&btndigit, &QPushButton::clicked, [=]() {
    digit = digit * 10;
    if (digit >= 2) {
      digit = 0.01;
    }
    QString level = QString::number(digit);
    btndigit.setText(level);
  });

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DesiredCurvatureLimit"));
    int value = str.toInt();
    value = value - (digit*100);
    if (value <= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    params.put("DesiredCurvatureLimit", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DesiredCurvatureLimit"));
    int value = str.toInt();
    value = value + (digit*100);
    if (value >= 1000) {
      value = 1000;
    }
    QString values = QString::number(value);
    params.put("DesiredCurvatureLimit", values.toStdString());
    refresh();
  });
  refresh();
}

void DesiredCurvatureLimit::refresh() {
  auto strs = QString::fromStdString(params.get("DesiredCurvatureLimit"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  label.setText("＊ " + QString::fromStdString(valuefs.toStdString()));
}

DynamicTRUD::DynamicTRUD() : AbstractControl(tr("DynamicTR: [Speed] [TRs]"), tr("Defines the following time in seconds at selected vehicle speeds. The planner interpolates between the configured times for the cruise gap set to Dynamic TR."), "../assets/offroad/icon_shell.png") {
}

DynamicTRBySpeed::DynamicTRBySpeed() : ButtonControl("", tr("EDIT"), tr("Enter speeds in the current speed unit and matching following times in seconds. For example, in km/h, speeds 40,80 and times 1.4,2.0 give a following time of 1.7 seconds at 60 km/h. Longer times request a larger gap at the same speed. Enter both lists with commas and select the cruise gap that uses this table in Dynamic TR.")) {
  setTitle(tr("Following Time by Speed"), false);
  edit1.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit2.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit1.setMaximumWidth(420);
  edit2.setMaximumWidth(420);
  edit1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  edit2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->insertWidget(hlayout->count() - 1, &edit1, 1);
  hlayout->insertWidget(hlayout->count() - 1, &edit2, 1);
  hlayout->insertStretch(hlayout->count() - 1);

  connect(this, &ButtonControl::clicked, this, [this]() {
    int list_count1 = 0;
    int list_count2 = 0;
    QString targetvalue1 = InputDialog::getText(tr("Set Speed values with comma"), this, tr("Values are kph or mph"), false, 1, QString::fromStdString(params.get("DynamicTRSpd")));
    if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("DynamicTRSpd"))) {
      QStringList list1 = targetvalue1.split(",");
      list_count1 = list1.size();
      params.put("DynamicTRSpd", targetvalue1.toStdString());
      refresh();
    } else {
      QStringList list1 = QString::fromStdString(params.get("DynamicTRSpd")).split(",");
      list_count1 = list1.size();
    }
    QString targetvalue2 = InputDialog::getText(tr("Set TR values with comma"), this, "SPD: " + QString::fromStdString(params.get("DynamicTRSpd")), false, 1, QString::fromStdString(params.get("DynamicTRSet")));
    if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("DynamicTRSet"))) {
      QStringList list2 = targetvalue2.split(",");
      list_count2 = list2.size();
      params.put("DynamicTRSet", targetvalue2.toStdString());
      refresh();
    } else {
      QStringList list2 = QString::fromStdString(params.get("DynamicTRSet")).split(",");
      list_count2 = list2.size();
    }
    if (list_count1 != list_count2) {
      ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
    }
  });
  refresh();
}

void DynamicTRBySpeed::refresh() {
  auto strs1 = QString::fromStdString(params.get("DynamicTRSpd"));
  auto strs2 = QString::fromStdString(params.get("DynamicTRSet"));
  edit1.setText(QString::fromStdString(strs1.toStdString()));
  edit2.setText(QString::fromStdString(strs2.toStdString()));
}

LaneWidth::LaneWidth() : AbstractControl(tr("Set LaneWidth"), tr("Sets the reference lane width in meters. The default is 3.7 m. Use the speed-based lane-width setting to configure widths that vary with vehicle speed."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LaneWidth"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 23) {
      value = 23;
    }
    QString values = QString::number(value);
    params.put("LaneWidth", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LaneWidth"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 40) {
      value = 40;
    }
    QString values = QString::number(value);
    params.put("LaneWidth", values.toStdString());
    refresh();
  });
  refresh();
}

void LaneWidth::refresh() {
  auto strs = QString::fromStdString(params.get("LaneWidth"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

SpeedLaneWidthUD::SpeedLaneWidthUD() : AbstractControl(tr("Speed LaneWidth: [Spd(m/s)] [LaneWidth]"), tr("Set LaneWidths by speed. Speed is m/s values not kph or mph. (Mid range is interpolation values)"), "../assets/offroad/icon_shell.png") {
}

SpeedLaneWidth::SpeedLaneWidth() : ButtonControl("", tr("EDIT"), tr("Enter vehicle speeds in m/s and matching lane widths in meters. For example, speeds 10,20,30 and widths 3.2,3.5,3.7 give a reference width of 3.35 m at 15 m/s (54 km/h). The planner gives this table more weight when the camera is less confident about lane markings. Keep speeds in increasing order and enter the same number of values in both lists.")) {
  setTitle(tr("Lane Width by Speed"), false);
  edit1.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit2.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit1.setMaximumWidth(420);
  edit2.setMaximumWidth(420);
  edit1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  edit2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->insertWidget(hlayout->count() - 1, &edit1, 1);
  hlayout->insertWidget(hlayout->count() - 1, &edit2, 1);
  hlayout->insertStretch(hlayout->count() - 1);

  connect(this, &ButtonControl::clicked, this, [this]() {
    int list_count1 = 0;
    int list_count2 = 0;
    QString targetvalue1 = InputDialog::getText(tr("Set Speed(m/s) values with comma"), this, tr("Values are m/s unit."), false, 1, QString::fromStdString(params.get("SpdLaneWidthSpd")));
    if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("SpdLaneWidthSpd"))) {
      QStringList list1 = targetvalue1.split(",");
      list_count1 = list1.size();
      params.put("SpdLaneWidthSpd", targetvalue1.toStdString());
      refresh();
    } else {
      QStringList list1 = QString::fromStdString(params.get("SpdLaneWidthSpd")).split(",");
      list_count1 = list1.size();
    }
    QString targetvalue2 = InputDialog::getText(tr("Set LW(m) values with comma"), this, "SPD: " + QString::fromStdString(params.get("SpdLaneWidthSpd")), false, 1, QString::fromStdString(params.get("SpdLaneWidthSet")));
    if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("SpdLaneWidthSet"))) {
      QStringList list2 = targetvalue2.split(",");
      list_count2 = list2.size();
      params.put("SpdLaneWidthSet", targetvalue2.toStdString());
      refresh();
    } else {
      QStringList list2 = QString::fromStdString(params.get("SpdLaneWidthSet")).split(",");
      list_count2 = list2.size();
    }
    if (list_count1 != list_count2) {
      ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
    }
  });
  refresh();
}

void SpeedLaneWidth::refresh() {
  auto strs1 = QString::fromStdString(params.get("SpdLaneWidthSpd"));
  auto strs2 = QString::fromStdString(params.get("SpdLaneWidthSet"));
  edit1.setText(QString::fromStdString(strs1.toStdString()));
  edit2.setText(QString::fromStdString(strs2.toStdString()));
}

OPKRTopTextView::OPKRTopTextView() : AbstractControl(tr("Bottom Text View"), tr("Selects which information appears along the bottom of the driving display. The street name needs data from the configured map source."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TopTextView"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 7;
    }
    QString values = QString::number(value);
    params.put("TopTextView", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("TopTextView"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 8) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("TopTextView", values.toStdString());
    refresh();
  });
  refresh();
}

void OPKRTopTextView::refresh() {
  QString option = QString::fromStdString(params.get("TopTextView"));
  if (option == "0") {
    label.setText(tr("None"));
    QUIState::ui_state.scene.top_text_view = 0;
  } else if (option == "1") {
    label.setText(tr("Date+Time"));
    QUIState::ui_state.scene.top_text_view = 1;
  } else if (option == "2") {
    label.setText(tr("Date"));
    QUIState::ui_state.scene.top_text_view = 2;
  } else if (option == "3") {
    label.setText(tr("Time"));
    QUIState::ui_state.scene.top_text_view = 3;
  } else if (option == "4") {
    label.setText(tr("Date+Time+Str"));
    QUIState::ui_state.scene.top_text_view = 4;
  } else if (option == "5") {
    label.setText(tr("Date+Str"));
    QUIState::ui_state.scene.top_text_view = 5;
  } else if (option == "6") {
    label.setText(tr("Time+Str"));
    QUIState::ui_state.scene.top_text_view = 6;
  } else {
    label.setText(tr("StreetName"));
    QUIState::ui_state.scene.top_text_view = 7;
  }
}

OPKREdgeOffset::OPKREdgeOffset() : AbstractControl("", tr("Set independent offsets near the left and right road edges. Positive values move the planned path left and negative values move it right. Enable the road edge option to apply these values."), "") {
  setTitle(tr("Road Edge Offsets"), false);

  labell1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell1.setText(tr("LeftEdge: "));
  hlayout->addWidget(&labell1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labell);
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(80, 100);
  btnplusl.setFixedSize(80, 100);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&btnplusl);

  labelr1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  labelr1.setText(tr("RightEdge: "));
  hlayout->addWidget(&labelr1);
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labelr);
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setFixedSize(80, 100);
  btnplusr.setFixedSize(80, 100);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&btnplusr);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LeftEdgeOffset"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("LeftEdgeOffset", values.toStdString());
    refreshl();
  });
  
  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("LeftEdgeOffset"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("LeftEdgeOffset", values.toStdString());
    refreshl();
  });
  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RightEdgeOffset"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -50) {
      value = -50;
    }
    QString values = QString::number(value);
    params.put("RightEdgeOffset", values.toStdString());
    refreshr();
  });
  
  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RightEdgeOffset"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("RightEdgeOffset", values.toStdString());
    refreshr();
  });
  refreshl();
  refreshr();
}

void OPKREdgeOffset::refreshl() {
  auto strs = QString::fromStdString(params.get("LeftEdgeOffset"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  labell.setText(QString::fromStdString(valuefs.toStdString()));
}

void OPKREdgeOffset::refreshr() {
  auto strs = QString::fromStdString(params.get("RightEdgeOffset"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.01;
  QString valuefs = QString::number(valuef);
  labelr.setText(QString::fromStdString(valuefs.toStdString()));
}

ToAvoidLKASFault::ToAvoidLKASFault() : AbstractControl("", tr("MaxAngle sets the steering angle threshold. MaxFrame sets how many consecutive steering frames are allowed past that threshold before the controller briefly releases the LKAS request."), "") {
  setTitle(tr("LKAS Fault Prevention Thresholds"), false);

  labell1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell1.setText(tr("MaxAngle: "));
  hlayout->addWidget(&labell1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labell);
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(90, 100);
  btnplusl.setFixedSize(90, 100);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&btnplusl);

  labelr1.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  labelr1.setText(tr("MaxFrame: "));
  hlayout->addWidget(&labelr1);
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&labelr);
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setFixedSize(90, 100);
  btnplusr.setFixedSize(90, 100);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&btnplusr);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AvoidLKASFaultMaxAngle"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 45) {
      value = 45;
    }
    QString values = QString::number(value);
    params.put("AvoidLKASFaultMaxAngle", values.toStdString());
    refreshl();
  });
  
  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AvoidLKASFaultMaxAngle"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 99) {
      value = 99;
    }
    QString values = QString::number(value);
    params.put("AvoidLKASFaultMaxAngle", values.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AvoidLKASFaultMaxFrame"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 10) {
      value = 10;
    }
    QString values = QString::number(value);
    params.put("AvoidLKASFaultMaxFrame", values.toStdString());
    refreshr();
  });
  
  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AvoidLKASFaultMaxFrame"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 150) {
      value = 150;
    }
    QString values = QString::number(value);
    params.put("AvoidLKASFaultMaxFrame", values.toStdString());
    refreshr();
  });
  refreshl();
  refreshr();
}

void ToAvoidLKASFault::refreshl() {
  labell.setText(QString::fromStdString(params.get("AvoidLKASFaultMaxAngle")));
}

void ToAvoidLKASFault::refreshr() {
  labelr.setText(QString::fromStdString(params.get("AvoidLKASFaultMaxFrame")));
}

RoutineDriveOption::RoutineDriveOption() : AbstractControl("", tr("CO applies saved camera offsets and SL uses saved speed limits for recognized roads. Enable routine driving and supply matching road data before using these options."), "") {
  setTitle(tr("Saved Route Options"), false);

  btn0.setFixedSize(125, 100);
  btn1.setFixedSize(125, 100);
  btn0.setText("CO");
  btn1.setText("SL");
  hlayout->addStretch();
  hlayout->addWidget(&btn0);
  hlayout->addWidget(&btn1);

  QObject::connect(&btn0, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RoutineDriveOption"));
    bool is_value = str.contains("0");
    if (is_value) {
      QString values = str.replace("0", "");
      params.put("RoutineDriveOption", values.toStdString());
    } else {
      QString values = str + "0";
      params.put("RoutineDriveOption", values.toStdString());
    }
    refresh();
  });
  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("RoutineDriveOption"));
    bool is_value = str.contains("1");
    if (is_value) {
      QString values = str.replace("1", "");
      params.put("RoutineDriveOption", values.toStdString());
    } else {
      QString values = str + "1";
      params.put("RoutineDriveOption", values.toStdString());
    }
    refresh();
  });
  refresh();
}

void RoutineDriveOption::refresh() {
  QString option = QString::fromStdString(params.get("RoutineDriveOption"));
  if (option.contains("0")) {
    btn0.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
  } else {
    btn0.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  }
  if (option.contains("1")) {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #00A12E;
    )");
  } else {
    btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
    )");
  }
}

RPMAnimatedMaxValue::RPMAnimatedMaxValue() : AbstractControl(tr("AnimatedRPM Max"), tr("Sets the top of the animated tachometer scale. The same engine RPM fills less of the gauge when the maximum is higher."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AnimatedRPMMax"));
    int value = str.toInt();
    value = value - 100;
    if (value <= 500) {
      value = 500;
    }
    QString values = QString::number(value);
    params.put("AnimatedRPMMax", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("AnimatedRPMMax"));
    int value = str.toInt();
    value = value + 100;
    if (value >= 6500) {
      value = 6500;
    }
    QString values = QString::number(value);
    params.put("AnimatedRPMMax", values.toStdString());
    refresh();
  });
  refresh();
}

void RPMAnimatedMaxValue::refresh() {
  label.setText(QString::fromStdString(params.get("AnimatedRPMMax")));
}

UserSpecificFeature::UserSpecificFeature() : AbstractControl(tr("FeatureNumber"), tr("Selects a vehicle-specific feature number. Zero uses standard behavior. Code 11 changes the gear condition used for steering on supported Hyundai and Kia configurations. Use a code only when specified for your vehicle."), "") {
  btn.setStyleSheet(R"(
    padding: -10;
    border-radius: 35px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  edit.setStyleSheet(R"(
    background-color: grey;
    font-size: 55px;
    font-weight: 500;
    height: 120px;
  )");
  btn.setFixedSize(150, 100);
  edit.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->addWidget(&edit);
  hlayout->addWidget(&btn);

  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    QString targetvalue = InputDialog::getText(tr("User Specific Features"), this, tr("Put your number you know."), false, 1, QString::fromStdString(params.get("UserSpecificFeature")));
    if (targetvalue.length() > 0 && targetvalue != QString::fromStdString(params.get("UserSpecificFeature"))) {
      params.put("UserSpecificFeature", targetvalue.toStdString());
      refresh();
    }
   });
  refresh();
}

void UserSpecificFeature::refresh() {
  auto strs = QString::fromStdString(params.get("UserSpecificFeature"));
  edit.setText(QString::fromStdString(strs.toStdString()));
  btn.setText(tr("SET"));
}

MultipleLatSelect::MultipleLatSelect() : AbstractControl(tr("Multi LateralControl"), tr("Chooses whether multiple lateral controllers are selected using vehicle speed or steering angle. The controller switches at the thresholds set in the matching tuning screen."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  auto str = QString::fromStdString(params.get("MultipleLateralUse"));
  m_nMethod = str.toInt();

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    m_nMethod -= 1;
    if (m_nMethod < 0) {
      m_nMethod = 3;
    }

    QString values = QString::number(m_nMethod);
    params.put("MultipleLateralUse", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
  
    m_nMethod += 1;
    if (m_nMethod > 3) {
      m_nMethod = 0;
    }
    QString values = QString::number(m_nMethod);
    params.put("MultipleLateralUse", values.toStdString());
    refresh();
  });
  refresh();
}

void MultipleLatSelect::refresh() {
  QString strMethod;

  switch( m_nMethod )
  {
    case 0 : strMethod = "Spd_Split"; break;
    case 1 : strMethod = "Ang_Split"; break;
    case 2 : strMethod = "Ang_Intrp"; break;
    case 3 : strMethod = "Spd_Intrp"; break;
    default :
      strMethod = "None"; 
      break;
  }


  label.setText( strMethod );
}

MultipleLateralSpeed::MultipleLateralSpeed() : AbstractControl("", tr("Assign steering controllers to speed ranges and set the transition speeds between them. The table is used when multiple lateral control is configured to switch by speed."), "") {
  setTitle(tr("Controller Selection by Speed"), false);
  label1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label1.setText(tr("SPD: "));
  hlayout->addWidget(&label1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(70, 100);
  btnplusl.setFixedSize(70, 100);
  btnminusr.setFixedSize(70, 100);
  btnplusr.setFixedSize(70, 100);
  btn1.setFixedSize(150, 100);
  btn2.setFixedSize(150, 100);
  btn3.setFixedSize(150, 100);

  hlayout->addWidget(&btn1);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&labell);
  hlayout->addWidget(&btnplusl);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&labelr);
  hlayout->addWidget(&btnplusr);
  hlayout->addWidget(&btn3);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
    int value = list[0].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpS", str.toStdString());
    refresh1();
  });

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
    int value = list[1].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpS", str.toStdString());
    refresh2();
  });

  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
    int value = list[2].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[2] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpS", str.toStdString());
    refresh3();
  });

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
    int value = list[0].toInt();
    value = value - 5;
    if (value <= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralSpd", str.toStdString());
    refreshl();
  });

  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
    int value = list[0].toInt();
    int valuem = list[1].toInt();
    value = value + 5;
    if (value >= (valuem - 5)) {
      value = valuem - 5;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralSpd", str.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
    int value = list[1].toInt();
    int valuem = list[0].toInt();
    value = value - 5;
    if (value <= (valuem + 5)) {
      value = valuem + 5;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralSpd", str.toStdString());
    refreshr();
  });

  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
    int value = list[1].toInt();
    value = value + 5;
    if (value >= 110) {
      value = 110;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralSpd", str.toStdString());
    refreshr();
  });
  refresh1();
  refresh2();
  refresh3();
  refreshl();
  refreshr();
}

void MultipleLateralSpeed::refresh1() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
  if (list[0] == "0") {
    btn1.setText("PID");
  } else if (list[0] == "1") {
    btn1.setText("IND");
  } else if (list[0] == "2") {
    btn1.setText("LQR");
  } else if (list[0] == "3") {
    btn1.setText("TOQ");
  }
}

void MultipleLateralSpeed::refresh2() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
  if (list[1] == "0") {
    btn2.setText("PID");
  } else if (list[1] == "1") {
    btn2.setText("IND");
  } else if (list[1] == "2") {
    btn2.setText("LQR");
  } else if (list[1] == "3") {
    btn2.setText("TOQ");
  }
}

void MultipleLateralSpeed::refresh3() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpS")).split(",");
  if (list[2] == "0") {
    btn3.setText("PID");
  } else if (list[2] == "1") {
    btn3.setText("IND");
  } else if (list[2] == "2") {
    btn3.setText("LQR");
  } else if (list[2] == "3") {
    btn3.setText("TOQ");
  }
}

void MultipleLateralSpeed::refreshl() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
  labell.setText(list[0]);
}

void MultipleLateralSpeed::refreshr() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralSpd")).split(",");
  labelr.setText(list[1]);
}

MultipleLateralAngle::MultipleLateralAngle() : AbstractControl("", tr("Assign steering controllers to angle ranges and set the transition angles. The table is used when multiple lateral control is configured to switch by steering angle."), "") {
  setTitle(tr("Controller Selection by Steering Angle"), false);
  label1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  label1.setText(tr("ANG: "));
  hlayout->addWidget(&label1);
  labell.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labell.setStyleSheet("color: #e0e879");
  labelr.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  labelr.setStyleSheet("color: #e0e879");
  btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btnminusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusl.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplusr.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminusl.setFixedSize(70, 100);
  btnplusl.setFixedSize(70, 100);
  btnminusr.setFixedSize(70, 100);
  btnplusr.setFixedSize(70, 100);
  btn1.setFixedSize(150, 100);
  btn2.setFixedSize(150, 100);
  btn3.setFixedSize(150, 100);

  hlayout->addWidget(&btn1);
  hlayout->addWidget(&btnminusl);
  hlayout->addWidget(&labell);
  hlayout->addWidget(&btnplusl);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btnminusr);
  hlayout->addWidget(&labelr);
  hlayout->addWidget(&btnplusr);
  hlayout->addWidget(&btn3);

  btnminusl.setText("－");
  btnplusl.setText("＋");
  btnminusr.setText("－");
  btnplusr.setText("＋");

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
    int value = list[0].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpA", str.toStdString());
    refresh1();
  });

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
    int value = list[1].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpA", str.toStdString());
    refresh2();
  });

  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
    int value = list[2].toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    list[2] = values;
    QString str = list.join(",");
    params.put("MultipleLateralOpA", str.toStdString());
    refresh3();
  });

  QObject::connect(&btnminusl, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
    int value = list[0].toInt();
    value = value - 5;
    if (value <= 5) {
      value = 5;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralAng", str.toStdString());
    refreshl();
  });

  QObject::connect(&btnplusl, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
    int value = list[0].toInt();
    int valuem = list[1].toInt();
    value = value + 5;
    if (value >= (valuem - 5)) {
      value = valuem - 5;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("MultipleLateralAng", str.toStdString());
    refreshl();
  });

  QObject::connect(&btnminusr, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
    int value = list[1].toInt();
    int valuem = list[0].toInt();
    value = value - 5;
    if (value <= (valuem + 5)) {
      value = valuem + 5;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralAng", str.toStdString());
    refreshr();
  });

  QObject::connect(&btnplusr, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
    int value = list[1].toInt();
    value = value + 5;
    if (value >= 90) {
      value = 90;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("MultipleLateralAng", str.toStdString());
    refreshr();
  });
  refresh1();
  refresh2();
  refresh3();
  refreshl();
  refreshr();
}

void MultipleLateralAngle::refresh1() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
  if (list[0] == "0") {
    btn1.setText("PID");
  } else if (list[0] == "1") {
    btn1.setText("IND");
  } else if (list[0] == "2") {
    btn1.setText("LQR");
  } else if (list[0] == "3") {
    btn1.setText("TOQ");
  }
}

void MultipleLateralAngle::refresh2() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
  if (list[1] == "0") {
    btn2.setText("PID");
  } else if (list[1] == "1") {
    btn2.setText("IND");
  } else if (list[1] == "2") {
    btn2.setText("LQR");
  } else if (list[1] == "3") {
    btn2.setText("TOQ");
  }
}

void MultipleLateralAngle::refresh3() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralOpA")).split(",");
  if (list[2] == "0") {
    btn3.setText("PID");
  } else if (list[2] == "1") {
    btn3.setText("IND");
  } else if (list[2] == "2") {
    btn3.setText("LQR");
  } else if (list[2] == "3") {
    btn3.setText("TOQ");
  }
}

void MultipleLateralAngle::refreshl() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
  labell.setText(list[0]);
}

void MultipleLateralAngle::refreshr() {
  QStringList list = QString::fromStdString(params.get("MultipleLateralAng")).split(",");
  labelr.setText(list[1]);
}

StoppingDist::StoppingDist() : AbstractControl(tr("Stopping Distance(m)"), tr("Car starts to stop under the value."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("StoppingDist"));
    int value = str.toInt();
    value = value - 1;
    if (value <= 30) {
      value = 30;
    }
    QString values = QString::number(value);
    params.put("StoppingDist", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("StoppingDist"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 60) {
      value = 60;
    }
    QString values = QString::number(value);
    params.put("StoppingDist", values.toStdString());
    refresh();
  });
  refresh();
}

void StoppingDist::refresh() {
  auto strs = QString::fromStdString(params.get("StoppingDist"));
  int valuei = strs.toInt();
  float valuef = valuei * 0.1;
  QString valuefs = QString::number(valuef);
  label.setText(QString::fromStdString(valuefs.toStdString()));
}

VariableCruiseLevel::VariableCruiseLevel() : AbstractControl(tr("Button Spamming Level"), tr("High values make early stopping and starting, but might be not comfortable. Low values are the opposite."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("VarCruiseSpeedFactor"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 16;
    }
    QString values = QString::number(value);
    params.put("VarCruiseSpeedFactor", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("VarCruiseSpeedFactor"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 17) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("VarCruiseSpeedFactor", values.toStdString());
    refresh();
  });
  refresh();
}

void VariableCruiseLevel::refresh() {
  label.setText(QString::fromStdString(params.get("VarCruiseSpeedFactor")));
}

ExternalDeviceIP::ExternalDeviceIP() : AbstractControl(tr("ExternalDevIP"), tr("Enter the IPv4 address of the phone that runs the navigation app. Automatic discovery can display guidance. Cruise button deceleration requires an explicitly entered phone address."), "") {
  btn.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  edit.setStyleSheet(R"(
    background-color: grey;
    font-size: 55px;
    font-weight: 500;
    height: 120px;
  )");

  btn.setFixedSize(150, 100);
  btn.setText(tr("SET"));
  edit.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);

  hlayout->addWidget(&edit);
  hlayout->addWidget(&btn);


  QObject::connect(&btn, &QPushButton::clicked, [=]() {
    QString eip_address = InputDialog::getText(tr("Input Your External Dev IP"), this, tr("Seperate with (,) for multiple IP"), false, 1, QString::fromStdString(params.get("ExternalDeviceIP")));
    if (eip_address.length() > 0) {
      params.put("ExternalDeviceIP", eip_address.toStdString());
    }
    refresh();
  });
  refresh();
}

void ExternalDeviceIP::refresh() {
  auto strs = QString::fromStdString(params.get("ExternalDeviceIP"));
  edit.setText(QString::fromStdString(strs.toStdString()));
}

DoNotDisturbMode::DoNotDisturbMode() : AbstractControl(tr("DoNotDisturb Mode"), tr("Off Event notification, Screen and Sound of Device. You can enable this touching Left-Top Box like a button on onroad screen."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("◀");
  btnplus.setText("▶");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DoNotDisturbMode"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 3;
    }
    QString values = QString::number(value);
    params.put("DoNotDisturbMode", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("DoNotDisturbMode"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 4) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("DoNotDisturbMode", values.toStdString());
    refresh();
  });
  refresh();
}

void DoNotDisturbMode::refresh() {
  QString option = QString::fromStdString(params.get("DoNotDisturbMode"));
  if (option == "0") {
    label.setText(tr("NotUse"));
    QUIState::ui_state.scene.do_not_disturb_mode = 0;
  } else if (option == "1") {
    label.setText(tr("SCROffOnly"));
    QUIState::ui_state.scene.do_not_disturb_mode = 1;
  } else if (option == "2") {
    label.setText(tr("SNDOffOnly"));
    QUIState::ui_state.scene.do_not_disturb_mode = 2;
  } else {
    label.setText(tr("BothOff"));
    QUIState::ui_state.scene.do_not_disturb_mode = 3;
  }
}

CruiseGapBySpd::CruiseGapBySpd() : AbstractControl("", tr("The three speed thresholds divide driving into four ranges. Select a cruise gap for each range. Enable Cruise Gap Change by Speed to use the table."), "") {
  setTitle(tr("Cruise Gap by Speed"), false);
  label1.setAlignment(Qt::AlignCenter);
  label1.setStyleSheet("color: #e0e879; font-size: 42px;");
  label2.setAlignment(Qt::AlignCenter);
  label2.setStyleSheet("color: #e0e879; font-size: 42px;");
  label3.setAlignment(Qt::AlignCenter);
  label3.setStyleSheet("color: #e0e879; font-size: 42px;");
  btn1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btn4.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 50px;
    font-weight: 500;
    color: #e0e879;
    background-color: #808080;
  )");
  btnminus1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus1.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus2.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus3.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus1.setFixedSize(60, 100);
  btnplus1.setFixedSize(60, 100);
  btnminus2.setFixedSize(60, 100);
  btnplus2.setFixedSize(60, 100);
  btnminus3.setFixedSize(60, 100);
  btnplus3.setFixedSize(60, 100);
  btn1.setFixedSize(72, 100);
  btn2.setFixedSize(72, 100);
  btn3.setFixedSize(72, 100);
  btn4.setFixedSize(72, 100);

  hlayout->setSpacing(10);
  hlayout->addWidget(&btn1);
  hlayout->addWidget(&btnminus1);
  hlayout->addWidget(&label1);
  hlayout->addWidget(&btnplus1);
  hlayout->addWidget(&btn2);
  hlayout->addWidget(&btnminus2);
  hlayout->addWidget(&label2);
  hlayout->addWidget(&btnplus2);
  hlayout->addWidget(&btn3);
  hlayout->addWidget(&btnminus3);
  hlayout->addWidget(&label3);
  hlayout->addWidget(&btnplus3);
  hlayout->addWidget(&btn4);

  btnminus1.setText("－");
  btnplus1.setText("＋");
  btnminus2.setText("－");
  btnplus2.setText("＋");
  btnminus3.setText("－");
  btnplus3.setText("＋");

  QObject::connect(&btn1, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
    int value = list[0].toInt();
    value = value + 1;
    if (value >= 5) {
      value = 1;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdGap", str.toStdString());
    refresh1();
  });

  QObject::connect(&btn2, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
    int value = list[1].toInt();
    value = value + 1;
    if (value >= 5) {
      value = 1;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdGap", str.toStdString());
    refresh2();
  });

  QObject::connect(&btn3, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
    int value = list[2].toInt();
    value = value + 1;
    if (value >= 5) {
      value = 1;
    }
    QString values = QString::number(value);
    list[2] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdGap", str.toStdString());
    refresh3();
  });

  QObject::connect(&btn4, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
    int value = list[3].toInt();
    value = value + 1;
    if (value >= 5) {
      value = 1;
    }
    QString values = QString::number(value);
    list[3] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdGap", str.toStdString());
    refresh4();
  });

  QObject::connect(&btnminus1, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[0].toInt();
    value = value - 5;
    if (value <= 0) {
      value = 0;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh5();
  });

  QObject::connect(&btnplus1, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[0].toInt();
    int valuem = list[1].toInt();
    value = value + 5;
    if (value >= (valuem - 5)) {
      value = valuem - 5;
    }
    QString values = QString::number(value);
    list[0] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh5();
  });

  QObject::connect(&btnminus2, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[1].toInt();
    int valuem = list[0].toInt();
    value = value - 5;
    if (value <= (valuem + 5)) {
      value = valuem + 5;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh6();
  });

  QObject::connect(&btnplus2, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[1].toInt();
    int valuem = list[2].toInt();
    value = value + 5;
    if (value >= (valuem - 5)) {
      value = valuem - 5;
    }
    QString values = QString::number(value);
    list[1] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh6();
  });

  QObject::connect(&btnminus3, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[2].toInt();
    int valuem = list[1].toInt();
    value = value - 5;
    if (value <= (valuem + 5)) {
      value = valuem + 5;
    }
    QString values = QString::number(value);
    list[2] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh7();
  });

  QObject::connect(&btnplus3, &QPushButton::clicked, [=]() {
    QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
    int value = list[2].toInt();
    value = value + 5;
    if (value >= 160) {
      value = 160;
    }
    QString values = QString::number(value);
    list[2] = values;
    QString str = list.join(",");
    params.put("CruiseGapBySpdSpd", str.toStdString());
    refresh7();
  });

  refresh1();
  refresh2();
  refresh3();
  refresh4();
  refresh5();
  refresh6();
  refresh7();
}

void CruiseGapBySpd::refresh1() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
  btn1.setText(list[0]);
}

void CruiseGapBySpd::refresh2() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
  btn2.setText(list[1]);
}

void CruiseGapBySpd::refresh3() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
  btn3.setText(list[2]);
}

void CruiseGapBySpd::refresh4() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdGap")).split(",");
  btn4.setText(list[3]);
}

void CruiseGapBySpd::refresh5() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
  label1.setText(list[0]);
}

void CruiseGapBySpd::refresh6() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
  label2.setText(list[1]);
}

void CruiseGapBySpd::refresh7() {
  QStringList list = QString::fromStdString(params.get("CruiseGapBySpdSpd")).split(",");
  label3.setText(list[2]);
}

CruiseSetwithRoadLimitSpeedOffset::CruiseSetwithRoadLimitSpeedOffset() : AbstractControl(tr("CruiseSet RoadLimitSpd Ofs"), tr("CruiseSet with RoadLimitSpeed Offset Value. This will add offset to navi road limit speed."), "../assets/offroad/icon_shell.png") {

  label.setAlignment(Qt::AlignVCenter|Qt::AlignRight);
  label.setStyleSheet("color: #e0e879");
  hlayout->addWidget(&label);

  btnminus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnplus.setStyleSheet(R"(
    padding: 0;
    border-radius: 50px;
    font-size: 35px;
    font-weight: 500;
    color: #E4E4E4;
    background-color: #393939;
  )");
  btnminus.setFixedSize(150, 100);
  btnplus.setFixedSize(150, 100);
  btnminus.setText("－");
  btnplus.setText("＋");
  hlayout->addWidget(&btnminus);
  hlayout->addWidget(&btnplus);

  QObject::connect(&btnminus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseSetwithRoadLimitSpeedOffset"));
    int value = str.toInt();
    value = value - 1;
    if (value <= -1) {
      value = 0;
    }
    QString values = QString::number(value);
    params.put("CruiseSetwithRoadLimitSpeedOffset", values.toStdString());
    refresh();
  });
  
  QObject::connect(&btnplus, &QPushButton::clicked, [=]() {
    auto str = QString::fromStdString(params.get("CruiseSetwithRoadLimitSpeedOffset"));
    int value = str.toInt();
    value = value + 1;
    if (value >= 50) {
      value = 50;
    }
    QString values = QString::number(value);
    params.put("CruiseSetwithRoadLimitSpeedOffset", values.toStdString());
    refresh();
  });
  refresh();
}

void CruiseSetwithRoadLimitSpeedOffset::refresh() {
  label.setText(QString::fromStdString(params.get("CruiseSetwithRoadLimitSpeedOffset")));
}

VCurvSpeedUD::VCurvSpeedUD() : AbstractControl(tr("VisionCurvDecel([CV] [TargetSpeed])"), tr("Adjust the curve deceleration speed according to the model speed(curvature). (interpolation and list value)"), "../assets/offroad/icon_shell.png") {
}


VCurvSpeed::VCurvSpeed() : ButtonControl("", tr("EDIT"), tr("The first list contains curve speeds estimated by the camera model, where a lower value represents a tighter curve. The second list contains cruise targets. For example, in km/h, model speeds 50,70 and targets 58,73 give 65.5 at a model speed of 60. The controller rounds that result down to 63 in 3 km/h steps. Enter comma-separated lists of equal length and enable vision curve deceleration.")) {
  setTitle(tr("Vision Curve Speed Table"), false);
  edit1.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit2.setStyleSheet(R"(
    background-color: grey;
    font-size: 42px;
    font-weight: 500;
    height: 96px;
  )");
  edit1.setMaximumWidth(420);
  edit2.setMaximumWidth(420);
  edit1.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  edit2.setAlignment(Qt::AlignVCenter|Qt::AlignLeft);
  hlayout->insertWidget(hlayout->count() - 1, &edit1, 1);
  hlayout->insertWidget(hlayout->count() - 1, &edit2, 1);
  hlayout->insertStretch(hlayout->count() - 1);
  connect(this, &ButtonControl::clicked, this, [this]() {
    int list_count1 = 0;
    int list_count2 = 0;
    bool is_metric = params.getBool("IsMetric");
    if (is_metric) {
      QString targetvalue1 = InputDialog::getText(tr("Set CV values with comma"), this, tr("Values are curve vector"), false, 1, QString::fromStdString(params.get("VCurvSpeedC")));
      if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("VCurvSpeedC"))) {
        QStringList list1 = targetvalue1.split(",");
        list_count1 = list1.size();
        params.put("VCurvSpeedC", targetvalue1.toStdString());
        refresh();
      } else {
        QStringList list1 = QString::fromStdString(params.get("VCurvSpeedC")).split(",");
        list_count1 = list1.size();
      }
      QString targetvalue2 = InputDialog::getText(tr("Set TS values with comma"), this, "CV: " + QString::fromStdString(params.get("VCurvSpeedC")), false, 1, QString::fromStdString(params.get("VCurvSpeedT")));
      if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("VCurvSpeedT"))) {
        QStringList list2 = targetvalue2.split(",");
        list_count2 = list2.size();
        params.put("VCurvSpeedT", targetvalue2.toStdString());
        refresh();
      } else {
        QStringList list2 = QString::fromStdString(params.get("VCurvSpeedT")).split(",");
        list_count2 = list2.size();
      }
      if (list_count1 != list_count2) {
        ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
      }
    } else {
      QString targetvalue1 = InputDialog::getText(tr("Set CV values with comma"), this, tr("Values are curve vector"), false, 1, QString::fromStdString(params.get("VCurvSpeedCMPH")));
      if (targetvalue1.length() > 0 && targetvalue1 != QString::fromStdString(params.get("VCurvSpeedCMPH"))) {
        QStringList list1 = targetvalue1.split(",");
        list_count1 = list1.size();
        params.put("VCurvSpeedCMPH", targetvalue1.toStdString());
        refresh();
      } else {
        QStringList list1 = QString::fromStdString(params.get("VCurvSpeedCMPH")).split(",");
        list_count1 = list1.size();
      }
      QString targetvalue2 = InputDialog::getText(tr("Set TS values with comma"), this, "CV: " + QString::fromStdString(params.get("VCurvSpeedCMPH")), false, 1, QString::fromStdString(params.get("VCurvSpeedTMPH")));
      if (targetvalue2.length() > 0 && targetvalue2 != QString::fromStdString(params.get("VCurvSpeedTMPH"))) {
        QStringList list2 = targetvalue2.split(",");
        list_count2 = list2.size();
        params.put("VCurvSpeedTMPH", targetvalue2.toStdString());
        refresh();
      } else {
        QStringList list2 = QString::fromStdString(params.get("VCurvSpeedTMPH")).split(",");
        list_count2 = list2.size();
      }
      if (list_count1 != list_count2) {
        ConfirmationDialog::alert(tr("Index count does not match. Check your input again."), this);
      }
    }
  });
  refresh();
}

void VCurvSpeed::refresh() {
  bool is_metric = params.getBool("IsMetric");
  auto strs1 = QString::fromStdString(params.get("VCurvSpeedC"));
  auto strs2 = QString::fromStdString(params.get("VCurvSpeedT"));
  if (!is_metric) {
    strs1 = QString::fromStdString(params.get("VCurvSpeedCMPH"));
    strs2 = QString::fromStdString(params.get("VCurvSpeedTMPH"));
  }
  edit1.setText(QString::fromStdString(strs1.toStdString()));
  edit2.setText(QString::fromStdString(strs2.toStdString()));
}
