// SPDX-License-Identifier: MIT
#include "developer.h"

#include "../core/conf.h"
#include "../core/dev_options.h"
#include "../core/io_session.h"
#include "../core/system.h"
#include "../ui/theme.h"
#include "../ui/widgets.h"

#include <QDateTime>
#include <QDesktopServices>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QStandardPaths>
#include <QStorageInfo>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

#include <csignal>

#include <algorithm>

namespace pibridge::app {

namespace {

QString sizeText(qint64 b) {
    if (b >= 1024LL * 1024 * 1024) {
        return QStringLiteral("%1 GB").arg(static_cast<double>(b) / (1024.0 * 1024 * 1024), 0, 'f', 1);
    }
    if (b >= 1024LL * 1024) {
        return QStringLiteral("%1 MB").arg(static_cast<double>(b) / (1024.0 * 1024), 0, 'f', 1);
    }
    return QStringLiteral("%1 KB").arg(std::max<qint64>(1, b / 1024));
}

QString dataHome() {
    const QString x = qEnvironmentVariable("XDG_DATA_HOME");
    return x.startsWith(QLatin1Char('/')) ? x : QDir::homePath() + QStringLiteral("/.local/share");
}

} // namespace

DeveloperPage::DeveloperPage(Conf& conf, IoSessionControl& direct, QWidget* parent)
    : QWidget(parent), conf_(conf), direct_(direct) {
    setObjectName(QStringLiteral("page"));
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* content = new QWidget;
    content->setObjectName(QStringLiteral("page"));
    scroll->setWidget(content);
    outer->addWidget(scroll);
    auto* root = new QVBoxLayout(content);
    root->setContentsMargins(18, 12, 18, 12);
    root->setSpacing(10);
    auto* heading = new QLabel(QStringLiteral("Developer"));
    heading->setFont(pibridge::ui::titleFont(24));
    root->addWidget(heading);
    note_ = pibridge::ui::dimLabel(QString());
    note_->setWordWrap(true);
    root->addWidget(note_);

    const auto toggleRow = [this](pibridge::ui::Card* card, const QString& label, const char* key, const QString& tip) {
        auto* t = new pibridge::ui::Toggle;
        connect(t, &pibridge::ui::Toggle::toggled, this,
                [this, key](bool on) { save(key, on ? QStringLiteral("on") : QStringLiteral("off")); });
        card->body()->addWidget(pibridge::ui::settingRow(label, t, nullptr, false, tip));
        return t;
    };

    // ---- where
    auto* where = new pibridge::ui::Card(QStringLiteral("Diagnostics folder"));
    where->body()->addWidget(pibridge::ui::dimLabel(QStringLiteral(
        "Where the dumps, logs, takes and camera recordings below are written. They grow fast (a camera recording "
        "runs to gigabytes a minute): a large, fast disk.")));
    auto* row = new QHBoxLayout;
    dir_ = new QLineEdit;
    dir_->setReadOnly(true);
    row->addWidget(dir_, 1);
    auto* change = pibridge::ui::toolButton(QStringLiteral("CHANGE..."));
    connect(change, &QPushButton::clicked, this, &DeveloperPage::chooseDir);
    row->addWidget(change);
    auto* open = pibridge::ui::toolButton(QStringLiteral("OPEN FOLDER"));
    connect(open, &QPushButton::clicked, this, [this] {
        QDir().mkpath(dir());
        QDesktopServices::openUrl(QUrl::fromLocalFile(dir()));
    });
    row->addWidget(open);
    where->body()->addLayout(row);
    free_ = pibridge::ui::dimLabel(QString());
    where->body()->addWidget(free_);
    root->addWidget(where);

    // ---- controllers
    auto* ctrl = new pibridge::ui::Card(QStringLiteral("Controllers"));
    ctrlShadow_ = toggleRow(
        ctrl, QStringLiteral("Shadow tracker"), devkey::kCtrlShadow,
        QStringLiteral("With Pimax's controller engine, PiBridge's own controller tracker runs beside it on the same "
                       "camera frames and both are logged against each other (pibridge-headtrack's ctrl-shadow CSV "
                       "in ~/.local/share/pibridge/ctrl-shadow). The game still gets Pimax's controllers. Needs "
                       "Pimax head tracking with Pimax's controller engine."));
    ctrlDump_ = toggleRow(
        ctrl, QStringLiteral("Dump the tracker's inputs"), devkey::kCtrlDump,
        QStringLiteral("Everything PiBridge's controller tracker sees (LED blobs and controller IMU, in order) to "
                       "ctrl-DATE.dump: pibridge-ctrlbench --dump replays the session exactly. With the shadow "
                       "tracker on, the shadow's inputs. About 10-20 MB a minute."));
    ctrlImuLog_ = toggleRow(
        ctrl, QStringLiteral("Controller fuser logs"), devkey::kCtrlImuLog,
        QStringLiteral("The controller fusers' IMU samples, optical fixes and shown poses to fuse-DATE-left.csv / "
                       "-right.csv, for the first 30 minutes of a session."));
    root->addWidget(ctrl);

    // ---- head
    auto* head = new pibridge::ui::Card(QStringLiteral("Head"));
    headShadow_ = toggleRow(
        head, QStringLiteral("Shadow tracker"), devkey::kHeadShadow,
        QStringLiteral("With Pimax's head engine, Basalt runs beside it on the same frames, logged only "
                       "(headtrack.log); the headset still follows Pimax's engine."));
    headTake_ = toggleRow(
        head, QStringLiteral("Save the shadow's take"), devkey::kHeadTake,
        QStringLiteral("The head shadow's inputs (camera frames and IMU) to head-shadow-DATE-take.bin / -imu.csv, "
                       "for the first 5 minutes, for replays (pibridge-headtrack-replay). Turns the shadow on."));
    root->addWidget(head);

    // ---- cameras
    auto* cams = new pibridge::ui::Card(QStringLiteral("Camera recording"));
    cams->body()->addWidget(pibridge::ui::dimLabel(QStringLiteral(
        "Records the tracking cameras of the running session (all four, with the controller-LED frames) to "
        "cams-DATE.pxcam, read from the session's camera broker. pibridge-cam and pibridge-ctrlbench replay it.")));
    camZlib_ = toggleRow(cams, QStringLiteral("Compress"), devkey::kCamZlib,
                         QStringLiteral("zlib level 1: smaller files for some CPU. Off: raw frames, about 100 MB a "
                                        "second at 50 Hz -- only for a fast disk."));
    disconnect(camZlib_, nullptr, this, nullptr);
    connect(camZlib_, &pibridge::ui::Toggle::toggled, this,
            [this](bool on) { save(devkey::kCamZlib, on ? QStringLiteral("1") : QStringLiteral("0")); });
    auto* camRow = new QHBoxLayout;
    camButton_ = pibridge::ui::toolButton(QStringLiteral("START RECORDING"));
    connect(camButton_, &QPushButton::clicked, this, &DeveloperPage::toggleCameras);
    camRow->addWidget(camButton_);
    camStatus_ = pibridge::ui::dimLabel(QString());
    camStatus_->setWordWrap(true);
    camRow->addWidget(camStatus_, 1);
    cams->body()->addLayout(camRow);
    root->addWidget(cams);

    // ---- files
    auto* filesCard = new pibridge::ui::Card(QStringLiteral("Latest files"));
    auto* filesBox = new QWidget;
    files_ = new QVBoxLayout(filesBox);
    files_->setContentsMargins(0, 0, 0, 0);
    files_->setSpacing(2);
    filesCard->body()->addWidget(filesBox);
    root->addWidget(filesCard);
    root->addStretch(1);

    timer_ = new QTimer(this);
    timer_->setInterval(1000);
    connect(timer_, &QTimer::timeout, this, &DeveloperPage::refresh);
    connect(&direct_, &IoSessionControl::changed, this, &DeveloperPage::refresh);
    load();
}

// a running camera recording goes on without the app (pibridge-cam was started detached): the headset dashboard's
// Developer page or this page after a restart stops it
DeveloperPage::~DeveloperPage() = default;

void DeveloperPage::showEvent(QShowEvent* e) {
    QWidget::showEvent(e);
    conf_.reload();
    load();
    timer_->start();
}

void DeveloperPage::hideEvent(QHideEvent* e) {
    QWidget::hideEvent(e);
    if (!findCamRecording()) {
        timer_->stop();
    }
}

QString DeveloperPage::dir() const { return loadDevOptions(conf_, defaultDevDir(dataHome())).dir; }

QString DeveloperPage::brokerSocket() const {
    // core/rec_setup.cpp: the session's camera broker
    return qEnvironmentVariable("XDG_RUNTIME_DIR") + QStringLiteral("/omarchyvr-cam-broker.sock");
}

void DeveloperPage::load() {
    loading_ = true;
    const DevOptions o = loadDevOptions(conf_, defaultDevDir(dataHome()));
    dir_->setText(o.dir);
    ctrlShadow_->setCheckedQuiet(o.ctrlShadow);
    ctrlDump_->setCheckedQuiet(o.ctrlDump);
    ctrlImuLog_->setCheckedQuiet(o.ctrlImuLog);
    headShadow_->setCheckedQuiet(o.headShadow || o.headTake);
    headTake_->setCheckedQuiet(o.headTake);
    camZlib_->setCheckedQuiet(o.camZlib > 0);
    loading_ = false;
    refresh();
}

void DeveloperPage::save(const char* key, const QString& value) {
    if (loading_) {
        return;
    }
    if (!conf_.set(key, value.toStdString())) {
        note_->setText(QStringLiteral("Could not write %1").arg(conf_.path()));
        return;
    }
    load();
}

void DeveloperPage::chooseDir() {
    const QString d = QFileDialog::getExistingDirectory(this, QStringLiteral("Diagnostics folder"), dir());
    if (!d.isEmpty()) {
        save(devkey::kDir, d);
    }
}

void DeveloperPage::toggleCameras() {
    // whoever started it (here or the headset dashboard): the running `pibridge-cam record` is the state
    if (const auto rec = findCamRecording()) {
        if (::kill(static_cast<pid_t>(rec->pid), SIGTERM) != 0) { // pibridge-cam flushes the file
            camStatus_->setText(QStringLiteral("Could not stop pibridge-cam (pid %1).").arg(rec->pid));
        } else {
            camStatus_->setText(QStringLiteral("Stopped: %1").arg(rec->file));
        }
        QTimer::singleShot(500, this, &DeveloperPage::refresh);
        return;
    }
    const QString tool = findTool(QStringLiteral("pibridge-cam"));
    if (tool.isEmpty()) {
        camStatus_->setText(QStringLiteral("pibridge-cam is not installed."));
        return;
    }
    if (!QFileInfo::exists(brokerSocket())) {
        camStatus_->setText(QStringLiteral("No camera broker: start a tracking session first (the recording reads "
                                           "the cameras through it)."));
        return;
    }
    const DevOptions o = loadDevOptions(conf_, defaultDevDir(dataHome()));
    if (!QDir().mkpath(o.dir)) {
        camStatus_->setText(QStringLiteral("Cannot create %1").arg(o.dir));
        return;
    }
    const QString file = QStringLiteral("%1/cams-%2.pxcam")
                             .arg(o.dir, QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss")));
    // detached, its output into a log beside the file: it outlives the app, and the dashboard can stop it
    QProcess p;
    p.setProgram(tool);
    p.setArguments(camRecordArgs(file, brokerSocket(), o.camZlib));
    p.setStandardOutputFile(file + QStringLiteral(".log"));
    p.setStandardErrorFile(file + QStringLiteral(".log"), QIODevice::Append);
    if (!p.startDetached()) {
        camStatus_->setText(QStringLiteral("Could not start pibridge-cam."));
        return;
    }
    timer_->start();
    QTimer::singleShot(300, this, &DeveloperPage::refresh);
}

void DeveloperPage::refresh() {
    const DevOptions o = loadDevOptions(conf_, defaultDevDir(dataHome()));
    note_->setText(direct_.active()
                       ? QStringLiteral("A session runs: the switches apply at the next start (the camera recording "
                                        "starts at once).")
                       : QStringLiteral("The switches apply at the next session start."));
    const QStorageInfo st(QFileInfo(o.dir).exists() ? o.dir : QFileInfo(o.dir).absolutePath());
    free_->setText(st.isValid() ? QStringLiteral("%1 free").arg(sizeText(st.bytesAvailable())) : QString());
    if (const auto rec = findCamRecording()) {
        const QFileInfo f(rec->file);
        const QDateTime born = f.birthTime().isValid() ? f.birthTime() : f.lastModified();
        const qint64 sec = std::max<qint64>(0, born.secsTo(QDateTime::currentDateTime()));
        camButton_->setText(QStringLiteral("STOP RECORDING"));
        camStatus_->setText(QStringLiteral("Recording %1:%2 -- %3, %4")
                                .arg(sec / 60)
                                .arg(sec % 60, 2, 10, QLatin1Char('0'))
                                .arg(f.fileName(), sizeText(f.size())));
    } else if (camButton_->text() != QLatin1String("START RECORDING")) {
        camButton_->setText(QStringLiteral("START RECORDING"));
    }
    // the newest files of the folder
    while (QLayoutItem* it = files_->takeAt(0)) {
        delete it->widget();
        delete it;
    }
    const QFileInfoList list =
        QDir(o.dir).entryInfoList(QDir::Files | QDir::NoDotAndDotDot, QDir::Time);
    if (list.isEmpty()) {
        files_->addWidget(pibridge::ui::dimLabel(QStringLiteral("(none yet)")));
    }
    for (qsizetype i = 0; i < list.size() && i < 10; i++) {
        const QFileInfo& f = list[i];
        files_->addWidget(pibridge::ui::dimLabel(
            QStringLiteral("%1   %2   %3")
                .arg(f.lastModified().toString(QStringLiteral("dd MMM HH:mm")), sizeText(f.size()), f.fileName())));
    }
}

} // namespace pibridge::app
