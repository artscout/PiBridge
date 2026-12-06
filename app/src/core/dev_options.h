// SPDX-License-Identifier: MIT
// The Developer page's switches (pages/developer.h): diagnostic dumps, shadow trackers and camera recordings, kept in
// pibridge.conf (dev_*) and turned into the same environment words the trackers read (PIBRIDGE_CTRL_SHADOW,
// PIBRIDGE_CTRL_DUMP, PIMAX_CTRL_IMU_LOG, PIBRIDGE_HEAD_SHADOW, PIBRIDGE_HEAD_SHADOW_TAKE...). resolveRecSetup puts
// them in RecSetup::extraEnv ahead of the hand-written rec_env, which still overrides them. Pure; tested.
#pragma once

#include <QString>
#include <QStringList>

#include <optional>

namespace pibridge::app {

class Conf;

namespace devkey {
inline constexpr char kDir[] = "dev_dir";                 // where the dumps and recordings go
inline constexpr char kCtrlShadow[] = "dev_ctrl_shadow";  // our controller tracker beside Pimax's LED engine
inline constexpr char kCtrlDump[] = "dev_ctrl_dump";      // pibridge-ctrltrack's inputs (pibridge-ctrlbench --dump)
inline constexpr char kCtrlImuLog[] = "dev_ctrl_imu_log"; // the controller fusers' IMU / fix / shown-pose logs
inline constexpr char kHeadShadow[] = "dev_head_shadow";  // Basalt beside Pimax's head engine, logged only
inline constexpr char kHeadTake[] = "dev_head_take";      // ... and its input take saved (head-shadow-*.bin)
inline constexpr char kHeadTakeSec[] = "dev_head_take_sec";
inline constexpr char kCamZlib[] = "dev_cam_zlib";        // the camera recording's zlib level (0 = raw)
} // namespace devkey

struct DevOptions {
    QString dir;
    bool ctrlShadow = false;
    bool ctrlDump = false;
    bool ctrlImuLog = false;
    bool headShadow = false;
    bool headTake = false;
    int headTakeSec = 300;
    int camZlib = 1;
    bool any() const { return ctrlShadow || ctrlDump || ctrlImuLog || headShadow || headTake; }
};

// `defaultDir`: when dev_dir is not set (~/.local/share/pibridge/diagnostics).
DevOptions loadDevOptions(const Conf& conf, const QString& defaultDir);
QString defaultDevDir(const QString& dataHome);
// The environment words for a session started at `stamp` (yyyyMMdd-HHmmss: the dump's and the logs' names).
QStringList devEnv(const DevOptions& o, const QString& stamp);
// The extra environment as written (rec_env): words split on spaces and commas ("A=1, B=2" was read as "A=1," and
// never matched), only KEY=value words kept.
QStringList splitEnvWords(const QString& text);
// The camera recording's command line: pibridge-cam record FILE --source broker:SOCKET --seconds LIMIT [--zlib L].
QStringList camRecordArgs(const QString& file, const QString& brokerSocket, int zlib);
// A running camera recording, whoever started it (this page or the headset dashboard, pibridge-home's Developer page):
// a `pibridge-cam record FILE ...` process under `procRoot`. A SIGTERM to it ends it (the file is flushed).
struct CamRecording {
    qint64 pid = 0;
    QString file;
};
std::optional<CamRecording> findCamRecording(const QString& procRoot = QStringLiteral("/proc"));

} // namespace pibridge::app
