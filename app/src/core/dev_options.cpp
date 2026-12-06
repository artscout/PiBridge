// SPDX-License-Identifier: MIT
#include "dev_options.h"

#include "conf.h"

#include <QDir>
#include <QFile>
#include <QRegularExpression>

#include <algorithm>

namespace pibridge::app {

QString defaultDevDir(const QString& dataHome) { return dataHome + QStringLiteral("/pibridge/diagnostics"); }

DevOptions loadDevOptions(const Conf& conf, const QString& defaultDir) {
    DevOptions o;
    const QString d = conf.value(devkey::kDir, QString()).trimmed();
    o.dir = d.isEmpty() ? defaultDir : d;
    while (o.dir.size() > 1 && o.dir.endsWith(QLatin1Char('/'))) {
        o.dir.chop(1);
    }
    o.ctrlShadow = conf.flag(devkey::kCtrlShadow, false);
    o.ctrlDump = conf.flag(devkey::kCtrlDump, false);
    o.ctrlImuLog = conf.flag(devkey::kCtrlImuLog, false);
    o.headShadow = conf.flag(devkey::kHeadShadow, false);
    o.headTake = conf.flag(devkey::kHeadTake, false);
    bool ok = false;
    const int sec = conf.value(devkey::kHeadTakeSec, QStringLiteral("300")).trimmed().toInt(&ok);
    o.headTakeSec = ok ? std::clamp(sec, 10, 3600) : 300;
    const int z = conf.value(devkey::kCamZlib, QStringLiteral("1")).trimmed().toInt(&ok);
    o.camZlib = ok ? std::clamp(z, 0, 9) : 1;
    return o;
}

QStringList devEnv(const DevOptions& o, const QString& stamp) {
    QStringList e;
    if (o.ctrlShadow) {
        e << QStringLiteral("PIBRIDGE_CTRL_SHADOW=1");
    }
    if (o.ctrlDump) {
        e << QStringLiteral("PIBRIDGE_CTRL_DUMP=%1/ctrl-%2.dump").arg(o.dir, stamp);
    }
    if (o.ctrlImuLog) {
        e << QStringLiteral("PIMAX_CTRL_IMU_LOG=%1/fuse-%2").arg(o.dir, stamp) << QStringLiteral("PIMAX_CTRL_IMU_LOG_MIN=30");
    }
    // the take needs the shadow (pibridge-headtrack saves it from the shadow's inputs)
    if (o.headShadow || o.headTake) {
        e << QStringLiteral("PIBRIDGE_HEAD_SHADOW=1");
    }
    if (o.headTake) {
        e << QStringLiteral("PIBRIDGE_HEAD_SHADOW_TAKE=") + o.dir << QStringLiteral("PIBRIDGE_HEAD_SHADOW_TAKE_ZLIB=1")
          << QStringLiteral("PIBRIDGE_HEAD_SHADOW_TAKE_SEC=%1").arg(o.headTakeSec);
    }
    return e;
}

QStringList splitEnvWords(const QString& text) {
    static const QRegularExpression sep(QStringLiteral("[\\s,]+"));
    QStringList out;
    for (const QString& w : text.split(sep, Qt::SkipEmptyParts)) {
        if (w.indexOf(QLatin1Char('=')) > 0) {
            out << w;
        }
    }
    return out;
}

QStringList camRecordArgs(const QString& file, const QString& brokerSocket, int zlib) {
    // an hour at most: the Stop button (SIGTERM, the file is flushed) ends it before that
    QStringList a{QStringLiteral("record"), file, QStringLiteral("--source"), QStringLiteral("broker:") + brokerSocket,
                  QStringLiteral("--seconds"), QStringLiteral("3600")};
    if (zlib > 0) {
        a << QStringLiteral("--zlib") << QString::number(std::clamp(zlib, 1, 9));
    }
    return a;
}

std::optional<CamRecording> findCamRecording(const QString& procRoot) {
    const QDir root(procRoot);
    for (const QString& pid : root.entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
        bool ok = false;
        const qint64 n = pid.toLongLong(&ok);
        if (!ok) {
            continue;
        }
        QFile f(root.filePath(pid + QStringLiteral("/cmdline")));
        if (!f.open(QIODevice::ReadOnly)) {
            continue;
        }
        const QList<QByteArray> a = f.readAll().split('\0');
        if (a.size() >= 3 && a[1] == "record" && !a[2].isEmpty() &&
            (a[0] == "pibridge-cam" || a[0].endsWith("/pibridge-cam"))) {
            return CamRecording{n, QString::fromUtf8(a[2])};
        }
    }
    return std::nullopt;
}

} // namespace pibridge::app
