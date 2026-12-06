// SPDX-License-Identifier: MIT
#include "openxr_runtime.h"

#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <unistd.h>

namespace pibridge::app {

QString activeRuntimePath() {
    QString base = qEnvironmentVariable("XDG_CONFIG_HOME");
    if (base.isEmpty()) {
        base = QDir::homePath() + QStringLiteral("/.config");
    }
    return base + QStringLiteral("/openxr/1/active_runtime.json");
}

OpenXrRuntime activeRuntimeOf(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        return OpenXrRuntime::None;
    }
    const QJsonObject rt = QJsonDocument::fromJson(f.readAll()).object().value(QStringLiteral("runtime")).toObject();
    if (rt.isEmpty()) {
        return OpenXrRuntime::Other;
    }
    const QString name = rt.value(QStringLiteral("name")).toString();
    if (rt.value(QStringLiteral("VALVE_runtime_is_steamvr")).toBool() || name == QLatin1String("SteamVR")) {
        return OpenXrRuntime::SteamVr;
    }
    if (name.contains(QLatin1String("Monado"), Qt::CaseInsensitive) ||
        rt.value(QStringLiteral("library_path")).toString().contains(QLatin1String("openxr_monado"))) {
        return OpenXrRuntime::Monado;
    }
    return OpenXrRuntime::Other;
}

QString steamVrRuntimeJsonFor(const QString& steamVrStartup) {
    if (steamVrStartup.isEmpty()) {
        return {};
    }
    QDir d = QFileInfo(steamVrStartup).dir(); // <runtime>/bin
    d.cdUp();
    const QString p = d.absoluteFilePath(QStringLiteral("steamxr_linux64.json"));
    return QFileInfo::exists(p) ? p : QString();
}

std::expected<void, QString> setActiveRuntime(const QString& path, const QString& target) {
    if (target.isEmpty() || !QFileInfo::exists(target)) {
        return std::unexpected(QStringLiteral("The runtime file %1 does not exist.").arg(target));
    }
    const QFileInfo cur(path);
    QDir().mkpath(cur.absolutePath());
    if (cur.exists() && !cur.isSymLink()) {
        const QString backup = path + QStringLiteral(".pibridge-backup");
        if (!QFileInfo::exists(backup) && !QFile::copy(path, backup)) {
            return std::unexpected(QStringLiteral("Could not keep a copy of %1.").arg(path));
        }
    }
    const QByteArray tmp = QFile::encodeName(path + QStringLiteral(".pibridge-tmp"));
    ::unlink(tmp.constData());
    if (::symlink(QFile::encodeName(target).constData(), tmp.constData()) != 0) {
        return std::unexpected(QStringLiteral("Could not create the link: %1.").arg(QString::fromLocal8Bit(std::strerror(errno))));
    }
    if (::rename(tmp.constData(), QFile::encodeName(path).constData()) != 0) {
        const int e = errno;
        ::unlink(tmp.constData());
        return std::unexpected(QStringLiteral("Could not replace %1: %2.").arg(path, QString::fromLocal8Bit(std::strerror(e))));
    }
    return {};
}

namespace {

QString socketPathIn(const QString& runtimeDir) {
    return runtimeDir.isEmpty() ? QString() : QDir::cleanPath(runtimeDir) + QStringLiteral("/monado_comp_ipc");
}

} // namespace

QStringList steamContainerEnv(const QString& runtimeDir) {
    QStringList out{QLatin1String(kSteamOpenXrImportVar) + QStringLiteral("=1")};
    if (const QString sock = socketPathIn(runtimeDir); !sock.isEmpty()) {
        out << QLatin1String(kSteamFilesystemsVar) + QLatin1Char('=') + sock;
    }
    return out;
}

QString steamContainerEnvFile(const QString& configHome) {
    QString base = configHome;
    if (base.isEmpty()) {
        base = qEnvironmentVariable("XDG_CONFIG_HOME");
    }
    if (base.isEmpty()) {
        base = QDir::homePath() + QStringLiteral("/.config");
    }
    return base + QStringLiteral("/environment.d/60-pibridge-steam.conf");
}

std::expected<bool, QString> writeSteamContainerEnv(const QString& file, const QString& runtimeDir) {
    QByteArray text = QByteArrayLiteral("# Written by PiBridge: Steam's game container brings the active OpenXR runtime (Monado) in and sees\n"
                                        "# Monado's IPC socket, so Steam games start on Monado. Read at login (systemd environment.d).\n");
    for (const QString& kv : steamContainerEnv(runtimeDir)) {
        text += kv.toUtf8() + '\n';
    }
    if (QFile f(file); f.open(QIODevice::ReadOnly) && f.readAll() == text) {
        return false;
    }
    QDir().mkpath(QFileInfo(file).absolutePath());
    QSaveFile f(file);
    if (!f.open(QIODevice::WriteOnly)) {
        return std::unexpected(QStringLiteral("%1 cannot be written: %2").arg(file, f.errorString()));
    }
    f.write(text);
    if (!f.commit()) {
        return std::unexpected(QStringLiteral("%1 cannot be written: %2").arg(file, f.errorString()));
    }
    return true;
}

void exportSteamContainerEnv(const QString& runtimeDir) {
    qputenv(kSteamOpenXrImportVar, "1");
    const QString sock = socketPathIn(runtimeDir);
    if (sock.isEmpty()) {
        return;
    }
    const QString have = qEnvironmentVariable(kSteamFilesystemsVar);
    if (have.split(QLatin1Char(':'), Qt::SkipEmptyParts).contains(sock)) {
        return;
    }
    qputenv(kSteamFilesystemsVar, QFile::encodeName(have.isEmpty() ? sock : have + QLatin1Char(':') + sock));
}

std::optional<bool> steamContainerEnvOk(const QString& runtimeDir, const QString& procRoot) {
    const QString sock = socketPathIn(runtimeDir);
    QDirIterator it(procRoot, QDir::Dirs | QDir::NoDotAndDotDot);
    while (it.hasNext()) {
        const QString dir = it.next();
        bool isPid = false;
        it.fileName().toLongLong(&isPid);
        if (!isPid) {
            continue;
        }
        QFile comm(dir + QStringLiteral("/comm"));
        if (!comm.open(QIODevice::ReadOnly) || comm.readAll().trimmed() != QByteArrayLiteral("steam")) {
            continue;
        }
        QFile env(dir + QStringLiteral("/environ"));
        if (!env.open(QIODevice::ReadOnly)) {
            continue;
        }
        bool import = false;
        bool socket = sock.isEmpty();
        const QByteArray wantImport = QByteArray(kSteamOpenXrImportVar) + '=';
        const QByteArray wantFs = QByteArray(kSteamFilesystemsVar) + '=';
        for (const QByteArray& kv : env.readAll().split('\0')) {
            if (kv.startsWith(wantImport)) {
                import = kv.mid(wantImport.size()) == QByteArrayLiteral("1");
            } else if (kv.startsWith(wantFs)) {
                socket = socket || QString::fromLocal8Bit(kv.mid(wantFs.size())).split(QLatin1Char(':')).contains(sock);
            }
        }
        return import && socket;
    }
    return std::nullopt;
}

QString openXrRuntimeWord(OpenXrRuntime r) {
    switch (r) {
    case OpenXrRuntime::SteamVr: return QStringLiteral("SteamVR");
    case OpenXrRuntime::Monado: return QStringLiteral("Monado");
    case OpenXrRuntime::Other: return QStringLiteral("other");
    case OpenXrRuntime::None: break;
    }
    return QStringLiteral("none");
}

} // namespace pibridge::app
