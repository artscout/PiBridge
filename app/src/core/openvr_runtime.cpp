// SPDX-License-Identifier: MIT
#include "openvr_runtime.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>

namespace pibridge::app {

namespace {

constexpr char kVrclient[] = "/bin/linux64/vrclient.so";
constexpr char kVersion[] = "/bin/version.txt";
constexpr char kMarker[] = "/pibridge-st-openvr"; // written by stageMonadoOpenVr

QString clean(const QString& p) {
    return QDir::cleanPath(p);
}

std::expected<QJsonObject, QString> readVrpath(const QString& file, bool* exists) {
    QFile f(file);
    *exists = f.exists();
    if (!*exists) {
        return QJsonObject{};
    }
    if (!f.open(QIODevice::ReadOnly)) {
        return std::unexpected(QStringLiteral("%1 cannot be read: %2").arg(file, f.errorString()));
    }
    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &err);
    if (!doc.isObject()) {
        return std::unexpected(QStringLiteral("%1 is not a JSON object%2")
                                   .arg(file, err.error == QJsonParseError::NoError ? QString()
                                                                                    : QStringLiteral(" (%1)").arg(err.errorString())));
    }
    return doc.object();
}

std::expected<void, QString> writeVrpath(const QString& file, const QJsonObject& o) {
    QDir().mkpath(QFileInfo(file).absolutePath());
    QSaveFile f(file);
    if (!f.open(QIODevice::WriteOnly)) {
        return std::unexpected(QStringLiteral("%1 cannot be written: %2").arg(file, f.errorString()));
    }
    f.write(QJsonDocument(o).toJson(QJsonDocument::Indented));
    if (!f.commit()) {
        return std::unexpected(QStringLiteral("%1 cannot be written: %2").arg(file, f.errorString()));
    }
    return {};
}

QStringList runtimesOf(const QJsonObject& o) {
    QStringList out;
    for (const QJsonValue& v : o.value(QStringLiteral("runtime")).toArray()) {
        if (v.isString() && !v.toString().isEmpty()) {
            out << clean(v.toString());
        }
    }
    return out;
}

QJsonArray toArray(const QStringList& l) {
    QJsonArray a;
    for (const QString& s : l) {
        a.append(s);
    }
    return a;
}

// Copy `src` over `dst` unless `dst` has the same size and modification time already.
std::expected<bool, QString> copyIfChanged(const QString& src, const QString& dst) {
    const QFileInfo s(src);
    if (!s.isFile()) {
        return std::unexpected(QStringLiteral("%1 is missing").arg(src));
    }
    const QFileInfo d(dst);
    if (d.isFile() && d.size() == s.size() && d.lastModified() == s.lastModified()) {
        return false;
    }
    QDir().mkpath(d.absolutePath());
    const QString tmp = dst + QStringLiteral(".pibridge-tmp");
    QFile::remove(tmp);
    if (!QFile::copy(src, tmp)) {
        return std::unexpected(QStringLiteral("%1 cannot be copied to %2").arg(src, dst));
    }
    QFile t(tmp);
    t.setFileTime(s.lastModified(), QFileDevice::FileModificationTime);
    t.setPermissions(QFile::ReadOwner | QFile::WriteOwner | QFile::ExeOwner | QFile::ReadGroup | QFile::ExeGroup |
                     QFile::ReadOther | QFile::ExeOther);
    QFile::remove(dst);
    if (!QFile::rename(tmp, dst)) {
        QFile::remove(tmp);
        return std::unexpected(QStringLiteral("%1 cannot be replaced").arg(dst));
    }
    return true;
}

} // namespace

OpenVrKind openVrKindOf(const QString& dir) {
    if (dir.isEmpty()) {
        return OpenVrKind::None;
    }
    if (QFileInfo(dir + QStringLiteral("/bin/vrstartup.sh")).isFile()) {
        return OpenVrKind::SteamVr;
    }
    if (!QFileInfo(dir + QLatin1String(kVrclient)).isFile()) {
        return OpenVrKind::None;
    }
    if (QFileInfo::exists(dir + QLatin1String(kMarker)) || QFileInfo(dir).fileName() == QLatin1String("st-openvr")) {
        return OpenVrKind::Monado;
    }
    return OpenVrKind::Other;
}

QString openVrKindWord(OpenVrKind k) {
    switch (k) {
    case OpenVrKind::SteamVr: return QStringLiteral("SteamVR");
    case OpenVrKind::Monado: return QStringLiteral("Monado");
    case OpenVrKind::Other: return QStringLiteral("other");
    case OpenVrKind::None: break;
    }
    return QStringLiteral("none");
}

QString monadoOpenVrDirFor(const QString& monadoService) {
    if (monadoService.isEmpty()) {
        return {};
    }
    // by name, not QDir::cdUp(): the folders of a build tree need not all exist
    QString d = QFileInfo(monadoService).absolutePath();
    for (int i = 0; i <= 4; i++) {
        const QString c = d + QStringLiteral("/st-openvr");
        if (QFileInfo(c + QLatin1String(kVrclient)).isFile()) {
            return c;
        }
        const QString parent = QFileInfo(d).path();
        if (parent == d) {
            break;
        }
        d = parent;
    }
    const QDir bin = QFileInfo(monadoService).absoluteDir();
    if (bin.dirName() == QLatin1String("bin")) {
        QDir p = bin;
        if (p.cdUp()) {
            const QString c = p.absolutePath() + QStringLiteral("/share/st-openvr");
            if (QFileInfo(c + QLatin1String(kVrclient)).isFile()) {
                return c;
            }
        }
    }
    return {};
}

namespace {
QString dataHomeOr(const QString& dataHome) {
    QString base = dataHome;
    if (base.isEmpty()) {
        base = qEnvironmentVariable("XDG_DATA_HOME");
    }
    if (base.isEmpty()) {
        base = QDir::homePath() + QStringLiteral("/.local/share");
    }
    return base;
}
} // namespace

QString xrizerDirFor(const QString& appDir, const QString& dataHome) {
    QStringList c{dataHomeOr(dataHome) + QStringLiteral("/pibridge/xrizer")};
    if (!appDir.isEmpty()) {
        c << clean(appDir + QStringLiteral("/../share/pibridge/xrizer"));
    }
    for (const QString& d : c) {
        if (QFileInfo(d + QLatin1String(kVrclient)).isFile()) {
            return d;
        }
    }
    return {};
}

QString sessionOpenVrDirFor(const QString& monadoService, const QString& choice, const QString& appDir,
                            const QString& dataHome) {
    if (choice != QLatin1String("monado")) {
        if (QString x = xrizerDirFor(appDir, dataHome); !x.isEmpty()) {
            return x;
        }
    }
    return monadoOpenVrDirFor(monadoService);
}

QString openVrStageDir(const QString& dataHome) {
    QString base = dataHome;
    if (base.isEmpty()) {
        base = qEnvironmentVariable("XDG_DATA_HOME");
    }
    if (base.isEmpty()) {
        base = QDir::homePath() + QStringLiteral("/.local/share");
    }
    return base + QStringLiteral("/pibridge/st-openvr");
}

std::expected<QString, QString> stageMonadoOpenVr(const QString& srcDir, const QString& stageDir) {
    if (openVrKindOf(srcDir) == OpenVrKind::None) {
        return std::unexpected(QStringLiteral("%1 has no bin/linux64/vrclient.so").arg(srcDir));
    }
    const QString stage = clean(stageDir);
    if (auto c = copyIfChanged(srcDir + QLatin1String(kVrclient), stage + QLatin1String(kVrclient)); !c) {
        return std::unexpected(c.error());
    }
    if (QFileInfo(srcDir + QLatin1String(kVersion)).isFile()) {
        if (auto c = copyIfChanged(srcDir + QLatin1String(kVersion), stage + QLatin1String(kVersion)); !c) {
            return std::unexpected(c.error());
        }
    }
    QFile m(stage + QLatin1String(kMarker));
    if (!m.exists()) {
        if (!m.open(QIODevice::WriteOnly)) {
            return std::unexpected(QStringLiteral("%1 cannot be written").arg(m.fileName()));
        }
        m.write("The Monado session's OpenVR client (xrizer or st-openvr), copied here by PiBridge for the Steam Linux "
                "Runtime container.\n");
        m.write(QFile::encodeName(srcDir) + "\n");
    }
    return stage;
}

QStringList openVrRuntimes(const QString& vrpathFile) {
    bool exists = false;
    const auto o = readVrpath(vrpathFile, &exists);
    return o ? runtimesOf(*o) : QStringList{};
}

std::expected<void, QString> setOpenVrRuntime(const QString& vrpathFile, const QString& dir) {
    bool exists = false;
    auto o = readVrpath(vrpathFile, &exists);
    if (!o) {
        return std::unexpected(o.error());
    }
    const QString d = clean(dir);
    QStringList rt = runtimesOf(*o);
    rt.removeAll(d);
    rt.prepend(d);
    if (!exists) {
        (*o)[QStringLiteral("jsonid")] = QStringLiteral("vrpathreg");
        (*o)[QStringLiteral("version")] = 1;
    }
    (*o)[QStringLiteral("runtime")] = toArray(rt);
    return writeVrpath(vrpathFile, *o);
}

std::expected<void, QString> dropOpenVrRuntime(const QString& vrpathFile, const QString& dir, const QString& fallback) {
    bool exists = false;
    auto o = readVrpath(vrpathFile, &exists);
    if (!o) {
        return std::unexpected(o.error());
    }
    if (!exists) {
        return {};
    }
    QStringList rt = runtimesOf(*o);
    if (rt.removeAll(clean(dir)) == 0) {
        return {};
    }
    if (rt.isEmpty() && !fallback.isEmpty()) {
        rt << clean(fallback);
    }
    (*o)[QStringLiteral("runtime")] = toArray(rt);
    return writeVrpath(vrpathFile, *o);
}

} // namespace pibridge::app
