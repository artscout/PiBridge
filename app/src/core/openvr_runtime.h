// SPDX-License-Identifier: MIT
// The OpenVR runtime of ~/.config/openvr/openvrpaths.vrpath: what a Steam game (OpenVR, Proton or native) loads as
// vrclient.so. runtime[0] is normally SteamVR's folder. Monado builds its own OpenVR state tracker (st/openvr, upstream
// 2026): <build>/st-openvr or <prefix>/share/st-openvr with bin/linux64/vrclient.so, an OpenVR client on Monado's IPC.
// While "Monado directly" runs, PiBridge puts that folder first, so Steam games start on Monado without SteamVR (as
// xrizer / OpenComposite would), and puts SteamVR's back when the session ends.
// The Steam Linux Runtime container sees the home folder but not /usr or a build tree elsewhere, so the files are
// copied to ~/.local/share/pibridge/st-openvr first (refreshed when the source changed).
#pragma once

#include <QString>
#include <QStringList>
#include <expected>

namespace pibridge::app {

enum class OpenVrKind { None, SteamVr, Monado, Other };

// What `dir` is: SteamVR (bin/vrstartup.sh), Monado's st-openvr (bin/linux64/vrclient.so and our marker or an
// "st-openvr" folder name), another OpenVR runtime (vrclient.so only), or nothing.
OpenVrKind openVrKindOf(const QString& dir);
QString openVrKindWord(OpenVrKind k); // "SteamVR" / "Monado" / "other" / "none"

// Monado's st-openvr folder for this monado-service: <build>/st-openvr (the folder of monado-service or up to four
// above it) or <prefix>/share/st-openvr; "" when the build has none.
QString monadoOpenVrDirFor(const QString& monadoService);

// xrizer (OpenVR on OpenXR, github.com/Supreeeme/xrizer): its runtime folder (bin/linux64/vrclient.so) at
// <dataHome>/pibridge/xrizer (~/.local/share, XDG_DATA_HOME honoured) or <appDir>/../share/pibridge/xrizer; "" when
// neither has it.
QString xrizerDirFor(const QString& appDir, const QString& dataHome = {});
// The OpenVR client a Monado session puts first in openvrpaths.vrpath (conf key `openvr_client`): "xrizer" (the
// default) takes xrizer when it is there, else Monado's st-openvr; "monado" takes st-openvr only. "" when neither.
// Monado's st-openvr (2026) knows the head only: no controllers, no input, CanRenderScene false, so a game stood
// still after its first frames; xrizer runs them through Monado's OpenXR as any OpenXR game.
QString sessionOpenVrDirFor(const QString& monadoService, const QString& choice, const QString& appDir,
                            const QString& dataHome = {});

// ~/.local/share/pibridge/st-openvr (XDG_DATA_HOME honoured; `dataHome` for tests). The staged client, whichever it
// is (the Steam Linux Runtime container sees the home folder only).
QString openVrStageDir(const QString& dataHome = {});
// Copy bin/linux64/vrclient.so and bin/version.txt of `srcDir` into `stageDir` unless they are there already with the
// same size and time, and write the marker file. The stage dir, or the error in plain words.
std::expected<QString, QString> stageMonadoOpenVr(const QString& srcDir, const QString& stageDir);

// The "runtime" list of the vrpath file (cleaned paths; empty when the file is missing or broken).
QStringList openVrRuntimes(const QString& vrpathFile);
// Put `dir` first in "runtime" (the others kept after it, `dir` not twice); every other key stays. A missing file is
// created with just that list. Written atomically.
std::expected<void, QString> setOpenVrRuntime(const QString& vrpathFile, const QString& dir);
// Take `dir` out of "runtime" (nothing to do when it is not there). When the list would be empty and
// `fallback` is given, it becomes [fallback].
std::expected<void, QString> dropOpenVrRuntime(const QString& vrpathFile, const QString& dir, const QString& fallback = {});

} // namespace pibridge::app
