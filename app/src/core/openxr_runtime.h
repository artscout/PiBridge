// SPDX-License-Identifier: MIT
// The system's active OpenXR runtime (follows the Dashboard's VR backend choice): $XDG_CONFIG_HOME/openxr/1/active_runtime.json
// (default ~/.config/openxr/1/active_runtime.json), which the OpenXR loader of every app reads (unless the app has its
// own XR_RUNTIME_JSON). SteamVR installs it as a symlink to <SteamVR>/steamxr_linux64.json; PiBridge points it at
// SteamVR's file or at the Monado build's openxr_monado-dev.json, always as a symlink swapped in atomically. A regular
// file there that is neither (set by another tool) is kept once as active_runtime.json.pibridge-backup.
#pragma once

#include <QString>
#include <expected>
#include <optional>

namespace pibridge::app {

enum class OpenXrRuntime { None, SteamVr, Monado, Other };

// $XDG_CONFIG_HOME/openxr/1/active_runtime.json
QString activeRuntimePath();
// What `path` points to: its runtime JSON's "name" / VALVE_runtime_is_steamvr / library_path (None: no file).
OpenXrRuntime activeRuntimeOf(const QString& path);
// <SteamVR runtime>/steamxr_linux64.json for <SteamVR runtime>/bin/vrstartup.sh ("" when it is not there).
QString steamVrRuntimeJsonFor(const QString& steamVrStartup);
// Point `path` at `target` (a runtime JSON): a new symlink renamed over it. A regular file there that is not a
// runtime we know is kept once as <path>.pibridge-backup. Error: plain words.
std::expected<void, QString> setActiveRuntime(const QString& path, const QString& target);
QString openXrRuntimeWord(OpenXrRuntime r); // "SteamVR" / "Monado" / "other" / "none"

// Steam games run in the Steam Linux Runtime container (pressure-vessel), which sees the home folder but neither /usr
// nor $XDG_RUNTIME_DIR (only a few sockets of it: pulse, pipewire, wayland, dbus). Two variables in Steam's environment
// make a game reach Monado there (measured 2026-12-05 on SteamLinuxRuntime_4; Envision does the same):
//   PRESSURE_VESSEL_IMPORT_OPENXR_1_RUNTIMES=1          the active OpenXR runtime's library comes into the container
//                                                       (needed for a Monado under /usr; a build under the home folder
//                                                       is seen anyway)
//   PRESSURE_VESSEL_FILESYSTEMS_RW=<runtime>/monado_comp_ipc   Monado's IPC socket is shared in: without it the
//                                                       runtime loads but cannot connect (XR_ERROR_RUNTIME_UNAVAILABLE,
//                                                       Beat Saber's "OpenXR runtime not found")
// A game started by Steam gets Steam's environment, never PiBridge's. PiBridge sets both in its own environment (a
// Steam it starts inherits them), writes them for the login session into $XDG_CONFIG_HOME/environment.d/
// 60-pibridge-steam.conf (systemd's environment generator; from the next login), and offers Restart Steam when the
// running Steam lacks them.
inline constexpr char kSteamOpenXrImportVar[] = "PRESSURE_VESSEL_IMPORT_OPENXR_1_RUNTIMES";
inline constexpr char kSteamFilesystemsVar[] = "PRESSURE_VESSEL_FILESYSTEMS_RW";
// The two as KEY=value for `runtimeDir` ($XDG_RUNTIME_DIR; "" = only the import).
QStringList steamContainerEnv(const QString& runtimeDir);
QString steamContainerEnvFile(const QString& configHome = {});
// Writes the file (unchanged when it already says so). True when written.
std::expected<bool, QString> writeSteamContainerEnv(const QString& file, const QString& runtimeDir);
// Puts both into this process's environment (the socket path appended to a PRESSURE_VESSEL_FILESYSTEMS_RW the user
// already has, once).
void exportSteamContainerEnv(const QString& runtimeDir);
// The running Steam client has both (/proc/<pid>/environ of a process named steam; the socket path somewhere in its
// PRESSURE_VESSEL_FILESYSTEMS_RW). nullopt = no Steam running or not readable.
std::optional<bool> steamContainerEnvOk(const QString& runtimeDir, const QString& procRoot = QStringLiteral("/proc"));

} // namespace pibridge::app
