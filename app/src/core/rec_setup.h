// SPDX-License-Identifier: MIT
// "Record tracking" (Development page): what a recording needs and whether it can start.
//
// A recording runs, in order, the camera broker (`pibridge-cam broker`), the controller tracker (`pibridge-ctrltrack live`)
// and `monado-service` with the Pimax driver's 6DoF settings plus PIMAX_SLAM_RECORD=<folder>, which makes Monado
// write a EuRoC dataset (cameras + IMU) into <folder>/euroc_<datetime>/mav0 (core/rec_session.h). This file finds the
// programs and files for that (pibridge.conf keys first, then the usual places), the headset's display connector (the
// DRM connector whose EDID names Pimax), the tracking camera (/dev/videoN of "PimaxSensor"), and turns the system's
// state into plain-words reasons why the RECORD TRACKING button is disabled.
//
// Every lookup takes its roots (home, /sys trees, the PATH search) from RecEnv, so the tests use fake trees.
#pragma once

#include "dev_options.h"
#include <QByteArray>
#include <QString>
#include <QStringList>
#include <functional>
#include <optional>
#include <vector>

#include "conf.h"
#include "vr_backend.h"
#include "inside_out.h"
#include "monado_build.h"

namespace pibridge::app {

// The pibridge.conf keys of the recording (docs/DEVELOPMENT.md).
namespace reckey {
inline constexpr char kMonado[] = "rec_monado_service";
inline constexpr char kCam[] = "rec_pimax_cam";
inline constexpr char kCtrl[] = "rec_pimax_ctrltrack";
inline constexpr char kHeadtrack[] = "rec_pibridge_headtrack";
inline constexpr char kBasalt[] = "rec_basalt_lib";
inline constexpr char kWinbridge[] = "rec_winbridge";        // winbridge.exe (the Pimax SLAM engine under Wine)
inline constexpr char kVitBridge[] = "rec_vit_winbridge";    // libpibridge_vit_winbridge.so (Monado's VIT library for it)
inline constexpr char kSlamConfig[] = "rec_slam_config";
inline constexpr char kLens[] = "rec_lens_conf";
// The lens profile the Pimax (Monado) driver renders through: "default" = crystal-chovr.conf (CHOVR's camera-calibrated
// default, FOV 98x88), "native" = crystal-pimax-native.conf (the Pimax geometry, eye axis set by a true rotation). Picks
// which shipped lens file is used; an explicit rec_lens_conf path still wins.
inline constexpr char kLensProfile[] = "lens_profile";
// The user's IPD in mm (the Dashboard's Quick settings). Monado gets it as OXR_DEBUG_IPD_MM (the eye separation it
// renders with; the driver clamps 50..80), CustomHeadsetOpenVR as its "ipd" setting. Unset = 63.
inline constexpr char kIpdMm[] = "ipd_mm";
inline constexpr double kIpdDefaultMm = 63.0;
inline constexpr char kCalib[] = "rec_cam_calib";
inline constexpr char kConnector[] = "rec_connector";
inline constexpr char kCamDevice[] = "rec_cam_device";
inline constexpr char kDir[] = "rec_dir";
inline constexpr char kSteps[] = "rec_steps";
inline constexpr char kEnv[] = "rec_env";
} // namespace reckey

// Where the lookups look. defaults() = the real system.
struct RecEnv {
    QString home;        // ~
    QString prefix;      // the install prefix (core/paths.h installPrefix()): engine/data looked up under it first
    QString configDir;   // $XDG_CONFIG_HOME/pibridge
    QString dataHome;    // $XDG_DATA_HOME (~/.local/share)
    QString stateHome;   // $XDG_STATE_HOME (~/.local/state)
    QString runtimeDir;  // $XDG_RUNTIME_DIR (/run/user/<uid>)
    QString stamp;       // the session's time in the diagnostic files' names (yyyyMMdd-HHmmss; "" = now)
    QString drmRoot = QStringLiteral("/sys/class/drm");
    QString v4lRoot = QStringLiteral("/sys/class/video4linux");
    QString usbRoot = QStringLiteral("/sys/bus/usb/devices");
    QString devRoot = QStringLiteral("/dev");
    QString vrpathFile;  // ~/.config/openvr/openvrpaths.vrpath (SteamVR's runtime dir; the SteamVR + Monado start)
    // A program in PATH ("" when not there).
    std::function<QString(const QString&)> which;
    // What the chosen monado-service is (core/monado_build.h) and its cap_sys_nice; empty = not looked at (tests).
    std::function<MonadoBuildInfo(const QString&)> buildInfo;
    std::function<CapState(const QString&)> caps;
    // pibridge-roommap (core/system.h findTool) and the room-map dir (core/roommap_link.h); empty = none (tests)
    std::function<QString(const QString&)> findTool;
    QString roommapDir;
    static RecEnv defaults();
};

// One program or file the recording uses.
struct RecPath {
    QString key;      // the pibridge.conf key
    QString label;    // "monado-service"
    QString path;     // resolved, "" when not found
    bool required = true;
    bool fromConf = false;   // the conf names it (then only that path counts)
    QString wanted;          // the conf's value when it names a missing file
};

struct RecSetup {
    RecPath monado, cam, ctrl, basalt, slamConfig, lens, calib;
    // The VR backend (core/vr_backend.h) and, for Monado, whether the head is the Lighthouse faceplate's (the tracking
    // mode Lighthouse): then monado-service runs alone (the pibridge_lh builder), no cameras, SLAM or winbridge.
    VrBackend backend = VrBackend::SteamVr;
    bool monadoLighthouse = false;
    // The original Crystal (P3B, 34a4:0012) is on USB: it tracks itself; pibridge-keepalived owns its HID and streams
    // its poses to /dev/shm/pibridge-crystal-pose. On the Monado backend monado-service runs alone for it too
    // (PIMAX_MODEL=crystal-og, PIMAX_NO_DEVICE=1): its own inside-out (the pibridge_og builder) or its Lighthouse
    // module (pibridge_lh, monadoLighthouse). crystalOgLighthouse: the mode it is asked for (crystal_tracking), or for
    // "keep" the one it runs (keepalived's crystal_lighthouse); lighthouseModule: its Lighthouse module (28de:2300)
    // is on USB (steamvr_lh finds the headset only when it is).
    bool crystalOg = false;
    bool monadoCrystalOg = false;
    // The Monado backend with PiBridge's own tracking (the Crystal Super / Dream Air, inside-out, io_headtrack on):
    // pibridge-headtrack holds the headset and tracks the head (and fuses the controllers of pibridge-ctrltrack) into
    // the pose shared memory, monado-service shows the picture posed by it (builder pibridge_og, PIMAX_NO_DEVICE=1),
    // as CustomHeadsetOpenVR does on the SteamVR backend. Off: Monado's own SLAM and fusers (the old path).
    bool monadoHeadtrack = false;
    // The eye height (room_eye_height_m, else from room_body_height_m; core/roommap_link.h): the Monado backend's
    // STAGE floor below the start head until a room is recognised (monado-service PIBRIDGE_LOCAL_ABOVE_STAGE_M).
    std::optional<double> eyeHeight;
    bool crystalOgLighthouse = true;
    bool lighthouseModule = false;
    QString lhStageFile;          // <runtime>/pibridge/monado/lh-stage (steamvr_lh LH_STAGE_FILE)
    QString lhStageSaved;         // <rooms>/monado/<room>/lh-stage: copied to lhStageFile at the start
    // The Monado backend's home in the headset: PiBridge World (world/, a Godot 4 project, docs/world.md) run by Godot,
    // unless vr_home=classic (pibridge-home). Both "" when not found: pibridge-home then.
    QString worldGodot;           // the exported <prefix>/lib/pibridge/pibridge-world (unless rec_godot=), else the Godot binary: rec_godot=, else ~/.local/share/pibridge/godot/Godot_v4*_linux.x86_64 (pibridge-get-godot), else PATH
    QString worldDir;             // the project Godot runs: <prefix>/share/pibridge/world, else the source tree's world/; "" for the exported world
    // The Pimax SLAM engine (io_slam_engine=pimax, docs/WINBRIDGE.md): the server, Monado's VIT library for it, Wine,
    // and the kit copied from Pimax Play ($XDG_DATA_HOME/pibridge/windata: dlls/ + slam/ with a device_calibration_*.xml).
    RecPath winbridge, vitBridge;
    // pibridge-headtrack (io_headtrack): the head tracking without Monado
    RecPath headtrack;
    QString wine;                 // wine in PATH; "" when not found
    QString winKit;               // the kit folder; "" when it lacks the engine, its vocabulary or a calibration
    bool winCtrlModels = false;   // the kit has the controllers' LED models (slam/H1/*/controller_params.json)
    QString connector;            // "DP-6"; "" when not found
    bool connectorFromConf = false;
    QString camDevice;            // "/dev/video0"; "" when not found
    bool camDeviceFromConf = false;
    QString recordingsDir;        // rec_dir, else $XDG_DATA_HOME/pibridge/recordings
    QString stepsFile;            // rec_steps (a protocol JSON), "" = the built-in protocol
    QString brokerSocket;         // $XDG_RUNTIME_DIR/omarchyvr-cam-broker.sock (the driver's default broker socket)
    QStringList extraEnv;         // the Developer page's words, then rec_env: KEY=value words added to the environment
    DevOptions dev;               // the Developer page's switches (core/dev_options.h)
    bool headsetPresent = false;  // a Pimax USB device (vendor 34a4) other than the camera
    IoSettings io;                // the inside-out settings (core/inside_out.h): the Pimax driver's environment
    QString roommap;              // pibridge-roommap (tools/roommap; "" when not found): the room map at the start
    QString roomName;             // io_room, default "home" (core/roommap_link.h)
    bool roomSaved = false;       // that room has a saved map: the session starts pibridge-roommap auto
    int refreshHz = 90;           // refresh_hz (PIMAX_FPS)
    double renderMultiplier = 1.0; // the Performance page's render resolution (core/chovr.h chovrRenderMultiplier)
    int camFps = 60;              // io_cam_fps (broker --fps): 50 or 60; the firmware halves it per type, so 60 -> 30 Hz
                                  // controller-LED optics (and 30 Hz tracking), 50 -> 25 Hz
    double ipdMm = reckey::kIpdDefaultMm; // ipd_mm (OXR_DEBUG_IPD_MM)
    // Eye tracking (eye_tracking in pibridge.conf, the dashboard's Quick-settings toggle). In an inside-out session the
    // Pimax driver owns the eye chip directly (PIMAX_EYE=1): pibridge-eyed releases it for the duration (the inside-out
    // pause marker, common/pibridge_pause.h), so there is no USB contention.
    bool eyeTracking = false;
    QString eyeCalib;             // the per-eye calibration file (PIMAX_EYE_CALIBRATION), $XDG_CONFIG_HOME/pibridge/eye-calibration.toml
    QString sessionSlamConfig;    // PiBridge's generated Basalt config, set at the start ("" = slamConfig as it is)
    int sessionSlamCams = 0;      // cameras in that config's calibration (0 = not made or not known)
    QString slamTool;             // pibridge-slam (tools/slam; "" when not found): the four-camera calibration
    QString sessionsDir;          // the logs of inside-out sessions: $XDG_STATE_HOME/pibridge/inside-out
    MonadoBuildInfo build;        // what the monado-service is (markers, Rust or C++); unchecked = not looked at
    std::optional<CapState> caps; // its cap_sys_nice (nullopt = not looked at)
    QString steamVrStartup;       // <SteamVR runtime>/bin/vrstartup.sh ("" when SteamVR is not found)
    QString steamVrDriverDir;     // <the Monado build>/steamvr-monado ("" when the build has none)
    QString steamVrPreload;       // its bin/linux64/pimax_rttime_preload.so ("" when missing)
    QString driverEnvFile;        // $XDG_CONFIG_HOME/pibridge/steamvr-driver.env (PIMAX_STEAMVR_ENV_FILE)
    QStringList steamVrExtraEnv;  // added to SteamVR's launch environment (PATH with PiBridge's shims), set at the start

    std::vector<const RecPath*> paths() const {
        return {&monado, &cam, &ctrl, &basalt, &slamConfig, &lens, &calib, &winbridge, &vitBridge};
    }
};

// Resolves every item (see docs/DEVELOPMENT.md for the lookup order).
/// lens_profile: true for CHOVR's profile ("chovr", or the legacy "default"); anything else, unset included, is
/// PiBridge's Crystal Super profile ("native").
bool isChovrLensProfile(const QString& value);
RecSetup resolveRecSetup(const Conf& conf, const RecEnv& env);
// A made-up setup for the fake mode and screenshots (nothing looked up).
RecSetup fakeRecSetup(const QString& recordingsDir);

// ---------------------------------------------------------------- detection

// The 3-letter PNP manufacturer id of an EDID ("PVR" for Pimax); "" when the block is too short.
QString edidVendor(const QByteArray& edid);
// The monitor name descriptor (tag 0xFC) of an EDID, trimmed; "".
QString edidName(const QByteArray& edid);
// The connector name ("DP-6") under drmRoot whose EDID's monitor name says Pimax (or vendor PVR / VRT); a connected one
// wins. "" when none.
QString pimaxConnector(const QString& drmRoot);
// /dev/videoN of the first "PimaxSensor" video node with index 0; "" when none.
QString pimaxCameraDevice(const QString& v4lRoot, const QString& devRoot);
// A USB device with idVendor 34a4 other than the camera (idProduct 0014).
bool pimaxHeadsetPresent(const QString& usbRoot);
/// A USB device vendor:product (lower-case hex, "34a4" "0012") is under usbRoot.
bool usbDevicePresent(const QString& usbRoot, const QString& vendor, const QString& product);

// ---------------------------------------------------------------- can it start?

// The running processes that matter (read from /proc in the app, made up in the tests).
struct RecSystem {
    bool vrserver = false;   // SteamVR
    bool monado = false;     // another monado-service
    bool camBroker = false;  // a pibridge-cam (another broker holds the camera)
    bool ctrltrack = false;  // a pibridge-ctrltrack
    bool winbridge = false;  // a winbridge.exe (holds the port the session's would need)
    bool steamClient = true; // Steam's client runs (SteamVR + Monado needs it before SteamVR starts)
};
RecSystem readRecSystem(const QString& procRoot = QStringLiteral("/proc"));

struct RecReadiness {
    QStringList blocking;  // why it cannot start, in plain words (empty = it can)
    QStringList warnings;  // what is missing but not needed
    bool ready() const { return blocking.isEmpty(); }
};
// What the setup is checked for: a start of monado-service (Record tracking, Monado directly) or of SteamVR with
// driver_monado (no display connector needed: SteamVR's compositor picks the display; vrserver is checked by the
// caller with its own words; the realtime capability of monado-service does not matter).
enum class RecUse { Monado, SteamVr };
RecReadiness recReadiness(const RecSetup& s, const RecSystem& sys, RecUse use = RecUse::Monado);

} // namespace pibridge::app
