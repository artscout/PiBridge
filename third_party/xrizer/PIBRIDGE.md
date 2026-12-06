# xrizer in PiBridge

xrizer (OpenVR on OpenXR, https://github.com/Supreeeme/xrizer, GPL-3.0-or-later, LICENSE), upstream commit
a6c27cc4dc614f9d60c0745f47fa4ead4cf2f64b (v0.6-8), unchanged. The Monado backend's OpenVR client: a Steam game with
the SteamVR API loads it as vrclient.so and runs on Monado through OpenXR (docs/app.md).

Built by the top CMakeLists.txt (`PIBRIDGE_BUILD_XRIZER`, on when cargo is found): `cargo build --release
--no-default-features --features monado,static-openxr` with XRIZER_VERSION set (no git checkout here). static-openxr
puts the OpenXR loader inside: native Linux games in older Steam runtimes have no libopenxr_loader.so.1. Installed as
<prefix>/share/pibridge/xrizer/bin/linux64/vrclient.so. Its crates come from crates.io at build time.

A separate program under its own licence: no PiBridge code links it or is linked into it (the games load it; the app
only copies the file and names its folder in openvrpaths.vrpath). Its full source is this folder.

To update: copy a newer upstream tree over this one (without .git and target) and change the commit above and
PIBRIDGE_XRIZER_VERSION in CMakeLists.txt.
