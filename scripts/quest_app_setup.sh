#!/usr/bin/env bash
# One-time Mac setup to build the native Quest teleop app (quest_app/).
# Accepts the Android SDK licenses (you are agreeing to them by running this),
# then installs the SDK pieces the build needs. Safe to re-run.
set -euo pipefail

export JAVA_HOME=/opt/homebrew/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home
SDK=/opt/homebrew/share/android-commandlinetools
command -v sdkmanager >/dev/null || { echo "missing: brew install --cask android-commandlinetools"; exit 1; }
[ -x "$JAVA_HOME/bin/java" ] || { echo "missing: brew install openjdk@17"; exit 1; }

# sdkmanager is deprecated and, as of cmdline-tools 15859902, installs nothing without saying so;
# the `android` CLI next to it does the work.
ANDROID="$SDK/cmdline-tools/latest/bin/android"
sdkmanager --sdk_root="$SDK" --licenses >/dev/null < <(yes)  # yes | ... trips pipefail on SIGPIPE
"$ANDROID" --no-metrics --sdk="$SDK" sdk install \
  "platforms;android-34" "build-tools;35.0.0" "ndk;27.3.13750724" "cmake;3.22.1"

echo
for d in platforms/android-34 build-tools/35.0.0 ndk/27.3.13750724 cmake/3.22.1; do
  [ -d "$SDK/$d" ] && echo "ok       $d" || { echo "MISSING  $d"; exit 1; }
done
