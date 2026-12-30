#!/bin/sh
# Runs an exported auto inside the WPILib 2026 simulator, on both alliances.
# Usage: robot/test-wpilib.sh <any 2026 GradleRIO robot project>   (only its Gradle files are copied)
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="$(cd "${1:?Give the folder of a 2026 robot project}" && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
mkdir -p "$T/vendordeps" "$T/src/test/java/stealthyplot"
cp -R "$SRC/build.gradle" "$SRC/settings.gradle" "$SRC/gradle" "$SRC/gradlew" "$SRC/.wpilib" "$T/"
cp "$SRC/vendordeps/WPILibNewCommands.json" "$T/vendordeps/"
node "$HERE/tools/export.mjs" "$T"
rm "$T/src/main/java/frc/robot/PlotActions.java" "$T/src/main/java/frc/robot/AutoFunctions.java" "$T/src/main/java/frc/robot/PlotSensors.java"
# PlotCameras.java stays: without PhotonVision it needs nothing but WPILib.
printf 'package frc.robot;\nimport edu.wpi.first.wpilibj.*;\npublic final class Main { public static void main(String... a) { RobotBase.startRobot(() -> new TimedRobot() {}); } }\n' > "$T/src/main/java/frc/robot/Main.java"
cp "$HERE/test/wpilib/AdapterTest.java" "$T/src/test/java/stealthyplot/"
sed -i.bak 's/includeDesktopSupport = false/includeDesktopSupport = true/' "$T/build.gradle"
printf '\ntest { testLogging { events "passed","failed"; showStandardStreams = true; exceptionFormat "full" } }\n' >> "$T/build.gradle"
cd "$T" && ./gradlew test --offline --console=plain
