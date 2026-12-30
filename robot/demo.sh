#!/bin/sh
# Runs a pretend robot on this computer, to try the planner's "My robot" panel without a real one.
# Usage: robot/demo.sh <any 2026 GradleRIO robot project> [autos.json]   (only its Gradle files are copied)
# Then type localhost in the panel. Stop it with Ctrl+C.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="$(cd "${1:?Give the folder of a 2026 robot project}" && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
mkdir -p "$T/vendordeps"
cp -R "$SRC/build.gradle" "$SRC/settings.gradle" "$SRC/gradle" "$SRC/gradlew" "$SRC/.wpilib" "$T/"
cp "$SRC/vendordeps/WPILibNewCommands.json" "$T/vendordeps/"
node "$HERE/tools/export.mjs" "$T" ${2:+"$2"}
rm "$T/src/main/java/frc/robot/PlotActions.java" "$T/src/main/java/frc/robot/AutoFunctions.java" "$T/src/main/java/frc/robot/PlotSensors.java"
cp "$HERE/test/wpilib/DemoRobot.java" "$T/src/main/java/frc/robot/"
printf 'package frc.robot;\npublic final class Main { public static void main(String... a) { edu.wpi.first.wpilibj.RobotBase.startRobot(DemoRobot::new); } }\n' > "$T/src/main/java/frc/robot/Main.java"
sed -i.bak -e 's/includeDesktopSupport = false/includeDesktopSupport = true/' -e 's/^wpi\.sim\.add/\/\/ &/' "$T/build.gradle"
cd "$T" && ./gradlew simulateJavaRelease --offline --console=plain
