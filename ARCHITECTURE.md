# Architecture

```
web/src/core/    Planning and simulation, no browser code
web/src/ui/      The screens
web/src/store.ts What is open, undo, and autosave in the browser
web/src/robot.ts Builds the robot files and writes them
web/src/nt.ts    Listens to the robot over NetworkTables. link.ts turns that into what the screens show
robot/library/   Java that gets copied into the robot project
robot/tools/     export.mjs does "Send to robot" from a terminal
```

## How an auto runs

1. `StealthyPlot.java` connects to WPILib and turns everything around for red.
2. `Runner` walks through the steps.
3. `Follower` runs one drive. It plans from the robot's real position, finds how far along the line it is, takes the speed
   for that spot, and steers back to the line. More than 0.6 m off, it plans again.
4. `SlipWatch` and `Forces` notice a robot that is stuck. `Follower` then plans a way around.
5. `Recorder` writes down what happened, and `RobotLink` sends it to the planner.

While disabled, `Rehearsal` runs every auto once so Java is warmed up.

