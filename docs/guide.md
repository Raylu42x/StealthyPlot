# Guide

## Measure your robot first

If the planner thinks your robot stops harder or reacts faster than it does, it will overshoot. Four short tests fix that.

| Test | Clear square* | Start |
|---|---|---|
| 1. Reaction delay | 1.6 m | In the middle |
| 2. Wheel size | 1.7 m | In the middle |
| 3. Top speed, spinning in place | 1.7 m | In the middle |
| 4. Speeding up and stopping | 2.2 m or more | Its back at one edge |

*For an 83 cm robot. Skip any test you like. Tests 4 and 1 help most against overshooting.

1. Set **StealthyPlot space (m)** on the dashboard to the size of your clear square. Tests that don't fit won't run.
2. Pick a test under **StealthyPlot Auto** and enable autonomous, with a hand on the disable key. Do it on carpet.
3. In the planner, open **My robot**, connect, and press **Use these numbers**. Then send to the robot and deploy.
4. **Pick your real auto again.** Tests don't run in a match, so the robot would just sit there.

If it still overshoots, lower **How hard to drive** in the Robot screen.

## Drives

- **Waypoints:** select a drive, press the plus next to **Waypoints**, and click where it should pass through.
- **Two drives in a row** flow together without stopping. Anything between them, even a wait, makes the robot stop.
- **To always stop,** use **More for this drive > At the end**.

## Decisions

A decision has a Yes side and a No side. If one side should join the other's path later, end it with **Rejoin a path** and
click where it should merge. Drag the yellow marker to move that spot.

## Cameras

Add cameras in the **Robot** screen.

- **Limelight:** set the field map and camera position in the Limelight's own settings.
- **PhotonVision:** install PhotonLib in your robot project, and calibrate the camera in PhotonVision.
- **Custom:** **Send to robot** shows the lines to call.

If something else knows where the robot is, call this each time it has a new position:

```java
plot.addPosition(where, when, howSure);
```

`where` is a `Pose2d` measured from the blue corner, `when` is in `Timer.getFPGATimestamp()` seconds, and `howSure` is how
many meters it may be off. If the source counts from where it was switched on, tell it its place on the field first.

## Getting stuck

The robot can't see other robots. If it pushes for half a second without moving, it backs up and goes around. It tries
twice, then moves on to the next step. You can turn this off for each drive.

On a CTRE swerve it also compares the motors with the Pigeon, to notice wheels spinning in place.

## Other robots

**Other robots** draws more autos over yours, from your own or a partner's files. **Fill a 3v3 match** adds the rest.
Places where two robots would get too close turn red.

## Files from other planners

**File > Import from another planner** opens PathPlanner, Choreo and BLine files. Times can differ, because StealthyPlot
works out the speeds itself. It lists anything it couldn't bring over.

## Watching the real robot

Open **My robot**, join the robot's Wi-Fi, type your team number and press **Connect**. The page can't move the robot.

- **Live** shows where the robot thinks it is, which tags it sees, and how far it is from the start spot.
- **Replays** show the last 8 autos over the plan: where it drifted, ran late, overshot, or ignored a tag.

To try this without a robot, run a pretend one and connect to `localhost`. You need WPILib 2026 and any 2026 robot project:

```bash
robot/demo.sh /path/to/your/robot/project
```

## What has been tested

- **In simulation:** driving, going around things, decisions, both alliances, replays and measuring.
- **Only compiled:** the 2027 version, without its CTRE parts. PhotonVision, against stand-ins for its library.
- **Not yet:** a real robot, a real camera, or how fast it runs on a roboRIO. After each auto, look at
  `StealthyPlot/slowestLoopMs` on NetworkTables. It should stay well under 20.
