# StealthyPlot

An auto planner for FRC swerve robots. Draw drives on a map, add actions and yes/no decisions, and send it to your robot
code. The robot uses AprilTags to know where it is, so it corrects itself when it gets bumped or starts in the wrong spot.

> **It has only been tested in simulation, not on a real robot yet.** Go slow at first and keep a hand on the disable key.

## Run it

You need [Node](https://nodejs.org) 22.18 or newer.

```bash
cd web && npm install && npm run dev
```

Open http://localhost:5180 in Chrome or Edge. Other browsers work too, but give you a zip instead of writing into your robot project.

## Put it on your robot

You need a swerve drive and a 2026 WPILib Java project.

1. **Robot**: fill in size, weight, speed and cameras.
2. **Send to robot**: pick your robot project folder.
3. Paste the four snippets it shows into `RobotContainer.java`. You only do this once.
4. Fill in `AutoFunctions.java`, usually with one line that calls what teleop already uses:

   ```java
   public Command shoot() {
       return robot.shooter.shoot();
   }
   ```

5. Deploy, then pick your auto under **StealthyPlot Auto** on the dashboard.

`AutoFunctions.java` is yours, and the planner only adds missing functions to it. It replaces its other files on every send.

## What it can do

- Curves, waypoints, and one click to make an auto faster
- Yes/no decisions, repeats, and actions while driving
- Limelight, PhotonVision, or your own position source
- Going around something it gets stuck on
- Showing up to six robots and where they would hit each other
- Opening PathPlanner, Choreo and BLine files
- Measuring your robot, showing it live, and replaying past autos

[docs/guide.md](docs/guide.md) explains how to use each one.

## More

- [docs/guide.md](docs/guide.md): how to use everything
- [ARCHITECTURE.md](ARCHITECTURE.md): how the code works and how to test it
- [docs/decisions.md](docs/decisions.md): why it works this way
- [docs/file-format.md](docs/file-format.md): the project file
