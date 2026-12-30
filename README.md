# StealthyPlot

An auto planner for FRC swerve robots. Draw drives on a map, add actions and yes/no decisions, and send it to your robot
code. The robot uses AprilTags to know where it is, so it corrects itself when it gets bumped or starts in the wrong spot.

## Run it

[Node](https://nodejs.org) 22.18 or newer.

```bash
cd web && npm install && npm run dev
```

Open http://localhost:5180

Use Chromium based browsers for all the features.

## Put it on the robot

You need a swerve drive and a 2026 WPILib Java project. (2027 hasn't been tested yet)

1. **Robot**: size, weight, speed and cameras.
2. **Send to robot**: your robot project folder.
3. Paste the four snippets it shows into `RobotContainer.java`.
4. Fill in `AutoFunctions.java`, Used for functions called with actions to actually do something:

   ```java
   public Command shoot() {
       return robot.shooter.shoot();
   }
   ```

5. Deploy, then pick your auto under **StealthyPlot Auto** on the dashboard.

`AutoFunctions.java` is yours, and the planner only adds missing functions to it. It replaces its other files on every send.

## What it can do

- Curves, waypoints, and optimize
- Yes/no decisions, repeats, actions while driving
- Limelight, PhotonVision, or other pose
- Going around something it gets stuck on
- Showing other paths and conflicts
- Opening PathPlanner, Choreo and BLine files
- Measuring robot, showing it live, and replaying past autos
