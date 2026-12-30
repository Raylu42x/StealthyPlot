# Why it works this way

**The robot plans its own drives.** That way it can start from where it really is. The cost is the same planner written
twice, in TypeScript and Java. A shared test file keeps them equal.

**It follows by position, not by clock,** like BLine. A robot that falls behind stays on its line instead of cutting corners.

**Steps are a list, not a free-form flowchart.** There is nothing to tidy up, and you can't build something that makes no sense.

**"Make it faster" tries many small changes** and keeps what helps. Choreo solves the full problem and may find faster paths.

**Your code stays in your files.** The planner calls functions in `AutoFunctions.java`. The library is copied in as plain
Java, so there is nothing to install and you can read it.

**It reacts to being stuck** because FRC robots have no reliable way to see each other. It assumes a robot-sized box is in
front, and forgets it after 5 seconds.

**The gyro has to prove itself.** One mounted sideways would look like a robot that is always stuck. It is only trusted
after it has agreed with the motors for a while.

**Rejoins and flowing drives are worked out in the planner.** The robot only gets ordinary drives, so this logic exists once.

**Other planners' files become normal autos.** You can then edit them, and the robot needs only one way of driving.

**A custom position is blended in, never trusted alone.** If it unplugs, the auto keeps going. One that is steady but wrong
is still believed.

**The page only listens to the robot.** A web page that could move a robot would be one more thing to keep safe.

**Measuring lowers the planned grip to what stopping really showed.** A good start never raises it, because planning to
brake too late is what causes overshooting.
