# Project file

One JSON file holds everything. The robot reads its copy from `src/main/deploy/stealthyplot/project.json`.
Units are meters, seconds and radians, measured from the blue corner. Autos are drawn for blue.

| Key | Holds |
| --- | --- |
| `version` | `1`. The robot refuses other versions |
| `field` | Size, symmetry, AprilTags, walls and slow zones |
| `robot` | Size, weight, motors, grip, cameras, season |
| `tuning` | How hard to steer, how close is close enough, which tags to trust |
| `actions`, `conditions` | Things the robot can do, and yes/no checks |
| `spots` | Named places |
| `autos` | A start and a list of steps. `block: true` marks a reusable block |
| `others`, `buffer` | Other robots on the map, and how close in time counts as a conflict. The robot doesn't use them |

Steps are `drive`, `action`, `wait`, `until`, `if`, `repeat`, `together`, `call`, `stop` and `rejoin`.

- In the robot's copy, an auto may also have `run`: the same steps with rejoins and joined drives worked out. The robot uses it instead of `steps`.
- `endSpeed: 0` on a drive means stop, or flow into the next drive. `halt: true` always stops.

The exact fields are in `web/src/core/types.ts`. If you change what one means, raise `version` and update that file,
`robot/library/core/Model.java` and this page.
