// The project file. The robot reads this exact JSON, so any change here must be
// matched in robot/library/core (see docs/file-format.md). Units: meters, radians,
// seconds. Origin: blue right-hand corner, x toward red, y left, counter-clockwise +.

export interface XY { x: number; y: number }
export interface Pose extends XY { h: number }

export interface FieldTag extends XY { id: number; z: number; yaw: number }

/** wall = cannot drive through, slow = can drive over at a limited speed, mark = drawing only */
export type ShapeKind = 'wall' | 'slow' | 'mark'
export interface FieldShape {
  id: string; name: string; kind: ShapeKind
  /** center + size */
  x: number; y: number; w: number; h: number
  side: 'blue' | 'red' | 'none'
  /** speed limit for kind 'slow' */
  speed?: number
}

export interface Field {
  name: string; length: number; width: number
  /** how the red side maps onto the blue side */
  symmetry: 'rotate' | 'mirror'
  /** where the robot code measures from. This file always uses the blue corner. */
  origin: 'corner' | 'center'
  tags: FieldTag[]; shapes: FieldShape[]
  /** background picture; the numbers are the pixel positions of the field's edges */
  image?: { data: string; left: number; top: number; right: number; bottom: number } | null
}

export interface Camera {
  id: string; name: string
  /** what reads it on the robot. custom = the team's own code */
  kind: 'limelight' | 'photonvision' | 'custom'
  x: number; y: number; yaw: number
  /** height off the floor, and tilt with up as positive. Only PhotonVision's code needs these */
  z: number; pitch: number
  fov: number; range: number
}

export interface Robot {
  teamPackage: string
  wpilibYear: 2026 | 2027
  /** the drivetrain came from CTRE's Tuner X, so its motors and Pigeon can tell when it is stuck */
  ctre: boolean
  mass: number; moi: number
  /** with bumpers */
  length: number; width: number
  wheelbase: number; trackwidth: number; wheelRadius: number
  /** motor turns per wheel turn */
  gearing: number
  /** speed at 12 V */
  topSpeed: number
  /** N·m per drive motor at 12 V, zero speed */
  stallTorque: number
  /** N·m per drive motor at the stator current limit */
  maxTorque: number
  /** tire grip */
  grip: number
  /** 0..1 share of the robot's true limits to plan with */
  effort: number
  cameras: Camera[]
}

export type Arg = number | boolean | string
export interface Param { name: string; type: 'number' | 'int' | 'boolean' | 'text'; java: string }
/** A function in the robot code. call is "functions.shoot" (AutoFunctions.java) or "robot.shooter.shoot". */
export interface FunctionRef { call: string; returns: 'command' | 'void' | 'boolean'; params: Param[] }
export type ActionKind = 'function' | 'motor' | 'code'
export interface Action {
  id: string; name: string; color: string; kind: ActionKind
  /** how long the planner expects it to take */
  seconds: number
  fn?: FunctionRef
  /** usual inputs; a step can use its own */
  args?: Arg[]
  motor?: { canId: number; mode: 'percent' | 'rps'; value: number; stopAtEnd: boolean }
  code?: { imports: string; start: string; loop: string; done: string; end: string }
}

export type ConditionKind = 'function' | 'dio' | 'code'
export interface Condition {
  id: string; name: string; kind: ConditionKind
  fn?: FunctionRef
  dio?: { channel: number; inverted: boolean }
  code?: string
}

export interface Rect { x: number; y: number; w: number; h: number }
export type Check =
  | { kind: 'condition'; id: string; not?: boolean }
  /** more than N seconds left */
  | { kind: 'timeLeft'; seconds: number; not?: boolean }
  /** the Yes lane can finish before the clock runs out, with N seconds spare */
  | { kind: 'canFinish'; spare: number; not?: boolean }
  /** cameras can see a tag; tag 0 = any */
  | { kind: 'tag'; tag: number; not?: boolean }
  | { kind: 'zone'; rect: Rect; not?: boolean }

export interface PathPoint extends XY {
  id: string
  /** heading here, or null to keep turning toward the next one */
  h: number | null
  /** curve handles relative to the point; null = automatic */
  in: XY | null; out: XY | null
  /** speed limit through this point */
  speed: number | null
  /** how far the optimizer may move this point */
  slack: number
  /** linked to a project spot: moving one moves them all */
  spot: string | null
  /** placed by hand, so "Go around walls" must not drop it */
  keep?: boolean
}
/** to = null: start the action once. Otherwise hold it until that share of the path. */
export interface PathEvent { id: string; action: string; at: number; to: number | null; args?: Arg[] | null }
/** Limits over part of a drive. from/to are shares (0..1) of the distance; spin in rad/s. */
export interface PathZone { id: string; from: number; to: number; maxSpeed: number | null; maxAccel: number | null; maxSpin: number | null }

export interface DriveStep {
  id: string; type: 'drive'; name: string
  /** the drive starts wherever the robot is; these are the points after that */
  points: PathPoint[]
  startOut: XY | null
  /** speed when finishing; 0 = stop, or run into the next step if that is a drive too */
  endSpeed: number
  /** stop at the end even if another drive comes next */
  halt?: boolean
  maxSpeed: number | null
  maxAccel: number | null
  /** keep facing this spot while driving */
  aim: (XY & { offset: number }) | null
  events: PathEvent[]
  zones: PathZone[]
  /** on the robot: if blocked or knocked off course, find another way */
  reroute: boolean
  /** extra seconds allowed past the plan before moving on */
  patience: number
  /** worked out from a rejoin: the drive it merges into. Never saved */
  joins?: string
}
export interface ActionStep { id: string; type: 'action'; action: string; wait: boolean; timeout: number | null; args?: Arg[] | null }
export interface WaitStep { id: string; type: 'wait'; seconds: number }
export interface UntilStep { id: string; type: 'until'; check: Check; timeout: number; simSeconds: number }
export interface IfStep { id: string; type: 'if'; check: Check; yes: Step[]; no: Step[]; sim: boolean; /** worked out: the Yes side alone, when `yes` also carries what comes later */ timed?: Step[] }
export interface RepeatStep { id: string; type: 'repeat'; times: number; check: Check | null; sim: boolean; steps: Step[] }
/** Runs one of My blocks. */
export interface CallStep { id: string; type: 'call'; block: string }
/** Lanes run side by side. Only one of them may drive. */
export interface TogetherStep { id: string; type: 'together'; lanes: Step[][]; until: 'all' | 'first' }
export interface StopStep { id: string; type: 'stop' }
/** Merges into another drive `at` a share (0..1) of the way along it, then carries on from there. */
export interface RejoinStep { id: string; type: 'rejoin'; drive: string; at: number }
export type Step = RejoinStep | DriveStep | ActionStep | WaitStep | UntilStep | IfStep | RepeatStep | TogetherStep | CallStep | StopStep
export type StepType = Step['type']

export interface Spot extends XY { id: string; name: string; h: number | null }
/** How hard the robot corrects. Only used on the robot. */
export interface Tuning {
  /** (m/s) per meter off the path, and (rad/s) per radian */
  kPosition: number; kHeading: number
  /** seconds of drivetrain delay to look ahead */
  lead: number
  tolPosition: number; tolHeading: number
  /** tag readings: farthest trusted distance, and biggest believable jump when only one tag is seen */
  tagRange: number; tagJump: number
  /** seconds of pushing without moving before finding a way around; 0 = never */
  stuckTime: number
  /** seconds a tag that should be in view may go unseen before suspecting it is stuck; 0 = never */
  tagWait: number
}
/** block: a reusable group of steps (My blocks). Its start is only for previewing. */
export interface Auto { id: string; name: string; start: Pose; steps: Step[]; block?: boolean }
/** Another robot drawn on top of the auto being edited. Only the planner uses these. */
export interface OtherRobot {
  id: string
  /** empty = use the auto's name */
  name: string; color: string
  /** an auto in this project, or in `from` when it came from a partner's file */
  auto: string; from: Project | null
  length: number; width: number; topSpeed: number
  /** seconds it waits before starting */
  delay: number
  /** true = on the other alliance */
  red: boolean
  show: boolean; check: boolean
}
export interface Project {
  version: 1; name: string; autoSeconds: number
  field: Field; robot: Robot; actions: Action[]; conditions: Condition[]; spots: Spot[]; tuning: Tuning; autos: Auto[]
  others: OtherRobot[]
  /** robots this many seconds apart in the same place count as a conflict */
  buffer: number
}

let counter = 0
export const uid = () => (Date.now().toString(36) + (counter++).toString(36) + Math.random().toString(36).slice(2, 5))
