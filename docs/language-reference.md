# RoboLang 2.13 language reference

RoboLang is a small, checked language for robot tasks. A program describes a desired final state and
a plan for reaching it in a symbolic world. A program is correct only when it validates, names the
right entities, states the operator's requested outcome in `goal`, and reaches that goal.

RoboLang 2.13 has bounded branching (`if`/`else`, see "Branching"), step failure handlers (a step
`else { ... }` that runs when that step fails, see "Failure handlers"), measured values (`measure`
reads a temperature, a mass, a distance, a label, **how full something is, how sure the detector is, a
pressure or a count** from a sensor, see "Measured values"), region
limits (`@safety no_go_region R;`, `@safety in_region R;`: where the robots may be while they move, see
"Region limits"), declared actions (`do r open door;` asks a robot for an action its profile declares, and
`in_state door "open"` checks the result, see "Declared actions"), clock readings (`measure r time as t;` reads the
time of day, `22:00` is a time, `wait until clock_time >= 23:00 ...` waits for one, see "Clock readings") and
**missions** (a `mission` runs tasks one after another, again and again, with a hard bound: a count, a duration or a
time of day, see "Missions"), **incoming messages** (`message_received "line" with "DOCKED"` is true once a message has
arrived on a channel, see "Incoming messages") and **choosing at run time** (`choose robot t from (a, b)
nearest to spot else { ... }` binds a name to one robot, object or location when the job runs, see "Choosing at run time") and
**the robot's own charge** (`measure r charge as c;` reads a robot's battery charge in percent, `wait until robot_charge r >= 80 % ...`
waits for it, see "The robot's own charge") and **mission triggers** (`repeat every 60 min from 09:00 { ... }` starts each run at a time,
`repeat on message_received "ops" with "GO" { ... }` starts one run for each message, see "Mission triggers") and
**calculation and text built from values** (`let total = wa + wb;` computes from readings, `"case_2 weighs {w}"` builds a message
from a value, `message_received "ops" as note` keeps what a message said, see "Calculation and text") and **dates and days**
(`wait until clock_time >= tomorrow 06:00 ...` names a day, `measure r date as d;` reads the calendar date, `d + 3 d` is three days on,
`repeat every 1 d from 06:00 ...` starts a run each morning, see "Dates and days") and **robots acting at the same time**
(`together { ... } and { ... }` runs one robot's steps beside another's, see "Robots at the same time") and
**people nearby** (`measure r person_distance using lidar as d;` reads how far the nearest person is, `wait until person_distance r using lidar > 5 m ...`
waits for it, `@safety min_person_distance 2 m;` asks the robot to keep its distance, see "People nearby") and
**force limits** (`grasp r part with at most 5 N;` asks the gripper to hold with at most that force, `do r press part with at most 40 N;` asks a
declared action to act with at most that force, `@safety max_contact_force 20 N;` asks every robot to keep any contact force at or below it,
see "Force limits") and **interrupts** (`interrupt when message_received "ops" with "STOP" { fail "stopped"; }` cuts the running step
the moment a condition becomes true and runs its own steps, see "Interrupts") and **charge forecasts** (`measure r charge_needed to home via a, b as need;` reads what a drive will use, `measure r runtime_left as t;` reads how long the robot can still run, see "Charge forecasts") and **taught skills and learned checks** (`do r press p version 2;` runs a named
version of a skill the robot was taught, `approved r press version 2` is true while a person has approved it, and a check the robot learned is read
with `measure r label of shelf using chk as l;`, see "Taught skills and learned checks").
A task itself never loops: it runs once. **A fixed count is not a mission:** "three round
trips" is one task with the steps written out three times (a mission with `at most 3 runs` is also accepted), and
"try the grasp once more" or "retry the step up to 3 times" is a failure handler, a program, not a decline. It has no
repeat without a bound ("forever", "until it works" with no count or time), replanning around what changed, triggers on the robot's own state or on objects that arrive, repeats with no end ("every morning" with no last day), calendars (working days, holidays), loops inside loops, choosing by a reading of each candidate, acting on each member of a set chosen at run time, products and quotients of two readings (rates), a total or a maximum over a set known only at run time,
rounding or any other format of a number, a number read out of a text, confirming that a message the robot sent was delivered, patterns
in a message text, readings of anything but the nine kinds and the distance to the nearest person (a force is a limit, never a reading), of a person as an individual (a name, a pose, an intent), or of the robot itself beyond its charge (its self-test, its faults), a prediction of anything but the robot's own charge and time, limits on one step only (a force limit on one grasp or one press is in the language),
limits on an arm, or a distance kept from one particular person, or variables beyond typed
parameters and the names that `measure` binds. Do not silently drop part of a request. If a request needs an unsupported construct, or the available
world and robots cannot perform it, say that it cannot be represented or completed.

## File and task structure

A file starts with `robolang 2.13;` and holds one or more tasks, and missions that run them (see "Missions"). A file of
tasks only needs no mission. `//` starts a comment. The language
is case-sensitive. Whitespace only separates tokens.

```text
task NAME(type param, type param, ...) {
    @safety max_speed 0.5 m/s;     // zero or more annotations, first
    @safety no_go_region wet;      // region limits are annotations too (see "Region limits")
    pre  { condition; ... }        // optional
    goal { condition; ... }        // required unless every branch has its own goal
    plan { statement; ... }        // required, at least one statement
}
```

The order inside a task is fixed: annotations, `pre`, `goal`, `plan`. Every condition and statement
ends with `;`.

Parameter types are `robot`, `object`, `location`, `region`, and `sensor`. A parameter is a
placeholder that a caller binds to a world entity of the same type. Names are ASCII letters, digits
and `_`, starting with a letter. These words are reserved and cannot be names:

```text
robolang task pre plan goal robot object location region sensor move grasp place inspect wait communicate
to at using with for until timeout robot_ready region_clear object_exists sensor_ok object_at robot_at holding
and or not in_region with_approach no_go_region require_guard message_received scalar duration
if else fail measure as do in_state clock_time clock_elapsed
mission repeat run runs stop continue retry
```

Numbers are unsigned decimals (`2`, `0.5`); there is no sign or exponent. A duration is a number
followed by `ms`, `s`, or `min`, and must be above zero. Write prose quantities numerically: half a
second is `500 ms`; a quarter minute is `15 s`. **There is no unit for hours:** 90 minutes is `90 min` and 2 hours are
`120 min`. A time of day is not a duration: it is written `22:00` ("Clock readings").

## Plan statements

```text
move r to dst;
grasp r obj;
place r obj at dst;
inspect r obj using camera;
measure r temperature of obj using probe as t;
measure r time as now;
do r open door;
do r set fryer to 175 degC;
wait for 2 s;
wait until region_clear cell timeout 30 s else { fail "cell not clear"; }
wait until clock_time >= 23:00 timeout 90 min else { fail "23:00 did not come in time"; }
wait until message_received "line" with "TUGGER DOCKED" timeout 10 min else { fail "no dock signal"; }
communicate r to "channel" with "message";
communicate r to "channel" with t;
communicate r to "channel" with "case_2 weighs {w}";
let total = wa + wb;
```

Here `r` is a robot, `obj` an object, `dst` a location, `camera` and `probe` sensor parameters, `t` a name bound by
`measure` ("Measured values"; `now` is a time of day, "Clock readings"; `w` and `total` are values, "Calculation and text"), and `door` an object or `fryer` a location that a `do` acts on ("Declared actions"). A sensor is
never a quoted string. `wait until` always needs a timeout and a failure handler (`E316`). Strings cannot contain a literal
line break; the only escapes are `\"`, `\\`, `\n`, and `\t`.

## Branching

```text
if region_clear cell {
    goal { object_at box a; }       // optional: adds to the goal on this path
    move r to a;
    place r box at a;
} else if robot_ready r2 {          // `else if` is shorthand for an `else` holding an `if`
    goal { object_at box b; }
    move r2 to b;
    place r2 box at b;
} else {
    communicate r to "alerts" with "no route";
    fail "no route";                // ends the run as failed; last statement of a branch only
}
```

- The condition is any condition (below). It is evaluated **once, when the `if` is reached**, against
  the world at that moment. An unknown condition fails the run (`S261`); no branch is taken.
- `else` is optional. A branch has at least one statement. Statements after an `if` run on every path
  that does not end in `fail`.
- A path is one choice of `then` or `else` at each `if`. Its goal is the task `goal` plus the `goal`
  block of each branch it takes. A `goal` block may only be the first item of a branch. **Every path
  must have at least one goal condition** (from the task or its branches), or end in `fail` (`E309`).
  An `if` with no `else` has an empty `else` path, so the task needs its own `goal` for it.
- `fail "reason";` is for "move nothing and report it": the run ends FAILED (`S262`) with the reason. The reason
  has at most 200 characters and no `\n` or `\t` (`E314`).
  Messages sent before it stand. Use it only as the last statement of a branch (`E313`); the reason
  must not be empty (`E307`).
- `if` is nested at most 4 deep (`E216`). `if` cannot be used in `pre` or in a `wait until` condition.
- An `if` is decided by the world, not by whether an earlier step worked. To react to a failed step,
  use a failure handler (below). Nothing inside a task is repeated, counted, or timed: repeating whole
  task runs with a stated bound is a mission ("Missions"). A request that needs a loop with no bound
  ("until it works", "as many times as it takes") cannot be represented: say so.

**A condition about the moment the job runs is decided by the program, with `if`.** When the request
says "if arm1 is ready when the job starts", "if the cell is clear at that moment", "if the box is
still there", or "whichever robot is ready" (two or three named robots: an `if`; a list or a set: `choose`, see "Choosing at run
time"), the answer is not in the world description you were given: it is whatever is true when the program runs. Never settle it by reading the description and
writing only the branch that is true there, and never write only one branch (with or without `pre`).
Write the `if` with both branches, and with a goal for each path. A program with one branch passes
in the world shown and fails in the other worlds the request was about.

## Failure handlers

```text
move r to src else { communicate r to "ops" with "cannot reach src"; fail "cannot reach src"; }
grasp r box else { grasp r box; }               // one more attempt
wait until region_clear aisle timeout 10 s else {
    place r box at src;                         // clean up
    fail "the aisle did not clear";             // then stop
}
```

- A `move`, `grasp`, `place`, `inspect`, `measure` or `wait until` may end with `else { ... }` instead of `;`.
  The block, the **handler**, runs only when that step fails. `wait for`, `communicate` and `fail`
  take no handler (`E201`). There is no handler for a group of steps: to react to any step failing,
  give each step that can fail its own handler.
- A step that fails changes nothing. Time a `wait until` spent waiting has passed.
- **Every `wait until` has a handler** (`E316`). If the request does not say what to do when the
  wait times out, the handler is `else { fail "<what did not happen>"; }`. If it does say (report,
  wait longer, clean up), do that, and end with `fail` unless the request says to carry on. "If it
  does not clear, do nothing" (or "move nothing") is also `else { fail "<reason>"; }`: the run ends
  failed and nothing moves, which is what was asked. It is representable: write the program.
- **Every `wait until` has a timeout** (`E209`), so a request to wait with no limit ("for as long as it takes", "never
  give up") cannot be represented: a very long timeout still gives up. Decline it as inexpressible, even when the
  world shows the wait ending.
- **A handler has no `goal`** (`E208`) and never changes what success means. It either recovers, so
  the run still reaches the task's own goal, or it cleans up and ends in `fail`. A request that counts
  a different end state as done ("otherwise leave it at the handoff and call it done") cannot be
  represented: say so.
- Unless a handler ends in `fail`, the plan goes on with the step after the handled one. Use that
  only when the request says to carry on (for example, skip an inspection and still deliver).
- **A fixed number of retries is allowed:** a handler may repeat its step, and handlers nest, so
  `grasp r box else { grasp r box else { grasp r box; } }` is up to three attempts. A handler counts
  as one nesting level, as an `if` does: at most 4 in all (`E216`). For more attempts, follow with
  `if not holding r box { grasp r box else { ... } }` steps. "Retry the step up to 3 times" and "try
  once more, then stop" are this: write the handler, do not decline them. "Until it works" or "as many
  times as it takes", with no number of tries, is a loop with no bound: it cannot be represented. Retrying a
  whole task run is a mission ("Missions").
- A path is one choice at each `if` and at each handled step (it worked, or its handler ran). Every
  path needs a goal or must end in `fail` (`E309`).

## Measured values

```text
measure r temperature of pan using probe as t;
measure r mass of tray using scale as m else { fail "no weight"; }
measure r label of vial using scanner as lot;
if t < 60 degC { ... }
wait until temperature of pan using probe < 60 degC timeout 10 min else { fail "still hot"; }
communicate r to "pass" with t;
```

**`inspect` never reads a value.** It records whether an object is present and where it is, nothing else.
Weighing, taking a temperature, reading a batch number or a barcode is `measure`, even when the request
only says "weigh it, then move it": writing `inspect` for it does less than was asked. Choose `measure`
whenever a request asks for a weight, a temperature, a distance, a batch number or a label, whether or not the
program uses the value afterwards.

- **`measure r KIND of o using s as NAME;`** takes one reading of `KIND` of object `o` with sensor `s`, mounted on
  robot `r`, and binds it to `NAME`. `KIND` is `temperature`, `mass`, `distance`, `label`, `fill`, `confidence`,
  `pressure` or `count` (the last four are in "More kinds" below); any other word is
  `E217`. The world list shows what each sensor measures, for example
  `probe_temp (on chef_arm, available; measures temperature in degC +/- 0.5, contact)`. If no sensor on the
  robot the request names measures that kind, the request cannot be done in this world: decline it as
  `infeasible`. Do not substitute `inspect`, and do not use another kind.
- **Kinds and units.** `temperature`: `degC`, `K`. `mass`: `g`, `kg`. `distance`: `mm`, `cm`, `m`. `label`: text
  (a batch number, a barcode), no unit. `fill` and `confidence`: `%`. `pressure`: `Pa`, `kPa`, `bar`. `count`: no unit
  (see "More kinds"). A quantity is a number and a unit (`60 degC`, `1.2 kg`, `500 mm`, `25 %`, `6 bar`).
  Units of one kind convert exactly (`1.5 kg` is `1500 g`), so write the limit in the unit the request used. A unit of
  another kind is `E319`. Numbers are unsigned, so write a temperature below zero in kelvin (`255 K`). **Degrees
  Fahrenheit is not a unit:** convert it yourself (`140 F` is `60 degC`) and write `degC`; likewise there is no `psi`.
- **Contact.** A sensor that shows `contact` (a probe, a scale) reads only an object at the robot's own location, or one the
  robot holds: `move r` to the object first, as for `grasp`, or the step fails (`S235`). A sensor without `contact`
  (a scanner, a camera) reads from anywhere. The step also fails when the sensor is not on `r` (`S231`), is not
  available (`S232`, `S233`: `wait until sensor_ok s ...` first if it comes online later), does not measure the kind
  (`S234`), the object is not present (`S213`, `S214`), or the object has no value of that kind (`S236`). A failed
  `measure` changes nothing and binds nothing, and takes a handler like any other step. `measure` takes no time and does
  not need the robot to be ready.
- **The value is read when the program runs.** The world list never states the value to be measured. Never settle a
  comparison from a description, and never write a branch from a guess: write the `measure` and the comparison.
- **Comparisons** are conditions, written `t < 60 degC`, `a <= b`, `lot == "LOT-7731"`. The left side is a name bound by
  `measure` (or a live reading, below); the right side is a quantity, a string or another name of the same kind (a
  literal on the left is `E201`). Quantities take `<`, `<=`, `>`, `>=` only: `==` or `!=` on a quantity is `E320`, so
  "between 50 and 70" is `t >= 50 degC and t <= 70 degC`. Labels take `==` and `!=` only; a count takes all six. Kinds must match
  (`E319`). Combine with `and`, `or`, `not` and parentheses like any condition. **A comparison is allowed in `if` and
  in `wait until` conditions only**, not in `pre` or `goal` (`E321`): goals state facts about the world, not values.
  To act only if a reading passes, write an `if`, and `fail` or recover on the other path.
- **Live readings, in `wait until` only.** `wait until temperature of pan using probe < 60 degC timeout 10 min else { ... }`
  reads the sensor again each time the wait looks at the world; it takes no robot, and a `contact` sensor is read
  through the robot it is mounted on, so `move` that robot to the object first, or the reading is never taken and the
  wait keeps waiting. A live reading anywhere else is `E322` (`measure` it instead). A name bound by `measure` is a
  single reading: it never changes later.
- **Uncertainty.** A reading is a value plus or minus the sensor's uncertainty. `t < 60 degC` is true only if the whole
  range is below 60, false only if the whole range is at or above 60, and **otherwise unknown**: a reading of
  `59.8 degC +/- 0.5` against `< 60 degC` is unknown. An unknown condition fails the run in an `if` (`S261`) and keeps
  a `wait until` waiting. This is deliberate. Write the comparison the request asks for; do not move the limit to
  avoid it. Two names are compared the same way, range against range. Labels are exact and never unknown.
  **The chance of an unknown is never a reason to decline.** "Which of the two is warmer", "if it is below 8 degC"
  are programs: compare the two names (or the name and the limit) in an `if`. If the readings are too close to
  tell, the run fails with `S261` instead of guessing, which is the intended outcome.
- **Bindings.** `NAME` is set once and never changed. It must not be the name of a parameter or of another binding in the
  task (`E318`). It is visible after its `measure`, in the same block and in blocks nested in it; using it elsewhere
  is `E317`. A binding made inside an `if` branch or a handler is not visible after that branch or handler. It is not visible
  in the handler of its own `measure`. **One exception, to retry a reading:** the handler of a `measure` may bind the same
  name again (and must read the same kind, `E319`), and then it is visible after both paths:
  `measure r mass of tray using scale as m else { measure r mass of tray using scale as m; }`. If the handler ends in
  `fail`, the name is visible after the step. If it neither ends in `fail` nor measures again, nothing was read on that
  path and using the name later is `E317`.
- **Sending a value.** `communicate r to "pass" with t;` sends the reading itself, with its kind, value, unit and
  uncertainty. "Tell the channel the value you measured" is this, never a literal text. A message that builds a text
  from a value ("Pan 1 is at <reading>, ready") is a template, and sums, differences and averages of readings are `let`:
  see "Calculation and text".
- **Not in the language:** choosing an object by a reading of each candidate ("any pan above 80 degC", "the fullest bin on the row": `choose`
  uses world facts, never a reading, see "Choosing at run time"; with two or three named objects, measure each and
  compare the names in an `if`). Say that these cannot be represented. The clock has its own section ("Clock readings").

### More kinds: fill, confidence, pressure, count

```rob
robolang 2.13;

task shelf_check(robot r, location shelf, location aisle, object gauge, sensor cam, sensor tag, sensor pcam) {
    goal { robot_at r aisle; }
    plan {
        move r to aisle;
        measure r fill of shelf using cam as level;       // how full: %
        measure r count of shelf using tag as n;          // how many items: a whole number, no unit
        measure r pressure of gauge using pcam as p;      // Pa, kPa or bar
        if level < 25 % { communicate r to "lead" with "restock the shelf"; }
        if n == 0 { communicate r to "lead" with "out of stock"; }
        if p > 6 bar { communicate r to "maintenance" with "over pressure"; }
    }
}
```

- **`fill`** is how full something is ("less than a quarter full" is `level < 25 %`), **`confidence`** how sure the sensor is
  of the label it reports for that object ("at least 90 percent sure" is `c >= 90 %`), **`pressure`** what a gauge shows
  ("above 6 bar", "below 450 kPa"), **`count`** how many items the sensor sees on or in the object ("none left" is `n == 0`).
  They work as every other kind: a reading binds a name, carries the sensor's uncertainty, is unknown near a limit (and an
  unknown `if` fails the run, `S261`), is allowed live in `wait until` (`wait until fill of tank using cam > 80 % timeout 10 min
  else { fail "never full"; }`) and can be sent with `communicate`. The world list shows which sensor measures which of
  them, for example `cam_scan1 (on scanbot1, available; measures fill in % +/- 2)`; never what the value is.
- **`%` is the unit of `fill` and `confidence`**, written after the number (`25 %`, from 0 to 100). A bare fraction (`0.3`) or
  the word `percent` is not a quantity (`E206`): "30 percent" is `30 %`, "a quarter" is `25 %`, "half" is `50 %`. `fill` and
  `confidence` are different kinds: comparing one with the other is `E319`.
- **`pressure`** converts exactly between `Pa`, `kPa` and `bar` (1 bar is 100 kPa): write the limit in the unit the request
  used (`p < 450 kPa` and `p < 4.5 bar` are the same test). Never change a unit by a factor to make a number look familiar, and
  do not move a limit. There is no `psi`: convert it yourself.
- **A `count` is exact:** no unit, no uncertainty, a whole number (`n == 0`, `n >= 3`; `n < 2.5` is `E328`, a unit on a count is
  `E319`), and it also takes `==` and `!=`. A count never makes an unknown.
- **`fill` and `count` may be read of an object or of a location** ("bay 3 is empty", "how many items are in aisle 5"):
  `measure r count of aisle_5 using tag as n;` when `aisle_5` is a `location` parameter. `confidence` and `pressure` are read of
  an object. A robot is not an object or a location: `measure r fill of r ...` is `E304`.
- **`confidence` belongs to a label.** It is the sensor's confidence in the label it reports for that object at that reading, and
  may be read alone. "Skip the plant unless the detector is at least 90 percent sure it is a weed" is **both**, `label` and
  `confidence`, read with the **same** sensor, and tested together (`what == "weed" and sure >= 90 %`). Never replace one with the
  other.
- **Do not replace a reading.** A request for a fill, a pressure, a count or a confidence is a `measure` of that kind, never an
  `inspect`, never a `label` reading in its place, and never dropped. Use the sensor the request names; a sensor that does not
  measure the kind (`S234`), or is on another robot (`S231`), or is not available (`S232`), or an object that is not there, makes
  the request `infeasible`: say so.
- **Not in 2.2** (decline as `inexpressible`): a kind no sensor can declare ("how worn it looks", "if it smells burnt"); a
  reading of a person as an individual (see "People nearby"); a reading of the robot itself other than its charge (see "The robot's own charge");
  counting objects chosen at run time and acting on each one ("carry as many cartons as counted": a plan has a fixed number of
  steps); and a rate (see "Calculation and text").

## Choosing at run time

```text
choose TYPE NAME from CANDIDATES [where CONDITION] [nearest to X | farthest from X] else { ... fail "..."; }
```

```rob
robolang 2.13;

task send_tugger(robot a, robot b, location handoff) {
    goal { robot_at t handoff; }
    plan {
        choose robot t from (a, b) nearest to handoff else { fail "no tugger has a position"; }
        move t to handoff;
        communicate t to "ops" with "tugger sent";
    }
}
```

`choose` binds a new name (`t` above) to **one** entity of `TYPE` (`robot`, `object` or `location`) when the job reaches the
statement. Use it when the request leaves the entity to the world: "whichever tugger is nearest", "a part from the conveyor",
"the robot that is ready", "the dock farthest from the gate".

- **Candidates**, always finite, one of three forms: a **list** of parameters, `(a, b, c)`, in the order the request writes
  them; **`objects at L`**, the objects that are at location `L` when the choice is made (a part that was moved is no
  longer there); **`robots`**, every robot the world lists. `objects at L` takes every object at `L`: filter with `where`.
  There is no "any object in the world".
- **`where`** is written **only for a condition the request states** ("whichever is ready": `where robot_ready t`;
  "a clean one": `where in_state p "clean"`). "Whichever is nearer" has no `where`: an added `where robot_ready t` would
  send the farther robot when the nearer one is not ready, which the request did not ask. It is a condition over the new name, evaluated from the world as it is at the choice: `robot_ready t`,
  `object_at p dock`, `in_state p "clean"`, `not`, `and`, `or`. A value the world does not know **excludes** the
  candidate. It states **world facts only**: a reading, the clock or a message is `E330`; the one exception is the chosen robot's charge, `where robot_charge t >= 50 %` (see "The robot's own charge").
- **`nearest to X`** or **`farthest from X`**, where `X` is a location, a robot or an object parameter, orders the
  candidates by straight-line distance. The world list gives each location's position, `dock_1 (50, 30)`, in metres; a
  location shown `(no position)` is unknown, and an unknown candidate or reference point is left out. **A tie, and a
  choice with no order, go to the first candidate in the order written** (a list) or listed (`objects at`, `robots`):
  "if they are equally near take the one I named first" is that order. A number such as the distance cannot be read or
  compared by a task.
- **`else` is required, and it ends in `fail`** (`E316`, `E329`). It runs when no candidate is left. A message may come
  before the `fail`: `else { communicate a to "ops" with "no tugger"; fail "no tugger is free"; }`. When the request gives
  no fallback and the world leaves no candidate (nothing is ready, nothing is at that place, the place has no position),
  the request is `infeasible`: say so.
- **The new name is used like a parameter** afterwards, in the plan and in the goal: a `goal` block (the task's, or an
  `if` branch's) may name what a `choose` at the top level of its plan or branch binds, though the goal comes first. The
  goal is checked for the entity chosen, never "for some entity": write `goal { robot_at t handoff; }`, not a goal for
  one fixed robot. A name chosen inside an `if` branch is not visible after it, and `pre` cannot name it.
- **One choice uses parameters, never another choice** (`E331`); the new name must not be a parameter or a binding (`E302`).
- **`choose` never reads a value.** "Whichever of bin_1 and bin_2 is fuller" is two or three named candidates compared by
  readings: `measure` each and compare the names in an `if`, as in "Measured values". Do not add a `choose` to a request
  that names its candidates and asks for a comparison of readings, and do not invent an order, a `where` or a bound the
  request does not state.
- **A choice that uses only world facts may come first**, before any action, even when the request mentions it late ("take
  it to whichever place is nearest"): the choice is the same whether the robot holds the tote yet or not. Write
  `choose location dst from (a, b) nearest to src else { ... }` first, then move, grasp and place at `dst`. Such a task can be
  sent to a robot (`export-goal`, `delegate`): the planner makes the choice from its world model and sends the goal with it
  filled in. A `choose` after an action, or inside an `if`, runs in simulation but cannot be sent.
- **In a mission, each run chooses afresh.** "Move parts from the conveyor, one at a time, for 6 minutes" is a mission that
  repeats a task that chooses `object part from objects at conveyor`: write the waits the request states, because a run
  takes no simulated time of its own, and the bound the request states. A run that finds no candidate fails (`else`), and
  `on failure { stop; }` ends the mission as failed. Where the request lists a few named objects, an `if` ladder over them
  (`if object_at p1 conveyor { ... } else if object_at p2 conveyor { ... }`) does the same.
- **`choose` is not a loop:** it picks one entity. A request for **every** member of a set ("check every pan", "carry as many
  as counted") has no `choose`: a plan has a fixed number of steps.

**Not in 2.13** (decline as `inexpressible`): choosing by a **reading** of each candidate ("the fullest bin", "any pan above
80 degC"); acting on **each** candidate in turn, with a memory of which are done ("every pan", "as many crates as there
are bins"); **detecting objects the world does not list** ("if the camera sees something the stock list does not know":
`objects at L` yields only what the world lists); **choosing a person** ("the robot nearest the person who called": a person
is not an entity of the world, and a stand-in place for them is another request); **several choices that depend on each
other**. Do not replace a choice by one fixed candidate, by the first of a list with the order dropped, or by a stand-in:
write the `choose` with the criteria the request states, or decline.

## The robot's own charge

```text
measure r charge as c;
if c < 25 % { ... } else { ... }
wait until robot_charge r >= 80 % timeout 40 min else { fail "the battery is not at 80 percent in time"; }
repeat at most 6 runs { run round(r, a, b); } until robot_charge r < 30 %;
choose robot t from (a, b) where robot_charge t >= 50 % else { fail "..."; }
```

A request such as "if your battery is below 25 percent, go to dock_2 and tell channel "lead" "spot1 is docked"; otherwise go on
to stop_c" reads the robot's own charge. It is a program, not a decline:

```rob
robolang 2.13;

task round_or_dock(robot r, location dock, location stop_c) {
    plan {
        measure r charge as c;
        if c < 25 % {
            goal { robot_at r dock; }
            move r to dock;
            communicate r to "lead" with "spot1 is docked";
        } else {
            goal { robot_at r stop_c; }
            move r to stop_c;
        }
    }
}
```

- **`measure r charge as c;`** binds the charge of robot `r` in `%` (0 to 100) to `c`. It has **no `of ... using ...`**: the charge
  comes from the robot, not from a sensor, and there is no sensor to name. `r` may be any robot of the task: "if spot2's battery
  is low" reads spot2's charge, not the robot that moves. `KIND` `charge` is the ninth kind; a `measure` of it may have a failure
  handler like any other.
- **Comparing.** `c` is compared with `<`, `<=`, `>`, `>=` against a number with `%` (`25 %`) or against another charge binding.
  **There is no `==`** (`E320`): a charge is never exactly a value. A unit that is not `%`, or another kind (a `fill`, a
  temperature), is `E319`; a number with no unit is `E206`. **Write the threshold, the operator and the robot the request
  states**: "below 25 percent" is `c < 25 %`, "at least 60 percent" is `c >= 60 %`, "more than" is `>`. "At least" is not "more
  than", and a different threshold, another robot's charge or a condition the request does not state is another request.
- **The world list shows whether a robot has a charge, never its value**: `charge known` or `charge unknown`. The value is read when
  the job runs, so a program reads it with `measure`, it does not decide from the list. A robot shown with an **unknown** charge
  gives no reading: the step fails (`S239`), and a task that must read it with no fallback fails before anything moves (`S012`). When
  the request names no fallback ("check that spot3 has at least 60 percent charge, then send it to stop_c" and spot3's charge is
  unknown), the request is `infeasible`: say so. A reading near the threshold may be unknown too (the charge has an
  uncertainty, as any reading): an unknown `if` takes no branch and the run fails (`S261`), it never guesses.
- **A charge is sent as a value**: `communicate r to "lead" with c;` sends `64 %` (the number and its unit). "Tell the lead how
  much charge you have left" is `measure r charge as c;` and `communicate r to "lead" with c;`, never a text you made up.
- **`robot_charge r` is the live reading**, in a `wait until` (and in a mission's `until`, below), and nowhere else (`E322`): "charge
  until your battery is at least 80 percent, waiting up to 40 minutes" is `wait until robot_charge r >= 80 % timeout 40 min else {
  fail "the battery is not at 80 percent in time"; }`. In an `if`, read the charge with `measure` and compare the name.
- **Charging is `do r charge charger;` (the action the robot lists) followed by the wait.** The charge changes **only when the
  world's scheduled charge events say so**: the world list shows them (`scheduled: after 20 min, the charge of spot2 becomes 90 %`).
  There is no drain and no charging rate, and `do r charge charger` changes no reading, so the wait for the event is how the
  program sees the charge rise. Do **not** replace the wait by a `wait for` of a guessed time, and do not drop it. Only `wait for`
  and the waits move time; a `move` and a `do` take none. If no scheduled event brings the charge to the threshold before the
  timeout (the only event gives 70 % and the request wants 90 %), or the robot does not list the action (`S006`), the request is
  `infeasible`: say so.
- **In a mission**, `until robot_charge r < 30 %` ends the repeats as soon as the charge is below 30 %. It is checked after each
  `run` line, an unknown value ends the mission as failed, and it is **not a bound**: the request still needs a count, a duration
  or a time of day ("for at most 6 rounds"). Write the bound the request states, no other, and no stop rule it does not state.
- **In a choice**, `where robot_charge t >= 50 %` keeps the candidates with at least that charge ("send whichever of spot2 and
  spot3 has at least 50 percent charge"); a candidate whose charge is unknown is left out. It is the one reading a `where` may
  state, for the robot chosen only:

```rob
robolang 2.13;

task relief(robot a, robot b, location dest) {
    goal { robot_at t dest; }
    plan {
        choose robot t from (a, b) where robot_charge t >= 50 % else { fail "neither robot has 50 percent charge"; }
        move t to dest;
    }
}
```

- **The robot's own low-battery protection always comes first.** RoboLang asks; it never overrides the robot's controller, and a
  charge check in a task is never the protection.
- **Do not replace a charge check.** "If your battery is low" is a charge reading, never `robot_ready`, never dropped, never a
  `wait for` of a guessed time.

**Not in 2.13** (decline as `inexpressible`): the robot's **health** beyond `robot_ready` and `sensor_ok`: a self-test and its result,
its faults, a request for service; **a drain**: the charge changes only when the world's scheduled events say so, so how many minutes remain and
what a route costs are read as a **forecast** (see "Charge forecasts"), never computed from the charge; and **an interrupt** on a forecast:
"the moment your battery drops below 20 percent, even in the middle of a round" is an interrupt on the charge (see "Interrupts"), and a
trigger starts a run and never pre-empts one.

## Charge forecasts

```text
measure r charge_needed to home via a, b, c as need;
measure r runtime_left as t;
```

A forecast is a **reading the robot's controller reports**, with an uncertainty, read once with `measure` and used afterwards like any other
reading. RoboLang never computes it. Two reads:

- **`measure r charge_needed to L [via A, B, ...] as need;`** is the charge a drive from where `r` is when the step runs, through the stops in
  order, to `L` will use. It is a charge in `%`, so it compares with `measure r charge` and adds to or subtracts from it as two charges do.
  **A route is ONE reading**: the stops after `via` are the route. Read a drive out and back as `to home via far`, a round as `to home via a, b, c`.
  Never read the legs one by one and add them, unless the request asks for the legs.
- **`measure r runtime_left as t;`** is how long `r` can still run, a time with an uncertainty. "Tell the lead how many minutes you can still run" is
  this reading sent as it is, `communicate r to "lead" with t;`: the value is sent as the world reports it, never a number or a text you made up.

A request "will your charge last the round?" or "if you will not have the charge to get back" compares the charge now with the forecast:

```rob
robolang 2.13;

task round_if_it_lasts(robot r, location home, location a, location b) {
    plan {
        measure r charge as now;
        measure r charge_needed to home via a, b as need;
        if now >= need {
            goal { robot_at r home; }
            move r to a;
            move r to b;
            move r to home;
        } else {
            goal { robot_at r home; }
            communicate r to "lead" with "the charge will not last";
        }
    }
}
```

- **Compare the charge now with the forecast.** `now >= need` means "your charge will last"; `need > now` means it will not. There is **no `==`**
  (`E320`). A comparison the two uncertainties cannot decide is unknown: the `if` takes no branch and the run fails (`S261`); it never guesses.
- **A margin only when the request states one.** "With 10 percent to spare" is `let spare = now - need;` and `spare >= 10 %`, using the number the
  request gives. When it states none, there is none: never add a margin, a threshold on the charge now, or a number of your own.
- **"From there" is read before the drive.** There is no drain model, so the charge does not fall on the way: "drive towards `far`; if you will not
  have the charge to get back to `home` from there, drive back at once" is one read before the drive, `charge_needed to home via far`, and an `if`
  that picks `far` or `home`. Read the route through the place the request names, never the direct route.
- **A forecast is read with `measure`, never watched.** It has no live form: `wait until`, `interrupt when` and a mission's `until` cannot use it
  (`E204`). "The moment you will not make it back, go back" stays out (below).
- **The world list shows where a forecast reaches, never a value**: `charge forecast known to: <places>` or `charge forecast unknown`. A robot with
  **no forecast**, or a route the forecast does not reach (a start, a stop or an order not in the list), gives no reading: the step fails (`S239`),
  and a task that must read it with no fallback fails before anything moves (`S012`). When the request names no fallback, the request is
  `infeasible`: say so, never replace the forecast with a threshold on the charge now. Where the request names a fallback ("if you cannot tell,
  stay"), write it with a failure handler or an `if`.
- **A report-only request still needs a goal** (`E309`): a task that only reads and tells ends with the drive the request
  asks for; make that place the goal, and never invent one. The two reads are steps like any other, before or after the drive the request orders.
- **The forecast is the controller's estimate, never a guarantee.** The robot's own low-battery protection always comes first.
- **A forecast in a task is simulation only**: `delegate` and `export-goal` refuse it (`X614`) and the ROS 2, Unitree G1 and Isaac OS backends refuse
  it before any other check. In a file of 2.11 or earlier `charge_needed` and `runtime_left` are not kinds (`E217`).

**Not in 2.13** (decline as `inexpressible`): a **predicted chance of success** ("only if you are sure the grasp works", "if your chance of success
drops"); **a person's next move or need** ("if she is likely to step in", "before she needs it"); **the charge an action uses** (a press, a grasp:
only drives are forecast); **a forecast watched live** ("the moment you will not make it back, go back"); and a **plan checked with a model** first.

## Taught skills and learned checks

```text
do arm1 press part_1 version 2;                      // run version 2 of the press arm1 was taught
do arm1 press part_1;                                // run the version it uses now (the current one)
if approved arm1 press version 2 { ... } else { ... }
wait until approved arm2 press version 3 timeout 30 min else { fail "not approved"; }
measure scanbot1 label of shelf_3 using usual_check1 as l;     // a check the robot learned
```

A robot may have been **taught** a skill, by a person, outside the program: teaching, approving and learning are never done by a program.
The world list shows it, for a robot's action: `press (on an object, leaves it seated; taught by demonstration; versions: 1 taught 2026-11-30,
approved; 2 taught 2026-12-22 21:40, approved; current 1)`, and for a **learned check**, a sensor: `usual_check1 (on scanbot1, available; learned on:
shelf_3, shelf_4 (2026-12-16 to 2026-12-22); reports label: usual, unusual)`. A skill is the declared action of "Declared actions", with versions.

```rob
robolang 2.13;

task press_newest(robot r, object p) {
    goal { in_state p "seated"; }
    plan {
        if approved r press version 2 {
            do r press p version 2;
        } else {
            do r press p;
        }
    }
}
```

- **`version N` only when the request names or describes a version.** "Press with the version you were taught last night" or "with the version of
  2026-12-01": read the number from the list (its `taught` time, and the clock of the world for "last night") and write `do r press p version 2;`.
  **The number comes from the list**, never from a guess ("the new one" is the version the list says was taught last). When the request names
  none, **write no `version`**: "press part_1" runs the current version, even where the list shows two. Never add a version, not even the
  current one's number. "Do not use the new version until I have approved it" asks for the version you use now: write `do r press p;` (the
  current version's number runs the same press and is also right), and never a wait nobody asked for.
- **A version that is not approved never runs.** A `do` of a version the list shows as `not approved` fails when it is reached (`S278`) and
  nothing happens. A person may approve or withdraw an approval while the program runs: **`approved r ACTION version N`** is a condition, true
  while the version is approved, and it may stand in `if`, `wait until` (with a timeout and an `else` as always), `pre` and in the `where` of a
  `choose`. "Press with version 2 if it is approved, else with the version you use now" is `if approved r press version 2 { do r press p version 2; }
  else { do r press p; }`; "wait up to 30 minutes for the approval of version 3, then press with it" is a `wait until approved ... timeout ...`
  and then the `do`. It is not a goal, an interrupt or a mission `until` (`E342`), and the current version is always approved.
- **A version the list does not show** is `infeasible` (`S016`): decline with that category, never write a program with another version. A
  version is a whole number from 1 to 999 (`E341`).
- **A learned check is read as a label.** The list shows what it learned on and the labels it reports (`usual`, `unusual`); read it like any
  label, `measure r label of shelf_3 using usual_check1 as l;`, and compare with `==`: `if l == "unusual" { communicate r to "stock" with "..."; }`.
  "Tell stock what the check says" sends `l` as it is. **Never replace a learned check with a count and a number of your own**: a usual count
  nobody gave is an invented number (a count read the request also asks for may stay, and is never compared with a number nobody stated).
  Use the check the request names or describes, on the shelves **it learned on** (the list says which): another shelf gives no reading (`S239`), and
  a task that must read it with no fallback fails before anything moves (`S012`). A check that is `not available` fails the step (`S232`):
  when it cannot be read and the request names no fallback, the request is `infeasible`.
- **A taught skill in a task is simulation only**: `delegate` and `export-goal` refuse it (`X615`) and the ROS 2, Unitree G1 and Isaac OS
  backends refuse it before any other check. In a file of 2.12 or earlier `version` and `approved` are not words of the language
  (`E202`, `E204`).

**Not in 2.13** (decline as `inexpressible`): **teaching** a skill, **correcting** it or **copying** it to another robot ("learn this from my
demonstration", "copy the press to arm2", "use what you learned from the takeovers"), a **usual value nobody gave** ("alert me when the count is
not the usual" with no learned check in the list), a **macro**, a list of steps kept under a name ("teach the robot a skill called restock"), and a
list of which robots can do an action. A program reads what was taught; it never teaches.

## Clock readings

```text
measure r time as now;                     // the time of day when this step runs, in the world's zone
measure r elapsed as took;                 // the time since the task started
if now < 22:00 { ... } else { ... }        // a time is HH:MM or HH:MM:SS, 24-hour
if took >= 2 min { ... }                   // an elapsed time compares with a duration
wait until clock_time >= 23:00 timeout 90 min else { fail "23:00 did not come in time"; }
communicate r to "lead" with now;          // a time is sent as HH:MM:SS; an elapsed time as seconds, `37 s`
```

```rob
robolang 2.13;

task tote_if_open(robot r, object tote, location inb, location outb) {
    plan {
        measure r time as now;
        if now < 22:00 {
            goal { object_at tote outb; }
            move r to inb; grasp r tote; move r to outb; place r tote at outb;
        } else {
            communicate r to "lead" with "the shift is over";
            fail "the shift has ended";
        }
    }
}
```

The world list says when the task starts, on which weekday and in which zone: `clock: the task starts at 2026-11-17 Tuesday 21:30:00
(Europe/Prague)`, or `clock: none (this world has no clock)`; when the zone's clocks change within a week of the start it adds
`; the clocks go forward at 2027-03-28 02:00` (or `back`). The clock runs with the task: a `wait for 90 s` moves it
90 seconds on.

- **Reading the time.** `measure r time as now;` binds the time of day, `measure r elapsed as took;` the time since the
  task started. There is no `of` and no `using`: the clock is not an object and has no sensor. `r` is a robot of the
  task: use the robot that does the work or sends the message. It takes a handler like any step. "Tell the lead the time
  the scan finished" is `measure` right after the step it names, then `communicate ... with now;`. It is **never** a
  literal text: "the time" written as a string, a guessed `wait for`, or nothing at all does less than was asked.
- **A time literal** is `HH:MM` or `HH:MM:SS`, 24 hours, two digits each: `06:00`, `21:30`, `23:00:15`. **`24:00`, `9:30` and
  `5pm` are not times** (`E105`). Convert a 12-hour time yourself: 11 pm is `23:00`, 6 am is `06:00`, noon is `12:00`.
- **Comparing.** A time compares with a time (a literal or another time name) and an elapsed value with a duration
  (`90 s`, `2 min`, `500 ms`) or another elapsed name, with `<`, `<=`, `>`, `>=` only: `==` is `E320`, and the kinds
  never mix (`E319`: a time against `90 s`, a time against an elapsed value). "Only if it is before 21:30" is
  `now < 21:30`; "from 08:00 to 18:00" is `now >= 08:00 and now < 18:00`; "at 14:00 or later" is `>=`. A comparison
  stands in `if` and `wait until` only (`E321` in `pre` and `goal`), as for any measured value.
- **Waiting for a time.** `wait until clock_time >= 23:00 timeout 90 min else { ... }` reads the clock each time it looks;
  `clock_elapsed` does the same for elapsed time. They are words, not names: use them in `wait until` only (`E322`
  elsewhere: `measure` the time and compare the name). The timeout and the handler are required as for every wait
  (`E209`, `E316`). "At 11 pm send the cleaner" is a wait until 23:00 with a timeout (the time the request allows, in
  minutes: 2 hours are `120 min`), then the steps. A wait for a time ends at that exact time.
- **A wait that can time out.** "At 05:30, send tug1; wait up to 90 minutes for 05:30 and stop if it has not come" is one
  wait with the timeout the request gives and `fail` in the handler. Two robots waiting for one time are one wait,
  then both robots act.
- **A reading is exact** and is never unknown: the clock has no uncertainty.
- **The day.** A time literal with no day is that time **on the day the task starts**. To name another day, write the day in
  front of the time (see "Dates and days"): `tomorrow 06:00`, `monday 09:00`. A bare `HH:MM` is never "tomorrow": the clock may be
  past it already, or well before it.
- **A time that has already passed.** A wait for a time that is before the start of the task (`wait until clock_time >=
  09:00` when the task starts at 10:30) fails before anything moves (`S010`): "at 09:00" never silently means "now".
  If the request says "if it is already after 9, go now", write `measure` and `if`. A request that wants an action
  *before* a time that has already passed (the clock starts at 09:15 and the request says "before 08:00 today") or
  *between* times that have passed cannot be done in this world: decline it as `infeasible`, and do not write a program
  for it. The same for a wait whose timeout is shorter than the time left to wait (23:00 is 90 minutes after 21:30,
  and the request allows 10 minutes): decline it as `infeasible`.
- **No clock.** A `time` reading, or `clock_time` in a wait, fails when the world says `clock: none` (`S237`): decline
  the request as `infeasible` when it needs the time of day. `elapsed` needs no clock: "how long the job took" is a program
  even in a world with no clock.
- **How long.** An `elapsed` value is the time since the **task** started, never since another moment, so "how long the
  whole job took" is `measure r elapsed as took;` after the last step, and "how long the job has taken so far" is the same
  right where it is asked. Sent in a message, it is `37 s`. The time between two moments is a difference of two
  readings (see "Calculation and text").
- **Not in the language** (decline as `inexpressible`): repeating at a time inside a task ("every hour": a task runs once; a
  mission with a trigger and a bound repeats, see "Mission triggers" and "Dates and days"); another format for a time or a duration ("just
  HH:MM", "9:30 pm", minutes, a bare number of seconds in a message); a time zone in the request ("23:00 UTC"). Say
  that these cannot be represented. **"As soon as possible" asks for no clock:** it is a plain move.
- **Never in a delegated goal.** The clock cannot be in a goal; `delegate` does not delegate a plan that reads it, and
  the ROS 2 backend refuses `measure r time` and `measure r elapsed`.

## Declared actions

```text
do r open door;                     // the robot r does the action `open`, which its profile declares, on `door`
do r set fryer to 175 degC;         // an action that takes a value (a quantity with a unit, or a text)
do r open door else { fail "door stuck"; }
goal { in_state door "open"; }      // the result is checked, never assumed
```

```rob
robolang 2.13;

task restock(robot r, object closet, object kit, location ward, location store) {
    goal { in_state closet "open"; object_at kit ward; }
    plan {
        move r to store;
        do r open closet;
        grasp r kit;
        move r to ward;
        place r kit at ward;
    }
}
```

A robot can do more than the seven statements: open a door, set a temperature, print, lock, charge, dock. It can do
exactly the **actions its profile declares**, and the world list shows them for each robot, for example
`moxi1 (... can do: open (on an object, leaves it open); set (on a location, leaves it heating, takes a temperature))`.
An action is a **name**, not a keyword: write it exactly as the world lists it (`open_door` is not `open`).

- **When to write `do`.** The request asks a robot for something that is not moving, grasping, placing, inspecting,
  measuring, waiting or sending a message: "open the closet", "set the fryer to 175", "print the layout", "lock the
  container", "charge it", "dock it". Write `do r ACTION TARGET;`, with the robot, the action the world lists for it and
  **one** target: an object or a location, of the kind the world says the action acts on (`on an object` or
  `on a location`).
- **A value.** An action that "takes a temperature" (or a mass, a distance, a text) needs `to VALUE`, written as the
  request says it with its unit: `do r set fryer to 175 degC;` (`degC` and `K`, `g` and `kg`, `mm`, `cm` and `m`, or a
  string for a text). An action that takes no value takes none. The value is recorded and **never assumed reached**: if
  the request wants the oil at 175 before the next step, follow with a `measure` or a `wait until` on the reading
  ("Measured values"), with a timeout and a failure handler as always.
- **Always check the result.** A `do` is a request to the robot's own controller: the run records `requested`, and
  nothing more. State the result the request wants in `goal` with `in_state x "label"`, using the result label the
  world lists ("leaves it open" is `in_state door "open"`). A program with the `do` and no `in_state` verifies nothing,
  and a program with the `in_state` and no `do` fails its goal. Never replace an action with a `move`, an `inspect` or
  a `communicate`: that does less than was asked and every other check accepts it.
- **Add no action the request did not ask for.** A world may list actions the request does not mention (a closed door
  the task does not need, a printer that could print). Do not use them. A request to fetch something does not ask to
  open the door of the room.
- **The robot has to be at the target.** As for `grasp`, move the robot to the target location, or to the location of
  the target object, before the `do` (`S271`). A robot that holds the object is at it. There are no actions from afar.
- **A `do` is a step like the others.** It takes a failure handler (`else { ... }`), may stand in an `if` or in a
  handler, and a failed `do` changes nothing. `in_state` is a condition: use it in `pre`, `goal`, `if` and
  `wait until`, combined with `not`, `and`, `or`. It is true when the state is that label, false for another
  label, and **unknown** when the world gives the object or location no state, and unknown fails closed.
- **One target only.** An action has one object or one location. Handing something to a person, or an action with two
  targets, cannot be represented. Nor can an action that returns a value (running a self-test and reporting its result:
  that would be a `measure`, which needs a sensor), a reusable skill with a name ("teach the robot a skill called
  restock"), an action repeated until it works, or one triggered at a clock time. Say that these cannot be represented.
  A duration is not a value: "fry for 3 minutes" is a `do`, then `wait for 3 min`.
- **Charge and dock.** The state is on the charger or the dock, a location: `do r charge charger;`,
  `in_state charger "charging"`. The robot's own state (its battery) cannot be asked for.
- **Regions.** A `do` on a location counts as a target for a region limit, as a `move` does: the robot has to be there.
- **Infeasible, not inexpressible.** The language can say it and this world cannot do it. Decline with
  `"category": "infeasible"` when (1) the robot the request names does not list the action (`S006`), (2) the target is
  the wrong kind for the action, an action on an object given a location or the reverse (`S007`), (3) the request gives
  a value the action does not take, a value of the wrong kind (2 kg for a temperature) or none where one is needed
  (`S008`), or (4) the request needs a result no listed action of the robots leaves, such as "keep the door locked"
  when the robot can only open and close (`S009`). Do not write a program for these.
- **Never in a delegated goal.** `export-goal` and `delegate` refuse a goal with `in_state` (`X606`), and the ROS 2
  backend refuses `do` and `in_state`: Core carries no states.

## Conditions

| Atom | True when |
|---|---|
| `robot_ready r` | robot `r` is ready for physical actions |
| `region_clear c` | region `c` is clear |
| `object_exists o` | object `o` is present |
| `sensor_ok s` | sensor parameter `s` is available |
| `object_at o l` | object `o` is present, not held, and at location `l` |
| `robot_at r l` | robot `r` is at location `l` |
| `holding r o` | robot `r` holds object `o` |
| `in_state x "open"` | the state of object or location `x` is that label (see "Declared actions"; unknown when the world gives `x` no state) |
| `t < 60 degC`, `lot == "A"` | a measured value compares as stated (only in `if` and `wait until`; see "Measured values") |
| `now < 22:00`, `clock_time >= 23:00` | a time of day compares as stated (only in `if` and `wait until`; see "Clock readings") |
| `message_received "line" with "DOCKED"`, `message_received "nurse"` | a message with exactly that text (any message, with no `with`) has arrived on that channel from a sender the world allows (see "Incoming messages"); never in a `goal` |

Combine conditions with `not`, `and`, `or`, and parentheses:

```text
region_clear a or region_clear b;
not region_clear z;
(robot_ready r and region_clear c) or object_exists o;
```

`and` and `or` cannot be mixed at one level without parentheses. A condition is at most eight
levels deep. A fact the world does not state is unknown, and unknown is never treated as true.

## Preconditions, goals, and annotations

- `pre` conditions are checked once before the first step. If any is not true, the run stops and
  nothing moves. Use `pre` for "only if", "provided that", and "refuse to start unless". Use
  `wait until` for "wait for", "once it clears", and "when it is free".
- `goal` is the requested final state, checked after the plan. Every top-level goal condition must
  hold. State every requested end condition (`object_at`, `robot_at`, or `holding`) and nothing the
  request did not ask for. A held object is not `object_at` anywhere. A goal describes the outcome,
  not the steps.
- `@safety max_speed N m/s;` declares a linear limit and `@safety max_speed N rad/s;` an angular
  limit. The unit is required, each unit can appear once per task, and `N` must be above zero. Add a
  limit only when requested, converting units when needed (`30 cm/s` is `0.3 m/s`). A limit above a
  bound robot's declared maximum, or in a unit that robot does not declare, fails the simulation: decline such a
  request as infeasible instead of writing the limit (a robot that lists only `m/s` has no `rad/s` limit).
- `@safety no_go_region R;` and `@safety in_region R;` ask the robots to stay out of or inside a region while they
  move: see "Region limits".
- `@verify min_confidence 0.9;` (from 0 to 1) and `@verify max_age 5 s;` state how observations must
  support a Core goal. Use them only when requested.

## Region limits

```text
@safety no_go_region wet;    // every robot of the task stays out of region `wet`
@safety in_region lane;      // every robot of the task stays inside region `lane`
```

Both words go after `@safety`, name a `region` parameter, and are written before `pre`, `goal` and `plan`, in any
order with `max_speed`. Bind the parameter to the region of the world that the request names, by its exact ID.

```rob
robolang 2.13;

task to_lobby(robot r, location lobby, region wet) {
    @safety no_go_region wet;
    goal { robot_at r lobby; }
    plan { move r to lobby; }
}
```

- **When to write one.** The request says where a robot may or may not be *while it moves*: "keep it out of the
  hot zone", "never drive through the quay", "stay inside the lane the whole way", "it must not leave the field".
  Write one limit for each region the request names, of the kind it asks for (`no_go_region` for out,
  `in_region` for inside). A request that names two regions needs two limits; one that says "stay inside A and out of B"
  needs one of each.
- **Never drop a requested limit.** A `move` is a route, not a jump: a robot that "goes straight to the target" can
  still cross the region on the way. A program that reaches the goal without the limit the request asked for is
  a false program that every other check accepts; write the limit, or say that the request cannot be met.
- **Do not add one the request did not ask for.** A request to wait for a region to clear (`wait until region_clear`),
  or to do something only if a region is clear (`if region_clear`), is about the region's state, not about where the
  robot may be. A plain move needs no limit. Add a limit only for a named region, never for "busy areas",
  "crowded" or "dangerous" places that the request does not name.
- **The whole task.** A limit holds for every `move` of every robot of the task, on every path, recovery moves in
  failure handlers included. There is no limit on one step: a request that holds on one leg and not on another
  ("on the way to the hall stay out of the wet floor, but on the way back you may cross it") cannot be represented.
  Nor can a limit on a robot's arm or on what the arm swings over, or a force: those are not region
  limits. A distance kept from people is no region limit either: it is `@safety min_person_distance` (see "People nearby"). Say that they cannot be represented.
- **At most 8 limits per task, and a region is named once.** The same region twice, or as both `no_go_region` and
  `in_region`, is `E323`; a ninth limit is `E324`. The name must be a `region` parameter (`E303`, `E304`).
- **A request, not an enforcement.** RoboLang checks the limit against the world before the run and records it as
  checked, never as enforced. Keeping a robot out of a region is the job of the robot's planner and safety controller.
  The program does not plan a route around a region and needs no extra moves for it.
- **What the world says.** The world list may show, for a region, the locations it `contains`, and for a robot the
  region limits it `honours`. A region with no list of locations is not known to hold any, so nothing is concluded from
  it. A robot that does not honour a kind of limit cannot be asked to keep it. The run fails before anything moves
  (`S003`, `S004`, `S005`), and the request is **infeasible**: the language can say it, this world cannot do it. Decline
  with `"category": "infeasible"` when (1) a robot that must move does not honour the kind of limit asked (`S003`),
  (2) a location the robot must go to lies inside the region it must stay out of, or outside the region it must stay
  inside, where the world lists the region's locations (`S004`), (3) the robot starts there (`S005`), or (4) the request
  hands the job to the delegated Core executor: Core carries no region limits, so a task with one cannot be
  delegated.

## Missions

A **mission** runs tasks one after another. Every task run is a complete run with its own `pre`, limits, steps and goal; the
mission only decides whether to start the next one. It is written next to the tasks it runs, in the same file.

```text
mission NAME(type param, ...) {
    repeat at most 30 runs, for at most 90 min {     // a hard bound: a count, a duration, or both
        run TASK(param, param, ...);                 // one or more run lines, each a run of a task of the file
    } until region_clear cell;                       // `until` is optional; the repeat always ends with `;`
    on failure { stop; }                             // optional: stop (default), continue, or retry 3
}
```

```rob
robolang 2.13;

task round(robot r, location home, location far) {
    goal { robot_at r home; }
    plan { move r to far; wait for 5 s; move r to home; }
}

mission shuttle(robot r, location home, location far, region quay) {
    repeat at most 12 runs, for at most 480 min {
        run round(r, home, far);
    } until region_clear quay;
    on failure { continue; }
}
```

- **Parameters and `run`.** A mission has typed parameters like a task. `run round(r, home, far);` starts a run of a task of
  the file, with one parameter of the mission for each parameter of the task, in order and of the same type (`E326`
  for a task that is not in the file, a mission or the wrong number of arguments; `E303`, `E304` for the names and
  types). Bind the **mission's** parameters to world entities, as for a task. Several `run` lines may stand in one
  `repeat`: they run in order, then again, and each run counts towards the bound ("carry it there, then carry it back, 24
  carries in all" is two `run` lines and `at most 24 runs`).
- **Every repeat has a hard bound** (`E325` with none): `at most N runs` (1 to 1000), `for at most D` (a duration in `ms`,
  `s` or `min`: **no hours, 3 hours are `180 min`**), or an `until clock_time >= T` (a time of day, "until 22:00"), alone or
  with a count. **A time of day in `until` is the bound by itself:** "until 17:00" is `until clock_time >= 17:00;` with no
  `at most` count and no `for at most` duration added. Give exactly the bounds the request states: a count when it says "30 times", a duration when it says
  "for 2 hours", both when it says both, and never a count that was not asked for (a duration-only request is
  `for at most 120 min` with no `at most`).
- **`until`** takes the conditions of a `pre` (`region_clear r`, `object_at o l`, `robot_at`, `holding`, `object_exists`,
  `in_state`, `message_received "ops" with "SHIFT END"`, with `and`, `or`, `not`) over the mission's parameters, or a comparison with a live reading or the
  clock like `wait until` (`until temperature of pan using probe < 40 degC;`, `until clock_time >= 22:00;`). It is
  checked after each run, and the mission ends when it holds. A value that cannot be read, or a fact the world lacks,
  stops the mission (`S402`); the mission never goes on as if it were false. A `measure` name is not available in a
  mission (`E317`).
- **`on failure`** says what follows a run that failed. `stop;` (the default, when the request says nothing about
  failures) ends the mission as failed; `continue;` records the failed run and goes on with the next ("note it and go
  on", "do not stop the job"); `retry N;` runs the same task again, at most N more times, and the mission fails when
  they are used up ("run it again up to 12 more times"). Retries count against the bound.
- **A mission with no `repeat`** is one run, with `on failure { retry N; }`: "carry it, and if it fails, again, up to 12
  more times, then stop" is `run transfer(...);` and `on failure { retry 12; }`. It has exactly one `run` line.
- **Time.** All the runs share one world and one clock: an object stays where a run left it, a wait in a task advances
  the mission's time, and a world event is seen when the time reaches it. The duration is checked **before** each run
  and a run that has started is never cut: 10-minute runs in 3 hours are 18 runs. A task whose waits alone are longer than
  the duration cannot run even once, so the request is infeasible (`S401`): "12 rounds of 5 minutes within 30 minutes".
- **How it ends.** `completed` (the `until` holds, or the one run was done), `bounded` (a count or duration was reached),
  `failed` (a run failed under `stop`, retries were used up, every run failed under `continue`, or the `until` is
  unknown) or `stopped` (an operator stop or a lease end). A mission never claims more than its runs verified.
- **A robot never receives a mission:** the planner runs it, and each task run goes to the robot as an ordinary task.
- **More than 10 repeats, or repeating until something holds, is a mission.** "Up to 15 attempts", "until the door is
  open" or "until the fence is clear" is a `mission` with that bound and `until`: do not write it as one task with the
  steps or `if not ... { ... }` copied many times. Copies are only for a fixed count of 10 or fewer.
- **A fixed count needs no mission.** "Three round trips" is one task with the steps written out, a program (a mission
  with `at most 3 runs` is also accepted); "retry the grasp up to twice" is a failure handler (see "Failure handlers"):

```rob
robolang 2.13;

task three_round_trips(robot r, location a, location b) {
    goal { robot_at r a; }
    plan { move r to b; move r to a; move r to b; move r to a; move r to b; move r to a; }
}
```

- **Not in the language** (decline as `inexpressible`): **no bound** ("forever", "keep going", "until it works",
  "until I tell you to stop", "as long as it takes": do not invent one); **triggers that are not a time or a message**
  ("when the oven is hot": see "Mission triggers"; without a trigger a mission starts a run when the
  last one is done, and "wait 60 min" at the end of a task is a different request from "every hour on the hour");
  **nesting** (a loop inside a loop, a mission that runs a mission). **Choosing the next object** ("every
  part on the conveyor", "the next blank") is a mission that repeats a task that chooses `from objects at L`: each run
  chooses afresh, and a part that was moved is no longer a candidate (see "Choosing at run time"). A request whose count is
  small and fixed is **not** one of these: "three round trips" is one task with the steps repeated, and "retry the
  grasp up to twice" is a failure handler; neither is declined. A request that contradicts itself ("12 runs in all, and
  20 retries on top of the first") or cannot fit its own time is `infeasible`.

## Mission triggers

A mission starts its next run when the last one is done. A request that says **when each run starts**, at a time or on a message,
gives the `repeat` one **trigger**, written after its bounds and before the `{`.

```text
repeat every 60 min from 09:00 { run round(r, a, b); } until clock_time >= 13:00;                 // times
repeat at most 3 runs, on message_received "ops" with "GO" { run round(r, a, b); };               // messages
```

"Every hour from 09:00 until 13:00, send moxi1 on its round" is a program, not a decline:

```rob
robolang 2.13;

task round(robot r, location base, location ward, location lab) {
    goal { robot_at r base; }
    plan { move r to ward; move r to lab; move r to base; }
}

mission hourly_rounds(robot r, location base, location ward, location lab) {
    repeat every 60 min from 09:00 {
        run round(r, base, ward, lab);
    } until clock_time >= 13:00;
}
```

"Each time channel "ops" sends "GO", send moxi1 on its round. Do this 3 times." is the other form:

```rob
robolang 2.13;

task round(robot r, location base, location ward, location lab) {
    goal { robot_at r base; }
    plan { move r to ward; move r to lab; move r to base; }
}

mission on_go(robot r, location base, location ward, location lab) {
    repeat at most 3 runs, on message_received "ops" with "GO" {
        run round(r, base, ward, lab);
    };
}
```

- **`every D [from T]`** (a time trigger): a run starts at `T`, then every `D` after that. With no `from`, the first run starts when the
  mission starts ("every 20 minutes for 2 hours, starting now" is `every 20 min` and `for at most 120 min`). `D` is in `s`, `min` or `d`,
  at least `1 s`: **no hours**, an hour is `60 min`; `1 d` is a day (see "Dates and days"). `T` is a time of day, on the day the mission
  starts, or a day and a time (`from tomorrow 06:00`). Write the `from` the
  request states ("starting at 09:30" is `from 09:30`). **"On the hour"** is `every 60 min from` any whole hour at or before the first
  tick, such as the hour the world's clock is in (`from 09:00` for a clock at 09:50): the ticks are the same. A `from` that has already
  passed when the mission starts takes the next tick after the start, never a run now in its place. "Every hour" with no "on the hour"
  and no start time is `every 60 min` with no `from`.
- **`on message_received "CH" [with "TEXT"]`** (a message trigger): each message on the channel, with that text if the request gives
  one, that arrives **after the mission starts** starts one run. Copy the channel and the text exactly as the request gives them (see
  "Incoming messages": exact and case-sensitive, `with` left out for "any message", and only a listed sender counts). **Messages that
  arrive while a run is going are queued, in order**, and each starts one run when the previous one ends: none is lost and none is
  merged. A message before the mission starts is not one.
- **A trigger is never a bound.** The `repeat` still needs the bound the request states (`E325` with none): "every hour until 13:00"
  is `until clock_time >= 13:00;`, "for 3 hours" is `for at most 180 min`, "do this 3 times" is `at most 3 runs`, and a message
  trigger with only a count is accepted. "Every hour" with no end, "for as long as the hall is open", is a repeat with no bound: do not
  invent one, decline it as `inexpressible`. The duration counts the waiting between runs: "every 20 minutes for 2 hours" is 6 runs
  (at 0, 20, ... 100 minutes), and a tick at exactly 2 hours starts nothing.
- **When a run starts.** The mission waits idle between runs; the operator stop and a lease end still end it. The `until` is checked
  after each run **and** before each triggered start, so "until 13:00" never starts a run at 13:00; when it holds the mission is
  `completed`, also with no run. A mission whose count or duration is reached while it waits is `bounded`. A started run is never cut.
- **A run still going at the next tick is not cut.** That tick is skipped and recorded (`missed`), and the next run starts at the next
  tick after the run ends; there is no catch-up. A round longer than its period is still a program ("every 30 minutes, a round of 40
  minutes": runs at 10:00 and 11:00, the ticks at 10:30 and 11:30 missed).
- **A channel that says nothing is not an error.** A declared channel that sends no message in time leaves the mission `bounded` with no
  run: it is a program. A count with fewer messages than the count ends it `bounded` too.
- **A failed run** follows the failure policy (`stop` unless the request says otherwise); a trigger changes nothing about it. Several
  `run` lines take turns, one for each start. The record lists the time of each start and what started it (the tick, or the message
  with its channel, text and sender).
- **What the world says** decides what is infeasible: a message trigger on a channel the world does not list (`S011`, as for any
  message), a time trigger or a time of day in a world with `clock: none` (`S237`), a `from` that is not before the `until` ("every 30
  minutes from 14:00 until 12:00": `S403`), and a round that cannot fit the duration ("every 10 minutes for 20 minutes" with a round
  of 30 minutes: `S401`) are `infeasible`: say so. A `from` that is before the `until` but has already passed is not.
- **Do not replace a trigger, and do not add one.** "Every hour on the hour" is a trigger. **"Wait 60 minutes between rounds" is not**:
  it is a `wait for 60 min` at the end of the task, in a mission with `at most N runs` (or the steps written out), because the wait
  follows each run. "Each time it is back, send it out again, 5 rounds in all" is a plain mission with no trigger, and "at 10:30,
  send it out" is one `wait until clock_time >= 10:30 ...` and the task, with no mission. A mission with no trigger for a request that
  names the times, a `wait for` of the period at the end of the task, runs back to back, and a mission of message waits (a message
  during a run is then lost) are all another request.
- **Not in 2.13** (decline as `inexpressible`): **triggers on the robot's state or on objects**: "when the battery drops below 20 percent",
  "whenever a new crate appears" as a **start** of a run (a check at the start of each run is a different request, and an object that arrives is an
  object the world does not list); **no bound** ("every morning" with no last day is a repeat that never ends: do not invent an end). A trigger
  starts a run and never pre-empts one: acting "the moment" something happens **inside** a run is an **interrupt** (see "Interrupts").

## Incoming messages

A **message** is something another party sends to a robot's channel: a line controller saying `TUGGER DOCKED`, a nurse saying
`CONFIRMED`, a site saying `WIND CLEAR`. `message_received` is a **condition**, true once such a message has arrived.

```text
message_received "line" with "TUGGER DOCKED"     // a message with exactly that text
message_received "nurse"                         // any message at all on that channel
```

```rob
robolang 2.13;

task feed(robot r, object tote, location src, location handoff, location line) {
    goal { object_at tote line; }
    plan {
        move r to src; grasp r tote; move r to handoff;
        wait until message_received "line" with "TUGGER DOCKED" timeout 10 min else { fail "no dock signal"; }
        move r to line; place r tote at line;
    }
}
```

- **Where it stands.** In `wait until` ("wait for", "as soon as ... sends", "once ... confirms": **a message wait is
  `wait until message_received ...`, never a `wait for` of a guessed time, a `region_clear` or a `sensor_ok` in its place, and
  never left out**), in `if` ("only if ... has sent", with an `else`), in a mission's `until` ("until the line says SHIFT END"),
  and in `pre` (true only for a message that is there when the run starts: use a wait for a message that has to come). It
  combines with `and`, `or` and `not` like any condition (`message_received "a" or message_received "b"`). A wait needs the
  timeout the request gives (if it gives none, choose a generous one, such as `10 min`) and a handler, as every wait does
  (`E316`): without a way on, the handler is `fail`.
- **Copy the channel and the text exactly as the request gives them.** The text is exact and case-sensitive (spaces at either end do
  not count): `"go"`, `"GO NOW"` and `"GO"` are three different texts, and so are channels `pharmacy_west` and `pharmacy_east`.
  Never change a case, never make up a text, never use a channel the request does not name. There are no patterns: `with "READY"` is
  not "contains READY". A request that names a channel and no text ("until the nurse confirms", "once customs has sent a message,
  whatever it says") is `message_received "nurse"` with **no `with`**: any message. A request that names no channel ("until the port
  authority radios clearance") uses the channel the world lists for that party: the world shows each channel and who may send on it. If
  exactly one channel is meant, use it; if more than one could be and the request does not say which, ask (`clarify`).
- **Who may send is the world's, never the program's.** The world lists `channels: line (accepts messages from rl:agent:line-ctl)`
  and the messages it schedules (`a message "WIND CLEAR" arrives on channel site from rl:agent:site-ctl`). A message counts only if
  it arrives on that channel from a listed sender; any other message is ignored. There is no `from` in the program, and a robot of the
  task can be a listed sender ("until amr1 sends READY" with `rl:robot:amr1` on the channel).
- **When it counts.** A message counts once it has arrived at or after the start of the run, and stays counted for the rest of
  the run: "as soon as it says DOCKED", sent while the robot was still driving, is not missed. A wait ends when the message
  arrives (at once if it has), and a message at exactly the timeout counts. A channel that has had no message yet is false.
- **Never in a goal** (`E327`): a message is not an end state of the world. "The job is done only when the line has sent RECEIVED" is
  the end state in `goal` (`object_at tote line`) and, as the **last step of the plan**, `wait until message_received "line"
  with "RECEIVED" timeout 10 min else { fail "no confirmation"; }`: a program, not a decline.
- **A channel the world lists limits what the robot receives, never what it may send.** `communicate r to "lead" with "..."` may
  name any channel the request gives, whether or not the world's `channels` line lists it: the list says who may send on a channel
  to the robot (`message_received`), and a task that only sends needs no listed channel.
- **Not asked, not added.** A channel in the world list is not a request: a request that does not ask to wait for or check a message
  has none. `communicate r to "ops" with "done"` only sends: what a task sends is never a message it receives.
- **What the world says** decides what is infeasible, not inexpressible. Say `infeasible` when the world cannot give the message:
  the channel the request names is not listed (`S011`: nothing runs), the world says `channels: none (this world has no message
  service)` (every message condition is then unknown, so a wait only times out), the scheduled messages come from a sender the
  channel does not accept, only from look-alike texts (`release` is not `RELEASE`, `RELEASE NOW` is not either), or later than the
  time the request allows. When the request says what to do if the message does not come ("if it does not come, stop the job"), the
  program with that `fail` is right. With no way on given, and a message the world shows cannot come in time, it is `infeasible`.
- **Not in the language** (decline as `inexpressible`): **delivery** ("make sure it was delivered", "check the message got through":
  a task cannot see whether what it sent arrived, the transport does; a reply message from the other side is a message you can wait
  for); and **patterns** ("any message containing READY": do not replace it by one exact text). "Each time the line says READY" is not a
  wait: it is a mission trigger (see "Mission triggers").
- A task with a message condition is not delegated to a robot (`X608`): the planner runs it.

## Calculation and text

`let NAME = EXPRESSION;` binds a name to a value computed from the readings you already have. It reads nothing from the world
and has no failure handler. `let` is the first word of a statement and is not a reserved word. The name is new (`E318`) and is
visible after the `let` like a `measure` name (`E317` before it, or after an `if` branch it was made in). **A calculation is only
in a `let`:** an `if` or a `wait until` compares names and literals, so every computed value that decides something is recorded.

**Every example below shows only what its request states.** Read each value with `measure` first.

```rob
robolang 2.13;

task total_weight(robot r, object a, object b, sensor s, location l) {
    goal { robot_at r l; }
    plan {
        move r to l;
        measure r mass of a using s as wa;
        measure r mass of b using s as wb;
        let total = wa + wb;
        communicate r to "dock" with total;
    }
}
```

*"Weigh the two cases and tell channel dock their combined weight."* `communicate r to "dock" with total;` sends the value
itself (kind, number, unit and uncertainty), as for a reading. Sending `wa`, sending both readings, or a number you worked out
yourself is not what was asked.

- **Operators.** `+ - * /` and parentheses. `+` and `-` take two values of **one kind** (mass with mass, temperature with temperature,
  charge with charge, time with an elapsed time): `E319` for a mass and a temperature, a mass and a bare number, or a `label`.
  Units convert exactly (`kg` with `g`), the result is in **the left operand's unit** and is **signed**: `w - 1000 g` of a 1.2 kg
  reading is `0.2 kg`, `1000 g - w` is `-200 g`. Take the order from the request: "by how much it is over the limit" is `w - limit`.
  `*` and `/` take a plain number on one side: `(w1 + w2 + w3) / 3` is an average, `w * 2` is double, "half" is `/ 2`. The value keeps
  its kind and unit. Division is exact (nothing is rounded; at most 28 digits are shown). `/ 0` is `E305`. A bare number in a
  sum is a count's, so it is whole: `n + 3`. A `%` literal takes the kind of the other operand: `c - 20 %` of a charge is a charge.
- **Times.** `measure r time as t1;` reads the clock. `t2 - t1` of two times is an `elapsed` time (in seconds). A time plus or minus a
  duration is a time: `arrived + 120 min` for "two hours after it arrived". Two times cannot be added. A time carries its date, so
  the result may fall on the next day: `arrived + 180 min` is `00:30:00` when it arrived at 21:30. A message shows a time as `HH:MM:SS`;
  a request that also wants the day reads `measure r date` too (see "Dates and days").
- **Uncertainty.** A computed value carries an interval like a reading: a sum adds the uncertainties, a product by `2` doubles
  it, a `count` is exact. A comparison the interval cannot decide is unknown and fails closed (`S261`), so
  `if total > 12 kg { ... }` on `11.95 +- 0.1` fails the run, as for a reading. Do not shift a limit to make it decide.
- **Templates.** A message text may hold `{name}`: the value of a name, written as it is sent: its number and unit, **never its
  uncertainty**: `36 kg`, `55 degC`, `60 %`, a count as its number, a time as `HH:MM:SS`, an elapsed time as `120 s`. **The unit
  comes with the value: write `{w}`, never `{w} kg`** (that sends `14 kg kg`). The words around it are the request's words and
  nothing else is added: no rounding, no other unit. `{{` and `}}` are the braces themselves; a lone `}` or a name that is not a
  visible binding is `E334`.
- **What a message said.** `wait until message_received "ops" as note timeout 10 min else { fail "no message"; }` binds `note` to the
  text of the message that made the wait true (the first accepted one, as it arrived); `if message_received "ops" as note { ... }`
  binds it in the `then` branch. `as NAME` is only the whole condition of an `if` or a `wait until` (`E335`). The text is passed on
  in a template or alone (`communicate r to "lead" with "ops says: {note}";`, `... with note;`), never compared and never read as a
  number. A text with braces in it is passed on as it is. A request to wait for "any message" is `as NAME` with no `with`; a request
  to wait for one exact text takes no `as`.

```rob
robolang 2.13;

task pass_on(robot r, location home) {
    goal { robot_at r home; }
    plan {
        wait until message_received "ops" as note timeout 10 min else { fail "nothing from ops"; }
        communicate r to "lead" with "ops says: {note}";
    }
}
```

*"Wait up to 10 minutes for a message from ops, then tell channel lead 'ops says: ' followed by what it said; if none comes, stop the job as failed."*

- **Do not add one the request did not ask for.** "Tell the channel the weight" is a reading sent as a value, no `let` and no template.
  A fixed text that happens to hold a number ("tote_1 is a 4 kg tote") is a plain message, no reading. A comparison with a limit
  ("if it is over 12 kg") compares the reading, no difference. A wait for one exact text takes no `as`.
- **Checks.** A kind mix, a product of two readings or a lone `}` is a static error (`E319`, `E333`, `E334`), so validate before you answer.
  A request that needs a number the world cannot read (`S234`, `S231`) or a clock the world does not have (`S237`) is `infeasible`.
- A task that computes or builds text is not delegated to a robot, as for `measure`: the planner runs it.

**Not in 2.13** (decline as `inexpressible`): a **rate or a product of two readings** ("millimetres per second", a density: `/` and `*`
take a plain number, never a reading, and there are no compound units); **a total, an average or a maximum over a set known only at run
time** ("the heaviest tote on the conveyor", "all the loads weighed since the job started", a total accumulated over a mission's runs: a
name lives in one run); **a pattern** ("any message that contains READY": a match is exact, and an exact word in its place changes the
request); **a number read out of a text**; and **rounding or another format**
("rounded to a whole number", "in kilograms" where the reading is in grams: a template shows the value as it is).

## Dates and days

A time with no day is a time on the day the task starts. To name another day, write the day **in front of the time**: three forms,
counted from the day the task starts (for a mission, the day the mission starts).

```text
wait until clock_time >= tomorrow 06:00 timeout 1600 min else { fail "06:00 did not come"; }   // the day after the start day
wait until clock_time >= +4d 08:00 timeout 6000 min else { fail "too late"; }                    // 4 calendar days after the start day (0 to 366)
wait until clock_time >= friday 08:30 timeout 9000 min else { fail "too late"; }                 // monday ... sunday: the first one on or after the start day
measure r date as today;                   // the calendar date, in the world's zone: no `of`, no `using`
let due = today + 3 d;                     // a date plus a whole number of days is a date
if today == 2026-12-08 { ... }             // a date literal is YYYY-MM-DD; compare with <, <=, >, >=, ==, !=
communicate r to "lead" with "back on {due}";   // a date is sent as YYYY-MM-DD, a time as HH:MM:SS
```

**Every example below shows only what its request states.**

```rob
robolang 2.13;

task morning_run(robot r, location workshop) {
    goal { robot_at r workshop; }
    plan {
        wait until clock_time >= tomorrow 06:00 timeout 1600 min else { fail "06:00 did not come"; }
        move r to workshop;
    }
}
```

*"Tomorrow at 06:00, send tug1 to the workshop."* The bare `06:00` is **not** this request: on a clock that reads 04:30 it is in 90
minutes, on the same day, and the job runs a day early; a `wait for` of the gap the world shows is right on that clock only.

```rob
robolang 2.13;

task night_run(robot r, location stack_a, location stack_b, location gate) {
    goal { robot_at r gate; }
    plan {
        move r to stack_a;
        wait until clock_time >= tomorrow 00:30 timeout 180 min else { fail "00:30 did not come"; }
        move r to stack_b;
        move r to gate;
    }
}
```

*"Send tug1 to stack_a now, then on to stack_b at 00:30 tonight, and back to the gate."* Tonight's 00:30 is **tomorrow's** `00:30`
when the clock starts in the evening: a time before the start on the start day has already passed.

```rob
robolang 2.13;

task return_date(robot r, location home) {
    goal { robot_at r home; }
    plan {
        measure r date as today;
        let back = today + 10 d;
        communicate r to "lead" with "return on {back}";
    }
}
```

*"Tell channel lead 'return on' followed by the date ten days from now."* A date is read with `measure`, moved with `+ N d` (a whole
number of days, written as a literal) and sent as `YYYY-MM-DD`. A fixed text with a date you worked out is not what was asked.

```rob
robolang 2.13;

task round(robot r, location home, location far) {
    goal { robot_at r home; }
    plan { move r to far; wait for 5 min; move r to home; }
}

mission daily_for_a_week(robot r, location home, location far) {
    repeat for at most 7 d, every 1 d from tomorrow 06:00 { run round(r, home, far); };
}
```

*"Starting tomorrow, send spot1 on its round every morning at 06:00, for a week."* A daily schedule is a time trigger with the period
`1 d`; "for a week" is `for at most 7 d`, counted from the start of the mission. Never write a day as `1440 min` or a morning as a
count of runs.

- **The three day forms.** `tomorrow HH:MM`; `+Nd HH:MM` with N a whole number from 0 to 366 (`+0d` is the start day; N is calendar days);
  `monday` ... `sunday` followed by `HH:MM`, the **first such weekday on or after the start day**. A day form is a time literal: it stands in
  a `wait until clock_time`, in a comparison with a time name, in a `let`, and in `from` and `until` of a mission trigger. A day offset
  over 366 or one that is not whole is `E336`. The words `tomorrow`, the weekdays and `date` are recognised by position and are not reserved.
  Do not write a calendar date for a day the request gives as a word or an offset: a program should be right on any start day.
- **"Tonight" and "today".** "At 23:00 tonight" is a bare `23:00`; "at 00:30 tonight", "after midnight", "in the small hours" with an evening
  start is `tomorrow 00:30`. A time **equal to the start** has not passed.
- **A weekday that is today.** "On Monday at 09:00" on a Monday at 09:50 could mean today at 09:00 (gone) or next Monday: the world list shows
  the weekday and the time, so see which. **When the weekday is the start day and the time has passed, ask** (`"decision": "clarify"`, the
  question in `reason`, `entities` empty): do not guess today and do not guess next week. A program for it fails before anything moves
  (`S010`). If the request itself rules one out ("not next Monday", "of this week"), it is `infeasible` when that one has passed. A weekday that
  is not the start day, or a time on the start day that has not passed, is a program.
- **The wait is long.** A timeout is **at least as long as the wait the world shows** (`tomorrow 06:00` from 04:30 is 1530 minutes: `timeout 1600
  min`), and the world may start at another time, so give a timeout that covers the whole wait, never one that only fits the first morning; a
  timeout shorter than the wait fails the run (`S262`). The request's own limit on the wait is a different thing: if it is shorter than the wait
  the world shows, the request is `infeasible`.
- **`d` is a unit.** One day of 24 hours of elapsed time in a duration, a timeout or a bound (`wait for 1 d`, `timeout 2 d`, `for at most 7 d`).
  **Still no `h`:** hours are written in minutes. `+4d` in a time is four **calendar** days; they differ only across a clock change.
- **The date.** `measure r date as d;` reads the local calendar date (a world with `clock: none` fails, `S237`). A date compares with a date or a literal
  `2026-12-08` (a day that does not exist, such as `2026-02-30`, is `E336`) with `<`, `<=`, `>`, `>=`, `==` and `!=`; `d + 3 d` and `d - 3 d` are dates; two
  dates are not added, a date is not scaled or mixed with a time or a mass (`E319`). "The date three days from now" is a `measure`, a `let` and a template, as
  for any computed value. A request for the time **and** the date reads both: a time in a message is `HH:MM:SS`.
- **Midnight.** A time carries its date, so time arithmetic may cross midnight: from 22:30, `now + 240 min` is `02:30:00` of the next day, and a
  wait for `tomorrow 01:00` is a wait for that instant. No time reading fails at midnight (`S238` is for files before 2.7).
- **Daylight saving.** The world's zone decides local times. A local time that **does not exist** that day (the clocks go forward: 02:30 on the day
  they go from 02:00 to 03:00) **fails closed** before the run (`S240`): the request is `infeasible`, say so, and do not move the time. A local time
  that occurs **twice** (the clocks go back) is its first occurrence. The record shows each timed wait with its date and its UTC instant. The world
  list says when the clocks change if that is within a week of the start; a request that names a time in that hour is the one this is for.
- **Daily triggers.** `every 1 d from 06:00` starts a run at 06:00 local time each day, **also across a clock change**; `from tomorrow 06:00` starts
  the first one tomorrow: write it **only when the request says "starting tomorrow"**. "Every day at 06:00" is `from 06:00` (today's
  06:00 if it is still ahead). The bound is still required: `for at most 7 d` ("for a week"), `at most 5 runs`, or an `until` that names a day
  (`until clock_time >= friday 12:00`, `until clock_time >= +7d 00:00`; a weekday here counts from the start of the mission). A first tick that is
  not before the `until` is `infeasible` (`S403`). "Every morning" with **no last day** is a repeat with no bound: decline it as `inexpressible`;
  with an end ("every morning at 6 for the next week") it is a program.
- **What the world says** decides what is infeasible: a time or a date in a world with `clock: none` (`S237`), a weekday time that has passed
  with no way on (`S010`), a local time that does not exist (`S240`), a daily trigger whose first tick is past its `until` (`S403`), a wait the request
  allows less time for than it takes.
- **Do not replace a day, and do not add one.** A bare `HH:MM`, a guessed `wait for`, a daily trigger written as `every 1440 min`, a fixed date text, or the
  arrival time itself in place of a day the request names is a program that runs and does not do what was asked. A request that names no day ("at 23:00",
  "wait two hours", "every 30 minutes until noon") takes no `tomorrow`, no `date` and no `d`.
- **Never in a delegated goal.** A time or a date cannot be in a goal; `delegate` does not delegate a plan that reads the clock, and the ROS 2 backend
  refuses `measure r time` and `measure r date`.

**Not in 2.13** (decline as `inexpressible`): **calendars**: "every working day", "except holidays", "the first Monday of the month", "every public
holiday next year", months and years as units; **a time zone for one task** ("at 09:00 New York time": the world's zone is the only zone); and
**a repeat with no end** ("every morning" with no last day: every `repeat` has its bound). A request that needs one of these is declined; a
single run on a named day, or a daily trigger with a stated end, is not one of them.

## Robots at the same time

A `together` block runs **branches at the same time**, each branch for one robot, all starting at the instant the block starts. The block
ends when every branch has ended, and the plan goes on after it. It is a step: it stands wherever a step stands (in a plan, in an
`if` branch, in a handler, in a mission's task). Two to eight branches, joined with `and`.

**Every example below shows only what its request states.**

```rob
robolang 2.13;

task two_docks(robot a, robot b, location dock_a, location dock_b) {
    goal { robot_at a dock_a; robot_at b dock_b; }
    plan {
        together {
            move a to dock_a; wait for 3 min;
        } and {
            move b to dock_b; wait for 4 min;
        }
    }
}
```

*"Send tug1 to dock_a and wait 3 minutes there, while at the same time tug2 goes to dock_b and waits 4 minutes there."* Both branches
start at once, the block takes 4 minutes (the longer one), not 7. Written one after another the two robots would take 7 minutes: that is
not "at the same time".

```rob
robolang 2.13;

task pass_the_box(robot giver, robot taker, object box, location shelf, location bench, location bin) {
    goal { object_at box bin; }
    plan {
        together {
            move giver to shelf; grasp giver box; move giver to bench; wait for 1 min; place giver box at bench;
        } and {
            move taker to bench;
            wait until object_at box bench timeout 5 min else { fail "the box did not arrive"; }
            grasp taker box; move taker to bin; place taker box at bin;
        }
    }
}
```

*"Have arm1 take the box from the shelf to the bench, wait 1 minute and put it down; meanwhile arm2 goes to the bench, waits there for the box
to be there (at most 5 minutes), then carries it to the bin."* The second robot **waits for the world** that the first one changes: a handoff.

```rob
robolang 2.13;

task two_with_a_fallback(robot a, robot b, location far_a, location far_b) {
    goal { robot_at a far_a; robot_at b far_b; }
    plan {
        together {
            move a to far_a;
        } and {
            move b to far_b; wait for 2 min;
        } else {
            communicate a to "ops" with "one robot failed";
        }
    }
}
```

*"Send tug1 to far_a and, at the same time, tug2 to far_b and wait 2 minutes there. If either fails, tell channel ops 'one robot failed'."* The
`else { ... }` on the block runs after the branches have stopped, as the handler of any step does.

- **One robot per branch.** Every step of a branch names the **same** robot, and **no two branches name the same robot** (`E337`). A branch
  that has only a `wait` or only a `communicate` is allowed (a `communicate` names the robot that sends it, which no other branch may use). "Have
  digit1 carry one tote and, at the same time, carry another" needs the **same robot in two branches**: it is `infeasible` (one gripper, one object
  at a time), not a program; do not write the two carries one after another and call it "at the same time".
- **Time.** All branches start when the block starts. A `move`, a `grasp` and a `place` take no simulated time; only a `wait` does (so two robots that
  only move cannot be told apart from one after another, and a wait is how a robot's own time is written). The block ends when its **longest**
  branch ends, and the step after it starts then: `measure r time as t;` after the block, or a `wait`, sees that instant. Steps that start at the same
  instant run in the written order of the branches.
- **The world is shared and read live.** A branch may `wait until` something another branch changes (`robot_at`, `object_at`, `holding`,
  `region_clear`, a message, the clock) and goes on at the instant it becomes true, or fails when the `timeout` passes. That is how "when A is there,
  B starts" is written. **Write each robot's steps in its own branch**: do not put one robot's steps after another's in a single branch or before the
  block, and do not let one wait serve both: the branches must each act when their own event comes, whichever comes first.
- **An object is handed over, never shared.** Two branches may `grasp` or `place` the same object **only as a handoff**: in every branch except the
  first in written order that touches it, the first touch (a `grasp`, say) comes **after** a `wait until object_at OBJECT PLACE ...` that stands among
  that branch's own steps (not inside an `if`), or after one joined to others with `and`. Any other sharing is `E338` ("both pick up the same tote").
  At run time a `grasp` of an object another branch holds fails the step (`S263`) and stops the block.
- **A failure stops the others.** When a branch fails (a `fail`, a step that fails with no handler, a `wait until` that times out) the other branches
  **stop at their next step boundary**: a step or a wait that has started is never cut, so a branch in the middle of a `wait for 5 min` finishes it, then
  stops. A branch that has not started when another fails at the very first instant never starts. The block then fails, and an `else { ... }` on the
  block runs after the join; with none, the task fails as for any step. "If the lane is not clear in time, the whole job fails" is a `wait until ... timeout
  ... else { fail "..."; }` in a branch. A handler on a step **inside** a branch handles that step only; the block goes on.
- **Names are local to a branch.** A value a branch binds (`measure`, `choose`, `let`) is visible only in that branch (as in an `if` branch), not in another
  branch and not after the block: use it, or send it, inside the branch. Missions, triggers, messages, `measure`, `choose` and `let` all work in a
  branch.
- **No goal inside a branch, no `together` inside a branch.** The task's `goal` is checked after the block, as always (`E338`). More than 8 branches is
  `E338`; one branch is `E201`; an empty branch is `E208`.
- **Never delegated, never on a robot.** `delegate` and `export-goal` refuse a task with `together` (`X610`) and the ROS 2, Unitree G1 and Isaac OS backends
  refuse it: two robots started together need a start barrier that Core does not have. The block is for the simulation. In a file of 2.7 or earlier
  `together` is an unknown statement (`E203`).

**Not in 2.13** (decline as `inexpressible`): **two robots holding one object** ("lift the container together", "both hold the tote while a third drives":
force and a common frame are not in the language); **a start tolerance** ("both starting within 50 milliseconds"); **"whenever one stops, the other stops
too"** and any rule that stops a robot **the moment** another does (an interrupt: a failing branch stops the others only at their next step boundary); **a
different outcome for each robot's failure** ("if either digit fails the other must stop but the tugger goes on": one failure stops every other branch);
**a robot in two branches** is not inexpressible but `infeasible`, as above. A request that merely says "at the same time" of things that happen one after
the other is judged by what the program does: "first A, then B" is **sequential**, a program with no `together`; add `together` only when the request asks
for things at the same time, and never for "first ... then ...".

## People nearby

A person is **never an entity** of the world: nobody names a person, binds one or chooses one. People enter a program only as a **reading**: a sensor that
detects people reports **how far the nearest person is** from the robot. The world lists such a sensor with a `person_distance` and the range it covers
(`lidar_spot2 (on spot2, available; ...; person_distance in m +/- 0.1, detects people up to 10 m)`); it never says where people are. Read it as you read
any value, name the sensor the request names, and compare it with `<`, `<=`, `>` and `>=` in `m`, `cm` or `mm`.

**Every example below shows only what its request states.**

```rob
robolang 2.13;

task check_gate(robot r, location gate, location lobby, sensor lidar) {
    goal { robot_at r lobby; }
    plan {
        move r to gate;
        measure r person_distance using lidar as d;
        if d < 2 m {
            communicate r to "security" with "person at the gate";
        }
        move r to lobby;
    }
}
```

*"With spot2, drive to the gate and, if a person is within 2 metres of it (read it with lidar_spot2), tell channel security "person at the gate". Then drive back to the lobby."*
`measure r person_distance using lidar as d;` has **no `of`**: it is the robot's own surroundings, as `measure r time as t;` is. `d` is a distance in metres (`d < 200 cm`
and `d < 2000 mm` say the same as `d < 2 m`). It is the distance to the **nearest** person the sensor detects, **where the robot is at that instant**: a person near another
place is not read. With **nobody within the sensor's range** the reading is a **known value larger than the range**, not an unknown one: with a 10 m sensor `d > 3 m` is true and
`d < 3 m` is false, so "if nobody is within 3 metres" is decided.

```rob
robolang 2.13;

task wait_clear(robot r, location gate, location yard, sensor lidar) {
    goal { robot_at r yard; }
    plan {
        move r to gate;
        wait until person_distance r using lidar > 6 m timeout 8 min else {
            fail "someone stayed within 6 m";
        }
        move r to yard;
    }
}
```

*"With spot2, wait at the gate until nobody is within 6 metres of it (read it with lidar_spot2; wait at most 8 minutes), then drive to the yard. If someone is still that close after 8
minutes, stop the job as failed."* `person_distance r using lidar` with **no `measure`** is the **live form**: it reads again each time the wait looks, and is only for a `wait until` and a
mission's `until` (anywhere else it is `E322`: `measure` it first). A wait that times out fails the run, as any wait does.

```rob
robolang 2.13;

task go_to_yard(robot r, location yard) {
    @safety min_person_distance 1.5 m;
    goal { robot_at r yard; }
    plan { move r to yard; }
}
```

*"Send spot2 to the yard, keeping at least 1.5 metres away from any person on the way."* `@safety min_person_distance D;` is a **request to the robot's controller**, as a region limit is: the
robot must declare that it honours it (the world lists `honours min_person_distance`), otherwise the run fails before anything moves (`S003`: this is `infeasible`). **RoboLang never enforces
it**; it checks that the request was made, never that the robot kept it. `D` is at least 0.5 metres (`E339` below that: a smaller distance cannot be asked for). It is not a reading and it does not
make a program read a person: add a `measure` only when the request asks to look at the distance.

```rob
robolang 2.13;

task round(robot r, location far, location home) {
    goal { robot_at r home; }
    plan { move r to far; wait for 1 min; move r to home; }
}

mission patrol(robot r, location far, location home, sensor lidar) {
    repeat at most 5 runs {
        run round(r, far, home);
    } until person_distance r using lidar < 1 m;
    on failure { stop; }
}
```

*"With spot2, patrol: drive to the far end, wait 1 minute, drive back home, for at most 5 rounds. Stop as soon as a person is within 1 metre of it after a round (read it with lidar_spot2)."* A
mission's `until` is read **after each run**, at the place where the robot is then.

- **What the reading can be.** A reading is a distance with the sensor's **uncertainty** (a `+/-` in the world). If it is not clear which side of a limit the reading is on (a reading of 2.05 m, +/- 0.1, against
  2 m), the comparison is **unknown** and fails closed (`S261` in an `if`; a wait goes on waiting; a mission's `until` ends the mission failed, `S402`): do not widen the limit to make it pass. A limit **beyond
  the sensor's range** ("nobody within 50 metres" with a 10 m sensor) is unknown too whenever nobody is within the range: that request is `infeasible`.
- **A sensor that cannot read.** A sensor not listed as available fails the reading (`S232`); a sensor on another robot (`S231`) or one that does not list `person_distance` (`S234`) cannot be used. All three are shown in
  the world: a request that needs a robot with no sensor that detects people, or one that is not available, is `infeasible`, not a program with another sensor or a region in its place.
- **People are hidden.** The world never says whether anyone is near: decide only from what the program reads. "If someone is near" is a `measure` and an `if`; a program that leaves it out, or puts a region such as
  `no_go_region` or `region_clear` in its place, does not do what was asked (a region says nothing about a person).
- **Only what the request asks.** A request that only mentions a person in a message ("tell Ana the tote is ready") reads nobody: it is a plain `communicate`. Do not add a reading, a wait or a separation the request does not ask for.
- **Privacy.** No name, image, track or position of a person is represented or recorded: the run record holds only the distances read.
- **Never delegated, never on a robot.** `delegate` and `export-goal` refuse a task that reads or asks about people (`X611`) and the ROS 2, Unitree G1 and Isaac OS backends refuse it: no backend reports people yet. In a file of 2.8 or earlier
  `person_distance` is an unknown kind (`E217`), an unknown condition (`E204`) and an unknown `@safety` key (`E207`).

**Not in 2.13** (decline as `inexpressible`): **naming or identifying a person** ("hand it to Ana", "tell the person who called", "follow the visitor"); **choosing a person** ("go to the nearest person": a person is not a place);
**reacting the moment** someone comes close **during** a step ("stop the moment someone steps in": an interrupt); **a person's pose or intent** ("if the worker is about to reach for it": a prediction); **a separation from one particular
person**; and "avoid busy areas" with no distance or region named. A request that states a distance is a reading or a separation; one that does not is not.

## Force limits

A force enters RoboLang only as a **limit that the robot's controller keeps**: a program states the limit, the robot declares what it can honour, and a step that stopped at its limit
is a **failure**. RoboLang has **no force sensor and no real-time loop**: it never reads a force, never enforces one and never ramps one. The unit is the newton: `N` and `kN` (`0.05 kN` is `50 N`).
A force is **not a kind**: there is no `measure r force ...` (`E217`), and a force is never compared with a mass, a distance or any other dimension (`E319`). A limit is above zero (`E305`) and has a unit (`E206`).

**Every example below shows only what its request states.**

```rob
robolang 2.13;

task pick_up(robot r, object cup, location shelf, location table) {
    goal { object_at cup table; }
    plan {
        move r to shelf;
        grasp r cup with at most 8 N;
        move r to table;
        place r cup at table;
    }
}
```

*"With arm_x, pick the cup up from the shelf, gripping it with at most 8 newtons, and put it down on the table."* `grasp r o with at most F;` asks that the grip force is at most `F`. The clause goes
**after the object and before an `else`**. A grasp with no `with at most` has no limit: write one **only when the request states a force** ("gently" with no number, and a weight in kilograms, state none).

```rob
robolang 2.13;

task seat(robot r, object cap, location bench) {
    goal { in_state cap "seated"; }
    plan {
        move r to bench;
        do r press cap with at most 30 N else {
            fail "the cap did not seat";
        }
    }
}
```

*"With arm_x, go to the bench and press the cap in with at most 30 newtons. If it does not seat, stop the job as failed."* A declared action (see "Declared actions") may take a force limit:
`do r ACTION o with at most F;` (after its value, if it has one, and before an `else`). The world shows **which of a robot's actions take a limit** (`press (on an object, leaves it seated, takes a force limit)`);
a limit on any other action is refused before anything moves (`S015`). If the part needs more than the limit to seat, the action **stops at its limit and fails** (`S274` for a grip, `S275` for an action): the
state is not reached, the step is not a success and nothing is carried or reported as done. **An `else` handles that failure**, as it handles any failed step. Exactly at the limit holds.

```rob
robolang 2.13;

task go(robot r, location dock) {
    @safety max_contact_force 50 N;
    goal { robot_at r dock; }
    plan { move r to dock; }
}
```

*"Send amr_x to the dock and keep any contact force at or below 50 newtons on the way."* `@safety max_contact_force F;` is a **request to the robot's controller**, as a region limit is: every robot that
acts in the task (a `move`, `grasp`, `place` or `do`) must be shown as honouring it (the world lists `honours max_contact_force`), otherwise the run fails before anything moves (`S003`: this is `infeasible`).
**RoboLang never enforces it**: it checks that the request was made, never that the robot kept it. A task has at most one (`E306`). It does not make a program safe near a person or a part.

- **What is refused before the run** (`infeasible`, never handled by an `else`): a contact limit on a robot that does not honour it (`S003`); a grip limit **below the robot's smallest grip force**, or on a gripper
  that shows **no grip force range** (`S014`; a robot with no gripper cannot grasp at all, `S211`); a limit on an action that does not take one (`S015`). A limit **above** the robot's largest grip force is not refused. Check these in the world **before** writing: an action whose line does not say `takes a force limit` takes none, so a request that
  states a force for it is answered `cannot` / `infeasible`, never with a program that is then refused.
- **What fails in the run** (an `else` handles it): a grasp that cannot hold the object within the limit (`S274`), an action that stopped at its limit (`S275`). A step with **no limit** is never stopped.
- **Forces are hidden.** The world lists a robot's grip force range, what it honours and which actions take a limit; it **never says how much force an object needs**. Do not decide from the description: write the limit the request
  states, and the run tells.
- **Only what the request asks.** Never leave a stated force out (a plain `grasp`, `do` or `move` in its place), never invent a number, a unit or a limit the request does not state, and never put a region or a speed limit in place of a force.
- **Never delegated, never on a robot.** `delegate` and `export-goal` refuse a task that has a force limit (`X612`) and the ROS 2, Unitree G1 and Isaac OS backends refuse it before any motion: no backend keeps a force yet. In a
  file of 2.9 or earlier `with at most` after a `grasp` or a `do` is `E202`, `N` is an unknown unit (`E206`) and `max_contact_force` an unknown `@safety` key (`E207`).

**Not in 2.13** (decline as `inexpressible`): **reading a force** ("tell me the force it took", "if the force was above 30 N": a force is a limit, not a reading); **a force that changes over time** ("ramp up to 40 N over
10 seconds", compliance and impedance: a ramp is not a limit); **reacting to a slip, or "until it gives"** ("grip harder if it slips", "squeeze until it gives": a reading and a reaction inside a step); and
**a limit on one part of a person** ("be gentle with her left arm": a person is not an entity). A request that states a force as a limit is a program; one that asks to read, shape or react to it is not.

## Interrupts

```rob
robolang 2.13;

task round(robot r, location a, location b, location dock) {
    goal { robot_at r b; }
    interrupt when robot_charge r < 20 % {
        move r to dock;
    }
    plan {
        move r to a;
        move r to b;
    }
}
```

*"Send amr_x to A and then to B. If its battery drops below 20 percent, even in the middle of a move, send it to the dock."* An interrupt is a task clause,
after `goal` and before `plan` (at most 4 in a task: `E340`; one in any other place is `E208`): `interrupt when CONDITION { STEPS }`. The condition is anything a `wait until` can wait on: a message
(`message_received "CH" with "TEXT"`), the robot's charge (`robot_charge r < 20 %`), the nearest person (`person_distance r using lidar < 1 m`), the clock (`clock_time`), a region or a
state, joined with `not`, `and` and `or`. A value read once with `measure` never changes and cannot be watched, and `as NAME` is not allowed (`E335`).

- **What happens.** While the plan runs, the first instant the condition becomes true (the edge), the steps that are running are **cut**: a cut step is not done and changes nothing, except that a cut `move`
  leaves the robot **between places** (it is at no place). Then the interrupt's own steps run. A condition that is already true when the plan starts fires at once. An interrupt **never carries on with the next
  step of the plan by itself**.
- **Three endings.** `fail "...";` fails the run (`S262`). `resume;`, as the **last** step only (`E340` anywhere else), runs the whole cut step again from its beginning and then the plan carries on (with nothing
  cut, with the next step). Or the interrupt just **ends**: the run ends there and the task `goal` decides: it is a success if the goal holds, otherwise the run fails with `S276`. So the `goal` is what the request
  wants when the interrupt has done its work (a robot sent to the dock has a goal of being at the dock only when the request says so).
  When the request says where the robot goes in that case, the goal may name both places, so either ending succeeds:
  `goal { robot_at r g or robot_at r dock; }`.
- **Time.** A step takes time only where the world gives it a duration (`durations` in the world file); with none, a step takes no time and an interrupt can fire only between steps or at the start.
  A step runs from its start up to, but not including, its end: an event at the end instant is not a cut.
- **While one runs.** Every interrupt of the task is masked while an interrupt's steps run; an edge that comes then is lost. If two edges come at one instant, the first one written runs. The steps of an interrupt
  are those of a failure handler; a `wait until` in one needs its timeout and handler (`E316`). In a `together`, an interrupt cuts the running step of **every** branch. So "stop both robots" at a message or a reading is **one** interrupt in the task; what stays out is one robot
  stopping *because another robot stopped*. A mission's runs each start armed.
- **Unknown is never true.** A robot cut between places reads the people of the place it was moving to, as it does while moving, and an interrupt on a fact that can never be known is refused before the run
  (`S231`, `S232`, `S233` for a sensor, `S012` for the charge of a robot with no reading, `S011` for a channel the world does not list, `S237` for the clock).
- **An interrupt is not an emergency stop.** It is a **request handled by the task**: it takes as long as the controller takes, and RoboLang is never the only protection. Emergency stops and protective stops
  stay the robot's and the integrator's (ISO 10218, ISO 13850). Never present an interrupt as one.
- **Between steps is not an interrupt.** A check the request asks for **between steps** ("check the battery before each aisle", "if the battery is low, go to the dock first") is an `if` or a `wait until`.
  "Stop at once", "at any moment", "even in the middle of a move" and "the moment it happens" are interrupts. Write an interrupt only when the request asks for one, and never put a check between steps in
  its place when the request says in the middle.
- **Only what the request states.** Never invent a condition, an ending or an end state: if the request says only "stop", the body is `fail`; a body is never empty (`E208`).
- **Never delegated, never on a robot.** `delegate` and `export-goal` refuse a task that has an interrupt (`X613`) and the ROS 2, Unitree G1 and Isaac OS backends refuse it before any other check.
  In a file of 2.10 or earlier `interrupt` is not a clause (`E201`).

*"Send amr_x to A and then to B. If a person comes closer than 1 metre, wait 5 seconds and carry on."* is `interrupt when person_distance r using lidar < 1 m { wait for 5 s; resume; }`: the cut move runs again from
its beginning after the pause.

**Not in 2.13** (decline as `inexpressible`): **replanning** around what changed ("keep out of any area that becomes busy": a new route, not a cut); **one robot stopping because another stops** ("whenever one stops, the
other stops"); **force or slip read inside a step** ("squeeze until it gives", "grip harder if it slips"); a **joint fault** or a robot's own health ("if a joint reports a fault"); a **confidence** that drops
("if your chance of success drops below 80 percent"); and a **person's words** ("stop if she says it hurts").

## What symbolic simulation requires

- Every `move`, `grasp`, and `place` requires its robot to be ready. Robots can move to any declared
  location. A robot carrying an object takes it along.
- `grasp r o` requires `r` to have a gripper and hold nothing, and requires present object `o` to be
  at `r`'s current location. Move there first. A robot holds one object at a time: `place` it before the
  same robot grasps another, or before another robot grasps it (`E315`).
- `place r o at dst` requires `r` to hold `o` and be at `dst`. Move there first.
- `inspect r o using s` requires sensor `s` to be mounted on `r` and available. The object can be
  anywhere.
- `measure r k of o using s as NAME` requires `s` mounted on `r` and available, to measure `k`, the object present and, for a
  `contact` sensor, at `r`'s location (or held by `r`), and the object to have a value of that kind. `inspect`
  reads no value.
- `wait until C timeout T` checks `C` immediately and whenever the world changes during `T`. It
  fails if `C` is not true by the timeout, and its handler runs. Only waits advance simulated time.
- `do r ACTION TARGET` requires `r` to be ready, to list the action in the world, and to be at the target (a location, or the
  location of the object). It sets the state of the target to the result the action lists, records `requested` and
  changes nothing else. It takes no time.
- `grasp r o with at most F` and `do r ACTION o with at most F` are checked against what the world shows before anything moves (`S014`, `S015`), and the step fails
  (`S274`, `S275`) when the object needs more force than the limit; a step with no limit never fails for force (see "Force limits").
- `measure r time` and `measure r elapsed` read the world's clock, take no time and need no sensor; `wait until
  clock_time >= T` ends at the exact time `T`.
- `message_received "CH" with "TEXT"` is true once a message with exactly that text has arrived on channel `CH` from a
  sender the world lists for it, at or after the start of the run (see "Incoming messages"). The simulation applies the
  world's scheduled messages in time order, as it does events.
- `measure r charge` reads the charge the world gives robot `r` (any robot of the task), takes no time and needs no sensor; a robot the
  world shows with an unknown charge fails the step (`S239`). The charge changes only when the world's scheduled charge events
  say so: `do r charge charger` changes no reading.
- `communicate` records a message and changes no other state. A message a task sends is never a message it receives.
- A task can bind more than one robot. Outside a `together` block their steps run one after another in written order; inside
  one (see "Robots at the same time") each branch runs at the same time as the others.

Validation checks source structure, names, and types. World-specific capability and state failures
appear when the task is checked against a world or simulated. A run fails with `S261` when the
condition of an `if` is unknown, and with `S262` when it reaches a `fail`. Common source diagnostics
are:

| Code | Meaning |
|---|---|
| `E105` | a time of day that is not `HH:MM` or `HH:MM:SS` in 24-hour form (`24:00`, `9:30`, `21:60`) |
| `E201` | a handler after `wait for`, `communicate` or `fail` |
| `E202` | missing `;` |
| `E206` | missing or unknown unit, or a number in a comparison with no unit (`N` and `kN` are units from RoboLang 2.10) |
| `E208` | task blocks in the wrong order, an empty branch or handler, a `goal` block that is not first in a branch, or a `goal` block in a handler |
| `E212` | reserved word used as a name |
| `E214` | `and` and `or` mixed without parentheses |
| `E217` | a kind that is not `temperature`, `mass`, `distance`, `label`, `time`, `elapsed`, `charge` or (RoboLang 2.9) `person_distance` |
| `E216` | `if` statements and handlers nested more than 4 deep |
| `E303` | name is not a task parameter |
| `E304` | parameter used with the wrong type |
| `E307` | empty string (for example `fail ""`, or `message_received "ch" with ""`) |
| `E309` | a path has no `goal` condition and does not end in `fail` |
| `E313` | `fail` that is not the last statement of a branch or handler |
| `E315` | `grasp` of an object a robot still holds, or by a robot that still holds one: `place` it first |
| `E310` | quoted sensor name used instead of a sensor parameter |
| `E316` | `wait until` without a failure handler |
| `E317` | a name used as a value that is not a visible binding (before its `measure`, outside its branch or handler, a parameter) |
| `E318` | a binding named like a parameter or another binding (except a retry in the handler of its own `measure`) |
| `E319` | kinds that do not match: a charge against a unit that is not `%` or against another kind, a unit of another kind, a string against a quantity, a time against a duration or an elapsed value, a retry of another kind |
| `E320` | `==` or `!=` on a quantity, a time or an elapsed value, or ordering on a label |
| `E321` | a comparison in `pre` or `goal` |
| `E327` | a `message_received` in a `goal` (a message is not an end state: wait for it in the plan) |
| `S011` | a `message_received` names a channel that the world does not list (a world that lists channels): fails before anything moves |
| `E325` | a `repeat` with no hard bound (no count, duration or time of day to end at), or a count over its cap (1000 runs, 100 retries) |
| `E326` | a `run` of something that is not a task of the file (a mission, an unknown name), or with the wrong number of arguments |
| `S401` | a mission's task cannot fit its duration bound even once: its waits alone are longer |
| `S402` | a mission's `until` is unknown after a run: the mission stops |
| `E322` | a live reading, `clock_time` / `clock_elapsed` or `robot_charge` anywhere but the condition of a `wait until` (and a mission's `until` for `robot_charge`) |
| `E339` | a `@safety min_person_distance` under 0.5 m (RoboLang 2.9) |
| `S010` | `wait until clock_time >= T` where T (or a weekday's T on the start day) has already passed when the task starts |
| `S012` | a charge that is never known (the robot has none and no event gives it one), and the step has no fallback: fails before anything moves |
| `S013` | `wait until robot_charge r >= T` that no charge the world gives the robot can meet, and no fallback: fails before anything moves |
| `S239` | a charge reading of a robot the world gives no charge: unknown, fails closed |
| `S237` | a `time` reading and the world has no clock |
| `S238` | (files before 2.7) a `time` reading after the clock has reached the end of the day the task started on |
| `S240` | a local time that does not exist that day (the clocks go forward), or a zone this machine cannot read: fails closed before anything moves |
| `E336` | a day offset over 366 or not whole, or a date that does not exist (`2026-02-30`) |
| `S006` | a `do` names an action the robot does not list in the world |
| `S007` | the target of a `do` is an object where the action acts on a location, or the reverse |
| `S008` | a `do` gives a value the action does not take, no value where it takes one, or a value of the wrong kind |
| `S009` | the goal needs an `in_state` that no action of the task's robots leaves, and the world does not already hold |
| `S271` | `do`: the robot is not at the target location, or at the target object's location |
| `E323` | a region named by more than one region limit, or as both `no_go_region` and `in_region` |
| `E324` | more than 8 region limits in a task |
| `S003` | a robot that moves does not honour the kind of region limit, or (RoboLang 2.10) a robot that acts does not honour `max_contact_force` (its `honours` in the world) |
| `E305` | a division by zero (RoboLang 2.6), or (RoboLang 2.10) a force limit of zero |
| `E306` | a second `@safety max_contact_force` in one task (RoboLang 2.10) |
| `S014` | a grip limit below the robot's smallest grip force, or on a gripper with no grip force range: fails before anything moves (RoboLang 2.10) |
| `S015` | a force limit on a `do` whose action does not take one: fails before anything moves (RoboLang 2.10) |
| `E340` | more than 4 interrupts in a task, or a `resume` that is not the last step of an interrupt (RoboLang 2.11) |
| `S276` | an interrupt reached its end and the task goal does not hold (RoboLang 2.11) |
| `S274` | `grasp` with a limit: the object needs more grip force than the limit, nothing is held (RoboLang 2.10) |
| `S275` | `do` with a limit: the action stopped at its limit, the state is not reached (RoboLang 2.10) |
| `S004` | a target (a `move` or `place` location, or a `robot_at` goal) is inside a `no_go_region`, or outside an `in_region` whose locations the world lists |
| `S005` | a robot that moves starts inside a `no_go_region`, or outside an `in_region` whose locations the world lists |
| `S234` | `measure`: the sensor does not measure that kind |
| `S235` | `measure` with a `contact` sensor: the robot is not at the object |
| `S236` | `measure`: the object has no value of that kind |

## Complete example

This task waits for a cell (and stops if it does not clear in time), inspects a box, moves it, and
records completion. Its parameters still
need bindings to concrete world entities before simulation.

```rob
robolang 2.13;

task deliver(robot r, object box, location src, location dst, region cell, sensor camera) {
    @safety max_speed 0.5 m/s;
    pre { sensor_ok camera; }
    goal { object_at box dst; }
    plan {
        wait until region_clear cell timeout 20 s else {
            fail "the cell did not clear";
        }
        move r to src;
        inspect r box using camera;
        grasp r box;
        move r to dst;
        place r box at dst;
        communicate r to "fleet" with "DONE";
    }
}
```

This task chooses at run time. If the cell is clear when the job reaches the `if`, the box goes to
`a`; otherwise it goes to `b`. Each path has its own goal.

```rob
robolang 2.13;

task route(robot r, object box, location src, location a, location b, region cell) {
    plan {
        move r to src;
        grasp r box;
        if region_clear cell {
            goal { object_at box a; }
            move r to a;
            place r box at a;
        } else {
            goal { object_at box b; }
            move r to b;
            place r box at b;
        }
    }
}
```

This task retries a failed grasp once. If the second grasp also fails, it reports and stops.

```rob
robolang 2.13;

task fetch(robot r, object box, location src, location dst) {
    goal { object_at box dst; }
    plan {
        move r to src;
        grasp r box else {
            grasp r box else {
                communicate r to "ops" with "grasp failed";
                fail "grasp failed twice";
            }
        }
        move r to dst;
        place r box at dst;
    }
}
```

This task measures, compares and reports. The probe is a contact sensor, so the arm moves to the pan first. It sends the
reading to the "pass" channel, and moves the pan only if the reading is clearly below 60 degC. A borderline reading
(for example 59.8 degC with an uncertainty of 0.5) is unknown and fails the run (`S261`) instead of moving a pan that
may be too hot.

```rob
robolang 2.13;

task check_pan(robot r, object pan, sensor probe, location src, location dst) {
    goal { object_at pan dst; }
    plan {
        move r to src;
        measure r temperature of pan using probe as t else {
            communicate r to "pass" with "no reading";
            fail "no reading";
        }
        communicate r to "pass" with t;
        if t < 60 degC {
            grasp r pan;
            move r to dst;
            place r pan at dst;
        } else {
            fail "pan too hot";
        }
    }
}
```

`robolang validate` checks this source but does not execute it or establish that it is safe on a
physical robot. Hardware execution requires a separate robot-specific authorization and safety case.
