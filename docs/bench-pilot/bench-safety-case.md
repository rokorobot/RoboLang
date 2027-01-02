# Bench safety case: low-energy bench pilot — DRAFT, not signed

**Status:** DRAFT, 2026-11-29. Decision [0047](../../spec/decisions/0047-low-energy-bench-pilot.md) B9, delivery step 1.
**Not signed: physical mode stays disabled (`A731`).** The owner signs this case only after (1) checking the limit values
of section 3 against ISO/TS 15066 and ISO 10218-1 and lowering any that the standards put lower, and (2) a completed,
signed [measurement sheet](measurement-sheet-template.md) showing the unit inside every limit. Its version and SHA-256 then
go into the cell configuration (`safety_case`, [authorization 0.2](../../spec/authorization-v0.2.md)).

## 1. What this case covers

| Item | Value |
|---|---|
| Robot | ROBOTIS OpenManipulator-X (0047 section 5), **one unit**, serial numbers in the measurement sheet |
| Cell | One bench, named in the cell configuration (B3). Marked work area; nothing within reach off the bench edge |
| People | The operator only, who grants every run and stays within reach of the power cut (B4, B5). Nobody else within reach during a run; no children or pets in the room |
| Runs | Never unattended. Each run approved (IR hash) and granted on its own (0038 P2, P4) |
| Tasks | Those of 0047 section 7 that pass in Gazebo, unchanged |
| Not covered | Industrial arms, cobots, humanoids, mobile robots, tools; any second unit or bench (each is a new cell configuration and measurement sheet) |

## 2. The claim

> **The bench is low-energy by its hardware.** Even if every RoboLang component, AI model and network misbehaves, the
> robot cannot exceed the limits of section 3, and the operator can cut actuator power at any moment by a switch that
> does not depend on software.

This rests on the [safety case draft](../safety-case-draft.md) claim C1: RoboLang carries no safety function. Here the
safety function is the hardware's own energy, the servos' stored limits, and the power cut.

## 3. The limits (0047 section 3; values to be checked against the standards before signing)

| # | Limit | Value | Enforced by | Measured in sheet |
|---|---|---|---|---|
| E1 | Actuator power | ≤ 12 V DC, current-limited bench supply at the lowest current the robot runs at (or a protected battery pack) | The supply | M1, M2 |
| E2 | Moving mass, payload | Arm ≤ 1.5 kg moving; payload ≤ 0.5 kg | The hardware | M3 |
| E3 | Speed | ≤ 0.25 m/s at the tool | Servo velocity limits stored in the servos | M4, M9 |
| E4 | Gripper force | ≤ 20 N at the fingertips | Gripper servo current/torque limit | M5, M9 |
| E5 | Reach | ≤ 0.5 m; cannot reach past the marked area or off the bench edge | Placement and servo position limits | M6 |
| E6 | Kind of robot | Desktop arm only; no tools | Selection | Photos |
| E7 | Power cut | Hardware switch, independent of software, within the operator's reach, **tested at the start of every session** | The switch | M7, session log |
| E8 | Wireless | Off; USB (U2D2) or wired Ethernet on an isolated network; firmware recorded | Configuration | M8 |
| E9 | People | Operator present, safety glasses within reach | Procedure | Session log |
| E10 | Batteries | Bench supply preferred; battery rules if used | Procedure | M1 |

## 4. Hazards at bench scale and their controls

Hazard IDs are those of the [safety case draft](../safety-case-draft.md), section 2.

| Hazard | At bench scale | Controls |
|---|---|---|
| H05 Excess speed or force | Bounded by E1, E3, E4 whatever the task or software does | Servo limits (M9); RoboLang refuses a task above the measured speed (0047 B10) |
| H06 Collision with a person | A touch, not an injury, within E2–E4 | E5, B4, E9 |
| Pinching | Fingers in the gripper or a joint | E4; hands out of reach during a run |
| Runaway motion | A bug keeps it moving | RoboLang's stop (0038 P7), grant expiry, power cut E7 |
| H07 Jump at the start of a motion | A start state differing from the plan | Start tolerance 0.01 rad unless commissioning justifies more (site setting, #203) |
| H18 Stop recorded but not done | — | Stop confirmed from the servos' own position readings |
| Fire | Battery, or a stalled servo overheating | E1 current limit, E10; servo overheat shutdown; never left powered and unattended |
| H08 Dropped load | Power cut or fault drops the object | E2; foam blocks in the first sessions |
| Falls | Robot or object off the bench | E5; robot clamped or screwed to the bench |
| H26 Compromised wireless | Someone else commands the robot | E8 |
| H01, H02 Wrong or partial task | The task does other than intended | Task approval of the IR hash (0038 P4); the limits make a wrong task harmless, not correct |
| H03 Wrong object or place | Site file maps an ID to the wrong thing | Commissioning checks of the site file and cameras (`backends/ros2/bench_pilot/check_commissioning.py`, G5, built in 0047 step 3) |
| H10 False success | Misread marker, calibration drift | Camera calibration at commissioning; operator's photo as oracle in the acceptance (0047 section 7) |

## 5. Stop rule (0047 section 7)

Any measured breach of a section 3 limit, any injury however small, or any motion after a stop **ends the pilot**.
Nothing resumes without a new decision by the owner. A firmware or configuration change of the robot means a new
measurement sheet before the next session.

## 6. Signature (after the standards check and a completed measurement sheet)

| Item | Value |
|---|---|
| Case version | 0.1 |
| Standards check done (ISO/TS 15066, ISO 10218-1), values changed | |
| Measurement sheet record and SHA-256 | |
| Signed by the owner, date | |
