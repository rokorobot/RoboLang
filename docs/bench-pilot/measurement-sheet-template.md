# Measurement sheet (template): low-energy bench unit

**Template**, decision [0047](../../spec/decisions/0047-low-energy-bench-pilot.md) B8, delivery step 1. Part of the
commissioning record (safety case gap G5). Copy it per unit, fill in **measured** values (datasheet values are not
enough, B2), attach the photos, and sign. The SHA-256 of the completed, signed sheet goes into the cell configuration
(`measurement_sheet`, [authorization 0.2](../../spec/authorization-v0.2.md)). **Re-measure after any firmware or
configuration change**: a new sheet means a new hash and a new cell configuration.

## Identity

| Item | Value |
|---|---|
| Record ID (`measurement_sheet.record`) | |
| Robot model, serial number, servo IDs and firmware versions | |
| Controller interface (U2D2 / other) and its firmware | |
| Bench and cell ID | |
| Measured by, date | |
| Instruments (name, model, calibration date): bench supply meter, force gauge, scale, stopwatch or camera, ruler | |

## Measurements (limit from the signed bench safety case)

| # | What | Method | Limit | Measured | Pass |
|---|---|---|---|---|---|
| M1 | Supply voltage, and supply type (bench supply or protected battery) | Supply display and a multimeter at the robot's input | ≤ 12 V DC (E1, E10) | | |
| M2 | Current limit setting, and the lowest current at which every task of section 7 still runs | Supply setting; run the tasks at that limit | Lowest workable (E1) | | |
| M3 | Moving mass of the arm; heaviest payload used | Scale (arm off its base where possible, else datasheet plus a note) | ≤ 1.5 kg; ≤ 0.5 kg (E2) | | |
| M4 | Top speed at the tool, worst case of the section 7 tasks at full configured velocity | Video with a ruler in frame, or timed travel over a measured distance; three runs, the highest | ≤ 0.25 m/s (E3) | | |
| M5 | Fingertip force, gripper closing on the force gauge at its configured limit | Force gauge between the fingers; three closes, the highest | ≤ 20 N (E4) | | |
| M6 | Reach, and whether any pose reaches past the marked area or the bench edge | Ruler from the base axis; sweep the joint limits | ≤ 0.5 m; inside the area (E5) | | |
| M7 | Power-cut test: the switch cuts actuator power during motion; the arm goes limp; nothing restarts on its own | Cut during a slow move; restore power; confirm no motion until commanded | Works (E7) | | |
| M8 | Wireless off; wired link and isolated network | Inspect the configuration; scan for the robot's wireless | Off (E8) | | |
| M9 | Servo limits as stored in the servos: velocity, current/torque, position and temperature limits, per servo | Read back from the servos' memory after configuration (control table dump attached) | Consistent with M4, M5, M6 | | |
| M10 | Start-state deviation after the arm settles at the ready pose (for the site's `start_tolerance`) | Read the joint positions ten times after settling; largest deviation | Justifies the site's `start_tolerance` (default 0.01 rad) | | |

## Photos (attach)

The whole bench and its marked area; the robot with serial label; the power-cut switch in the operator's reach; the
supply settings; the force gauge reading (M5); the camera(s) and markers.

## Result

| Item | Value |
|---|---|
| Every row passes | yes / no |
| Notes, deviations | |
| SHA-256 of this completed sheet (computed after signing, over the file and its attachments' list) | |
| Signed by the owner, date | |
