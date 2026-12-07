# RoboLang 2.7: dates and days

**Status:** front end, Task IR 1.14 (Mission IR 1.7 for a file with a mission), the simulation (run record 1.14, mission record
1.7), the refusals of the backends, and the IR reader complete in code. Taught in the language reference and the benchmark prompts at
the second L4 commit; the acceptance run on benchmark set 16 is the next step (L5), and until it meets the bounds 2.7 is not accepted.
Decision: [0053](decisions/0053-dates-and-days.md) (D1 to D12 and the 15 clarifications, approved 2026-12-07).
Grammar: [grammar-v2.7.ebnf](grammar-v2.7.ebnf). IR: [Task IR 1.14](ir-schema-v1.14.md) and [Mission IR 1.7](mission-ir-v1.0.md).
Simulation: [section 25](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.6](robolang-v2.6.md).

## 1. Version

`robolang 2.7;` selects 2.7. A file with this marker is read with the 2.6 rules plus day forms in time literals, the `date` kind with
its literals, and the unit `d`. A 2.6 front end rejects the marker with `E213`. Files with no marker or with `1.1` to `2.6` are read,
validated, compiled and run exactly as before, byte for byte; **in them a day word, a date literal and `d` are what they were**
(`E209`, `E201`, `E206`, `E217`, as before), and a time past midnight is `S238`.

**No new statement, one new kind (`date`), one new unit (`d`), three day forms, one date literal, three new codes, no reserved word and
no new field in the world file** (`clock.start` already carries a date, and `clock.zone` the zone). Core and goals are unchanged.

## 2. Day forms (D1, D9)

```rob
robolang 2.7;

task night_run(robot r, location dock, location lobby, location hall) {
    goal { robot_at r dock; }
    plan {
        wait until clock_time >= 23:00 timeout 180 min else { fail "23:00 did not come"; }
        move r to lobby;
        wait until clock_time >= tomorrow 01:00 timeout 180 min else { fail "01:00 did not come"; }
        move r to hall;
        move r to dock;
    }
}
```

A time literal may carry a day in front: `tomorrow HH:MM`, `+Nd HH:MM` (N a whole number from 0 to 366; `+0d` is the start day) or
`monday` to `sunday` followed by `HH:MM`. The day is counted from the **start day** of the task, which is the local date of the world's
`clock.start` (for a task run inside a mission, the day the run started on). A bare `HH:MM` is the start day, as in 1.9 (D1). `+Nd` is
N **calendar** days (clarification 6). A weekday is **the first one on or after the start day** (D2). The words are recognised by their
position (a day word before a time) and are **not reserved** (D9): `monday` is still a legal name for a binding.

A day form is allowed wherever a time literal is: in a `wait until clock_time`, in a comparison of a `time` binding, in a `let`, and
in `from` and `until` of a mission trigger.

## 3. Waits that have passed (D2, clarifications 14 and 15)

A wait for a time that is before the clock's start fails **before the run** with `S010` (0042 K3). With a day form: a weekday that is the
start day, whose time has passed, fails with `S010`; the request is ambiguous ("today" or "next week") and a model should `clarify`
rather than guess. A time **equal** to the start has not passed. `tomorrow` and `+Nd` (N at least 1) are never in the past.

## 4. The kind `date` (D3)

`measure r date as d;` reads the local calendar date of the world's clock (no `of ... using ...`, as `time`). A date compares with
`<`, `<=`, `>`, `>=`, `==` and `!=` (a date is exact) against a literal `YYYY-MM-DD` (a real calendar day, year 0001 to 9999: `E336`)
or another date. `date + N d` and `date - N d` are a date N whole days later or earlier, N a whole-number literal. A date is not
scaled, not added to a date, and not mixed with another kind (`E319`). A template renders a date `YYYY-MM-DD` and a `time` still
`HH:MM:SS` (clarification 2); a request that wants the day as well as the time reads `date` too.

## 5. The unit `d` (D4)

`d` is one day of **24 hours of elapsed time** in a duration, a timeout, a bound (`after`, `for at most`) and an `elapsed`. There is
still **no `h`**: a request in hours is written in minutes. `+Nd` in a time literal is a calendar day, and `d` in a duration is 24 h
(clarification 6); they differ only across a clock change.

## 6. Crossing midnight (D5)

Time arithmetic may cross midnight in 2.7: `23:00 + 120 min` is `tomorrow 01:00`. A `time` is an instant and carries its date, so
`let later = now + 2 h`-style results are never on the wrong day. `S238` stays for 1.9 to 2.6 files only. A reading of `time` in a 2.7
file never fails with `S238`.

## 7. Daylight saving (D6, D8)

Local times follow `clock.zone` (0042 T7) through the standard library's `zoneinfo`. A local time that **does not exist** that day (the
clocks go forward) fails closed with **`S240`**; so does a zone this machine cannot read. A local time that occurs **twice** (the clocks
go back) is its **first** occurrence. A static check of a wait with a day form runs with the world (`validate --world`, and before the
run), so `S240` and `S010` stop the run before it starts. A zone name that Python cannot find in the machine's database (Windows has none
without the `tzdata` package) is `S240`, and the message says so.

## 8. Missions (D7)

A trigger `every N d from TIME until ...` may use `d` in its period and a day form in `from`. An `until` may be a day form
(`until clock_time >= +7d 00:00`); a weekday in `until` counts from the **mission start**. A period in `d` is a **calendar** step:
a daily trigger keeps its local time across a clock change (clarification 6), where a period in `s` or `min` is elapsed time. Every
trigger still needs its bound (0041 M2): "every morning" with no end stays inexpressible (G-UNBOUNDED). `S403` covers a trigger whose
first tick, with its day, is not before the `until`. "For a week" is `7 d` from the mission start.

## 9. The record (D8)

Run record 1.14 and mission record 1.7: every timed wait, step start and end, and `time` or `date` reading carries its local date and
time and its UTC instant (`start_at`, `end_at`, `at`: `{ "local": "2026-11-30T09:50:00", "utc": "2026-11-30T08:50:00Z" }`); a trigger tick
and a missed run carry theirs, and `inputs.world_clock` has `start_utc`. A `time` reading is shown `YYYY-MM-DDTHH:MM:SS`. Records of
older sources are byte-identical to before.

## 10. What the model is shown (clarification 1)

The world list the benchmark gives a model (and `robolang world-list`-style text) writes the clock line with the weekday,
`2026-11-30 Monday 09:50:00 (Europe/Prague)`, and, when a daylight-saving change falls within a week of the start,
`the clocks go forward at 2026-11-29 02:00` (or `back`). A model needs this to choose `tomorrow` or a weekday, to see an S240 coming and
to give a timeout at least as long as the wait it names (clarification 4).

## 11. Static rules (`validate`)

1. A day offset is a whole number from 0 to 366 (`E336`); a weekday is one of `monday` to `sunday`.
2. A date literal is a real calendar date (`E336`).
3. `date` compares with a date only; `date +/- N d` takes a whole-number `d` literal; `date` in any other calculation is `E319`.
4. `d`, day forms and `date` are errors in a file below 2.7, with the errors those files already give (`E209`, `E201`, `E206`, `E217`).
5. `clock_time` rules of 1.9 still hold: a `clock_time` needs a world with a clock (`S237`).

## 12. Core, backends and approvals (D8)

Core, goals and region limits are unchanged and never hold a time or a date. The ROS 2 backend and the Unitree G1 backend refuse a
`time` or a `date` reading (`S510`; they have no wall clock). `delegate` refuses what it refused in 2.6.

## 13. What 2.7 cannot say (D11)

Declined as `inexpressible`: working days, holidays, "the first Monday of the month", months and years as units (**G-CALENDAR**);
a time zone for one task ("in New York time"; the world's `clock.zone` is the only zone: **G-CALENDAR**); repetition with no bound
("every morning", **G-UNBOUNDED**, 0041 M2); and everything 2.6 declined. A request for a day the world cannot give is `infeasible`
(`S237`, `S240`, `S010`).

## 14. Safety (D10)

**H32: a wrong day or a daylight-saving shift makes a robot act at the wrong time.** Controls: the zone is declared in the world; a
local time that does not exist fails closed (`S240`); a wait that has already passed fails before the run (`S010`); the record shows each
instant (D8); the approval (0038) names the trigger and its bound. See [safety-case-draft.md](../docs/safety-case-draft.md).

## 15. Readings the decision leaves to the build

0053 and its approved points decide the behaviour; these are the places where the build had to fix a detail they do not state (each is
tested in `tests/test_lang27.py`):

1. **`S403` and the first tick.** A trigger fails with `S403` when its `from` (resolved with its day) is not before its `until`
   (the 1.9/2.5 rule extended to days); a trigger whose `from` is earlier but whose first tick the period carries past the `until`
   simply runs no tick. Set 16 `p06`, path 4, is labelled "completed, no run".
2. **A `date` reading is exact** and has no uncertainty; `date == date` is two-valued.
3. **`date` arithmetic** moves a date by a whole number of days only; date minus date is not offered (a count of days is not asked for).
4. **A task inside a mission counts its days from its own run's start**, as a weekday in `until` counts from the mission start.
5. **A repeated local time** (fall back) is the first occurrence (`fold=0`); a time that is in a gap is `S240`, never shifted.
6. **A `time` in a template** is `HH:MM:SS` of the local clock (point 2); a time past midnight is still `HH:MM:SS`, so a message that
   needs the day sends `date` as well.
7. **Without a zone database** a zone other than `UTC` is `S240` with the message that names `tzdata` (Windows). No dependency is
   added; CI proves a database is present (`tests/test_lang27.py`).
8. **The `time` literal's day** is carried to the IR as `day` (a whole number, or the weekday name); `tomorrow` is `1`.
9. **Mission IR 1.7 and mission record 1.7** exist so that a 2.7 file with a mission has a version; the trigger gains `from_day` and a
   period unit `d`.
10. **Task IR `dated`.** An IR task read from schema 1.14 or later runs with the dated rules; 1.13 and earlier run with the old rules.

## 16. Diagnostics

| Code | Kind | Meaning |
|---|---|---|
| `E201`, `E206`, `E209`, `E217` | syntax | (existing) a day form, the unit `d` or the kind `date` in a file below 2.7 |
| `E319` | static | (existing) `date` mixed with another kind, scaled, or added to a date |
| **`E336`** | static | A day offset above 366 or not whole, a date literal that does not exist |
| `S010` | authorization | (existing) a wait for a time (or weekday time) that has already passed |
| `S237` | step | (existing) a clock reading in a world with no clock |
| `S238` | step | (existing, 1.9 to 2.6) a time past midnight |
| **`S240`** | step | A local time that does not exist that day (the clocks go forward), or a zone this machine cannot read |
| `S403` | mission | (existing) a trigger whose first tick is not before its `until` |
| `S510` | backend | (existing) a `time` or `date` reading on a backend with no clock |

In the IR reader the new form is **`I236`** (`E336`); `I112` for a day, `I125` for the reading `date` and `I117` for the unit `d` in an older schema. `E213` lists
`1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6 and 2.7`.

## 17. Compatibility

Nothing changes for 1.1 to 2.6 files, their IR, their run records or their world files. A 2.7 task is Task IR 1.14; a file with a
mission is Mission IR 1.7. World files 1.0 to 1.9 serve a 2.7 task as before.
