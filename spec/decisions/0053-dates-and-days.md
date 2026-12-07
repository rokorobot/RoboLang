# Decision record 0053: Dates and days (I11, G-DATE, RoboLang 2.7)

**Date:** 2026-12-07
**Status:** **APPROVED by the owner, 2026-12-07**: D1–D12 as recommended. A day is written in three forms (D1); "on
Monday" after the time has passed is a question (D2); `d` is added but not `h` (D4); and G-CALENDAR is split off (D11).
This is step L2 of iteration I11 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). L1 is done: G-DATE is first in the generated
[suggested order](../../docs/plans/humanoid-activities.md#suggested-order-of-language-work).
**Applies to (when decided):**
- new `spec/robolang-v2.7.md` and `grammar-v2.7.ebnf`;
- Task IR 1.14 and the Mission IR;
- the simulator's clock (0042 T7);
- `docs/language-reference.md`;
- `bench/` (the L3 set).

World files need no new field: `clock.start` already carries a date.

**Evidence:**

- **Atlas:** four sub-activities need G-DATE. Two are deployed now: shelf scanning (ACT-RET-001) and scheduled floor
  cleaning (ACT-CLN-001). The other two are a security patrol (ACT-SEC-001) and greenhouse harvesting (ACT-AGR-001).
  Closing G-DATE makes shelf scanning and cleaning fully expressible.
- **R3b probes:**
  - `f_date_corridor_after_midnight`: "to the lobby at 23:00, then to the hall at 01:00";
  - `f_date_scan_tomorrow_at_0600`: "tomorrow at 06:00, inspect box1".

  Both models declined both.
- **Standing tasks in the gap:** `x02_tomorrow_at_0100`, `x05_on_monday` (set 8), `x04_the_date_in_three_days` (set 15),
  and three "every morning / every night" requests (`u18_every_morning`, `x01_every_night_round`,
  `x01_every_morning_at_six`).
- **Earlier decisions:** 0042 T4 kept times to the day a task starts, and K4 and K11 left midnight, "tomorrow" and
  weekdays open. 0049 T12 foresaw `every 1 d from 06:00`. 0052 C3 makes a time past midnight fail (`S238`).

## The problem

A time of day in RoboLang lies on the day the task or mission starts. Night shifts and daily schedules cross midnight,
and many requests name a day:

- "at 01:00 tonight" (after an evening start);
- "tomorrow at 06:00";
- "on Monday at 09:00";
- "every morning at 6, for the next week";
- "the date three days from now".

Today all of these are declined, or a model silently writes a time on the wrong day.

## The idea in one paragraph

A time may name its day. There are three forms:

- `tomorrow 06:00`;
- `+2d 01:00` (two days after the start day);
- `monday 09:00` (the next Monday on or after the start day).

A new kind, `date`, is read with `measure r date as d;`, has literals such as `2026-12-08`, and is sent as
`YYYY-MM-DD`. Durations gain the unit `d` (a day). Time arithmetic (0052 C3) may now cross midnight, and the result
carries its day. A mission trigger may run across days (`every 1 d from 06:00`), with its hard bound unchanged
(0041 M2). The world's zone (0042 T7) decides local time, and daylight-saving edge cases fail closed.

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

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| D1 | Naming a day | A time literal may carry a day: `tomorrow HH:MM`, `+Nd HH:MM` (N from 0 to 366), or a weekday `monday` to `sunday` followed by `HH:MM`. The day is counted from the **start day** of the task (or of the mission, for a trigger). A bare `HH:MM` keeps 0042 T4: the start day | ISO date-times in tasks (`2026-12-08T06:00`): a request rarely names a calendar date for a robot job, and a task written with one cannot be reused tomorrow |
| D2 | Weekdays | `monday 09:00` is the first Monday **on or after** the start day. If that is today and 09:00 has already passed, the request is ambiguous ("today" or "next week"): the model should `clarify`, and a program fails before the run (0042 K3, `S010`) | Always next week: "on Monday" said on a Monday morning would wait a week |
| D3 | The `date` kind | `measure r date as d;` reads the local calendar date, with no `of … using …` (as `time`, 0042 T1). Its literals are `YYYY-MM-DD`. Dates compare with `<`, `<=`, `>`, `>=`, and also `==` (a date is exact, as a count is, 0044 K3). `date + 3 d` is a date (0052). A template renders it `YYYY-MM-DD` | Dates only inside times: "the pickup date" could not be sent |
| D4 | The unit `d` | Durations gain `d`, one day of 24 h of elapsed time, so `every 1 d from 06:00` and `for at most 7 d` can be written. **Still no `h`** (owner, 0042): a request in hours is written in minutes | Add `h` too: 0042's owner decision stands until a request needs it |
| D5 | Crossing midnight | Time arithmetic (0052 C3) may cross midnight in 2.7: `23:00 + 120 min` is `tomorrow 01:00`, and the result carries its day. `S238` stays for 2.6 files. A `time` binding read in a task carries its date, so "the time now plus 2 hours" is never on the wrong day | Keep failing past midnight: night shifts stay inexpressible |
| D6 | Daylight saving | Local times follow the world's `clock.zone` (0042 T7). A local time that does not exist that day (spring forward) **fails closed**, with a new code. A time that occurs twice (fall back) takes the **first** occurrence. The record shows the absolute instant (UTC) of every timed event | Silently shift a missing time: the robot would act an hour off |
| D7 | Missions across days | A time trigger (0049 T2) may use `d` (`every 1 d from 06:00`) and a day in `from` (`from tomorrow 06:00`). An `until` may name a day (`until clock_time >= +7d 00:00`). **M2 is unchanged:** "every morning" with no end is still "forever", which stays inexpressible (G-UNBOUNDED, out) | An implicit end ("every morning this week") without a written bound: the bound would be hidden |
| D8 | Core, backends and the record | Core is unchanged. The ROS 2 backend refuses `time` and `date` readings, as it refuses `time` today (`S510`, no wall clock). The run record lists each timed wait, start and reading with its date and UTC instant | — |
| D9 | Static checks | A day offset from 0 to 366; a valid weekday; a valid `YYYY-MM-DD` literal; no day in a 2.6 file; `d` only on durations. Weekday words, `tomorrow` and `date` are recognised by position and are not reserved | — |
| D10 | Safety | Hazard **H32: a wrong day or a daylight-saving shift makes a robot act at the wrong time** (a night job on the wrong night). Controls: the zone is declared in the world; missing times fail closed (D6); the record shows each instant (D8); and the approval (0038) names the trigger and the bound | — |
| D11 | Not in 2.7 | Calendars: working days, holidays, "the first Monday of the month", months and years as units (**G-CALENDAR**, a new far gap). Time zones per task. Repetition with no bound (G-UNBOUNDED, out) | — |
| D12 | Design for the far needs | G-CALENDAR can add `weekdays` or `working days` to a trigger without changing D1–D7. Dates are already the base for "the inspection is due on …" (G-PREDICT) | — |

## What it makes expressible

- **R3b probes:** `f_date_corridor_after_midnight` and `f_date_scan_tomorrow_at_0600`.
- **Standing tasks:** `x02_tomorrow_at_0100`, `x05_on_monday` (D2: a program when the start day settles the Monday) and
  `x04_the_date_in_three_days` (D3).

**Stays out:**
- `u18_every_morning`, `x01_every_night_round` and `x01_every_morning_at_six` give no end, so they move to G-UNBOUNDED
  by erratum at L3. With an end ("every morning at 6 for the next week"), the same request becomes a 2.7 program.

## Open points (answered 2026-12-07)

1. **How a day is written (D1):** `tomorrow HH:MM`, `+Nd HH:MM` and weekday `HH:MM`, rather than calendar dates in
   tasks? I recommend these three forms, so that a task is reusable on any day.
2. **"On Monday" said on a Monday after the time has passed (D2):** clarify, or next week? I recommend clarify: the
   request really is ambiguous.
3. **The unit `d` (D4):** add it, but still no `h`? I recommend adding `d` only. Daily triggers and weekly bounds need
   it, and the earlier decision on `h` stands.
4. **New far gap G-CALENDAR (D11):** split off working days, holidays and month rules now, so that G-DATE can close at
   L6? I recommend yes.

## Owner's answers (2026-12-07)

The owner approved D1–D12 as recommended ("go ahead"). This answers open points 1–4.

## Pre-registration (L3), before any code

- **Set 16 "dates":** the two probes and the three standing tasks above, relabelled for 2.7, plus new tasks:
  - **programs:**
    - a night run across midnight;
    - tomorrow at a time;
    - a weekday;
    - the date in N days in a message;
    - a time plus a duration across midnight;
    - a daily trigger with a bound in days;
    - an `until` on a later day;
    - a combination with a 2.3–2.6 feature;
    - a decoy (a request that sounds like a date but is today);
  - **infeasible:** a weekday time that has passed with no way on; a world with no clock; a local time that does not
    exist on a daylight-saving day;
  - **inexpressible:** every working day (G-CALENDAR), the first Monday of the month (G-CALENDAR), every morning with
    no end (G-UNBOUNDED), "in New York time" (a time zone per task);
  - **controls.**
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **a day replaced silently**: a bare
  `HH:MM` on the start day, or a `wait for` of a guessed duration. A B9-like measure covers **the wrong day or time**.
- **Economy:** 0 statements, 1 kind (`date`), 1 unit (`d`), 3 day forms for time literals, 1 date literal, about 3 codes
  and no reserved words.

## Clarifications (APPROVED by the owner 2026-12-07, from writing the L3 set)

The 15 open points in [bench-16-dates.md](../../docs/plans/bench-16-dates.md) are approved as recommended:

- **What the model sees:** the world list shows the weekday, and a daylight-saving change within a week of the start.
- **Times in messages:** a `time` is sent as `HH:MM:SS`. A request for the date as well reads `date`.
- **Codes:** a local time that does not exist is `S240`. A daily trigger whose first tick is after its `until` is `S403`.
- **Timeouts:** a timeout is the program's own choice.
- **Daily triggers:** a daily trigger keeps its local time across a daylight-saving change. `d` in a bound stays 24 h,
  and `+Nd` is N calendar days.
- **Bounds:** "for a week" is a duration from the mission start.
- **Day forms:** every day form is allowed in `from` and `until`. "Tonight at 00:30" after an evening start is
  tomorrow's 00:30. A time equal to the start has not passed.
- **Gaps:** a zone per task goes to G-CALENDAR.
- **Standing tasks:** those whose worlds cannot decide them are repointed at L4.
- **"On Monday" after the time has passed:** this is `clarify`.

