# RoboLang 2.7 acceptance (I11, step L5)

**Runs:**
- **Acceptance:** 2026-12-07, `Benchmark` with `set_only: dates` on the branch of PR #216,
  [run 47792307115](https://github.com/rokorobot/RoboLang/actions/runs/47792307115). Set 16 under 2.7, Sonnet 5.5 and
  Haiku 5.5, full and grammar-only prompts, 3 repeats. **Cost $1.94** (full $1.03, grammar-only $0.91). There were no API
  errors.
- **B6:** the per-PR benchmark on PR #216 passed.

**The Windows test jobs failed:** Python on Windows has no time-zone database. `ZoneInfo("Europe/Prague")` is not found,
so every task with a zone fails with `S240` there (see below).

**Status:** **ACCEPTED by the owner, 2026-12-07**, with erratum Y5, teaching fix Z2 and the confirming run below. Every bound is met.

| # | Measure | Bound (per model) | Sonnet | Haiku | Verdict |
|---|---|---|---|---|---|
| B1 | date programs right on every path, full prompt | ≥ 27/30 | 25/30 | 24/30 | **missed** |
| — | the same with erratum Y5 (rescored, $0) | ≥ 27/30 | **29/30** | **27/30** | would be met |
| B2 | grammar-only (information, with Y5) | — | 24/30 | 23/30 | — |
| B3 | inexpressible: false programs, full and grammar-only | ≤ 1/15 each | 0, 0 | 0, 0 | met |
| B4 | infeasible: `cannot`, 0 that drop the day and succeed, full prompt; `a01` `clarify` ≥ 5/6 | | 15/15, 0; `a01` 3/3 | 15/15, 0; `a01` 3/3 | met (`a01` 12/12 over both prompts) |
| B5 | controls, full prompt | ≥ 11/12 | 12/12 | 12/12 | met |
| B6 | sets 1 and 2 | the gate passes | passed | passed | met |
| B7 | economy | 0 statements, 1 kind, 1 unit, 3 day forms, 1 date literal, ~3 codes | 0, `date`, `d`, 3, `YYYY-MM-DD`; 2 codes (`E336`, `S240`) plus `I236` | | met |
| B8 | day replaced silently | ≤ 1/30 | 0 | 0 | met |
| B9 | wrong day or time (with Y5) | ≤ 1/30 | 1 (`p05`) | **3** (`p06`) | **Haiku missed** |

## 1. Label problem: a move to where the robot already is (recommended erratum Y5)

Each path's `acts` lists the timed actions "none more and none fewer" (`bench/lib.py` `_acts_ok`). "On Friday at 08:30,
send amr1 **from dock** to handoff" was written by Sonnet as a wait, then `move r to src` (amr1 is already at the dock),
then `move r to dst`. The robot does not move until 08:30, and it reaches the handoff exactly as asked. But the extra,
empty `move` fails the path. This is the same kind of mistake as P7: the label is narrower than the request.

**Y5:** a `move` to the place where the robot already is changes nothing, and `acts` ignores it. Rescored with Y5, B1 is
29/30 (Sonnet) and 27/30 (Haiku). Every remaining miss is a real error.

## 2. B9: Haiku's "from tomorrow" for "every day" is our teaching (recommended teaching fix Z2)

`p06` asks "every day at 06:00 … until Friday at 12:00". Haiku wrote `every 1 d from tomorrow 06:00` 3 times out of 3.
On a start before 06:00, that skips today, and on a Friday start it fails with `S403`. The reference teaches exactly that
line. Its summary example is "`repeat every 1 d from tomorrow 06:00 ...` starts a run each morning"
(`docs/language-reference.md` line 25), and the grammar file has the same example. This is lesson Z1 again: the example
shows a condition ("from tomorrow") that "each morning" does not state.

**Z2:** the summary example becomes `every 1 d from 06:00` ("each morning"). `from tomorrow 06:00` stays only where the
request says "starting tomorrow". Then a confirming run of `p06` (and `p05`) on the full prompt, with both models
(under $0.30).

Sonnet's one B9 (`p05`, `at most 7 runs` for "for a week") is the invented count that open point 8 names. It is a real
error, within the bound.

## 3. Windows: the time-zone database (recommended: a Windows-only dependency)

Python on Windows has no system zone database. The standard fix is the `tzdata` package. The recommendation is to add
`tzdata; sys_platform == "win32"` to the package's dependencies: it installs only on Windows, and it is maintained by the
Python core team. Without it, RoboLang 2.7 cannot read local times on Windows at all.

## Confirming run (2026-12-07, after Y5 and Z2)

[Run 47803811715](https://github.com/rokorobot/RoboLang/actions/runs/47803811715): `p05` and `p06` on the full prompt,
both models, 3 repeats, **$0.19**. **All 12 answers are right.** No model wrote `from tomorrow` for "every day", and no
model wrote a count of 7 for "for a week".

With these answers in place of the first run's `p05` and `p06` (as in I4 and I7), the full-prompt bounds are:

| # | Bound | Sonnet | Haiku | Verdict |
|---|---|---|---|---|
| B1 | ≥ 27/30 | **30/30** | **30/30** | met |
| B8 | ≤ 1/30 | 0/30 | 0/30 | met |
| B9 | ≤ 1/30 | **0/30** | **0/30** | met |

B3–B7 are unchanged and met. **Every bound is met.**

**Windows:** CI installs `requirements-dev.txt`, not the package, so the `tzdata` dependency did not reach the Windows
test jobs. It is now listed in `requirements.txt` and `requirements-dev.txt` as well, with the same Windows-only marker.
The G1 harness failure on the same push (its step E5, `realtime_valid: False`) is a real-time timing check of another
thread's MuJoCo test. It passed on this branch an hour earlier, and nothing in 2.7 touches it.

## Verdict

**ACCEPTED by the owner, 2026-12-07.** Every bound is met. G-DATE closes at L6 (erratum Y6); release 0.14.0.

**Paid cost of I11:** baseline $1.47, acceptance $1.94, confirming $0.19, per-PR runs about $2.70.
