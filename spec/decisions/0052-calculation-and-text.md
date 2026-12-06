# Decision record 0052: Calculation and text built from values (I10, G-CALC, RoboLang 2.6)

**Date:** 2026-12-06
**Status:** **APPROVED by the owner, 2026-12-06**: C1–C12 as recommended. Expressions appear only in `let` (C1),
messages may be templates (C5), `message_received … as NAME` is included (C6), and G-PATTERN is split off (C7). This is
step L2 of iteration I10 in the
[language roadmap](../../docs/LANGUAGE_ROADMAP.md). L1 is done: G-CALC is first in the generated
[suggested order](../../docs/plans/humanoid-activities.md#suggested-order-of-language-work).
**Applies to (when decided):**
- new `spec/robolang-v2.6.md` and `grammar-v2.6.ebnf`;
- Task IR 1.13;
- the simulator and the run record;
- `docs/language-reference.md`;
- `bench/` (the L3 set).

Core, goals and world files are unchanged.

**Evidence:**

- **Atlas:** four sub-activities need G-CALC. Two of them are deployed now: tote handling (ACT-LOG-001) and trailer
  unloading (ACT-LOG-002). The other two are inspection that learns the facility (ACT-INSP-002) and laundry folding
  (ACT-HOME-001). Once G-CALC is closed, both deployed ones are fully expressible.
- **R3 probes:**
  - `f_calc_total_weight`: "tell the lead their total weight";
  - `f_calc_over_limit`: "by how many kilograms it is over the 20 kg limit";
  - `f_calc_text_line`: "send one message that reads case_2 weighs <the weight> kg".

  Both models declined all three.
- **Standing tasks in the gap (11):** among them `x01_average`, `x04_average_fill`, `x02_formatted`,
  `x03_time_between_scans`, `x04_pickup_two_hours_later`, `x05_cooling_time`, `x03_forward_the_order_number` and
  `x04_any_message_containing_ready`.
- **Earlier decisions** each left this open:
  - 0036 V1 and V8: no arithmetic, and no text built from values;
  - 0042 T11 and K7–K8: times;
  - 0043 S10–S11: message content as a value;
  - 0044 K8: arithmetic on readings.

## The problem

RoboLang reads values (1.6, 1.9, 2.2, 2.4), compares them and sends one of them. It cannot:

- **compute** with them: a sum, a difference, an average, or the time between two scans;
- **say** a value inside a sentence;
- **pass on** what a message said.

These requests must be declined today, or a model sends one raw reading and calls it the answer.

## The idea in one paragraph

One new statement computes a value: `let NAME = EXPRESSION;`.

- It binds a new name, as `measure` does. The record shows the value and how it was computed.
- An expression adds or subtracts values of **one kind** (units convert exactly), and scales by a plain number.
  An average is `(a + b) / 2`.
- Times subtract to an elapsed time, and a time plus a duration is a time.
- Uncertainty is carried through, so a computed value near a threshold is still unknown, and fails closed.
- A message may be a **template**: `"case_2 weighs {w}"` puts a binding into the text, with its unit.
- A received message may bind its text (`as order`), so that it can be passed on.

Goals never hold computed values, as they never hold readings (0036).

```rob
robolang 2.6;

task weigh_two(robot r, object a, object b, sensor scale) {
    goal { object_exists a; }
    plan {
        measure r mass of a using scale as wa;
        measure r mass of b using scale as wb;
        let total = wa + wb;
        communicate r to "lead" with "tote_1 and tote_2 weigh {total} together";
    }
}
```

## Decisions (recommended option first)

| # | Question | Recommended | Alternatives considered |
|---|---|---|---|
| C1 | Construct | A statement `let NAME = EXPRESSION;` that binds a new name, like `measure`. Expressions appear **only** in `let`. `if`, `wait until` and messages use names and literals as today. `let` is recognised by its position and is not reserved | Expressions anywhere (`if wa + wb > 20 kg`): shorter, but the record could not show the computed value that decided |
| C2 | Arithmetic | `+` and `-` between values of the **same kind** (`mass`, `fill`, `pressure`, `count`, `charge`, `elapsed`…), with exact unit conversion (`kg` with `g`). `*` and `/` only by a plain number literal ("half", "the average of two"). Parentheses allowed. Mixing kinds is `E319`, and dividing by 0 is a static error | Products of two readings (density, a rate): units would compound, and no near request needs them. Kept out (C12) |
| C3 | Times | `t2 - t1` of two `time` readings is an `elapsed`. `t + 120 min` is a `time` on the same day (0042 T4); a result past midnight fails the step (fails closed, as `S238`). `elapsed` values add and subtract | Dates: G-DATE |
| C4 | Uncertainty | Interval arithmetic: the uncertainty of a sum or difference is the sum of the uncertainties, and scaling scales it. A `count` stays exact. A comparison of a computed value that the interval cannot decide is unknown, and fails closed (0036 V7) | Drop the uncertainty of a computed value: "over the limit" could be claimed on a reading that cannot tell |
| C5 | Text | A message may be a template: `"Pan 1 is at {t}, ready"`. Each `{name}` is a binding (a reading, a `let`, a charge, a time), rendered as a sent value is today: with its unit (0036 V13); a time as `HH:MM:SS`; an elapsed time in `s`. `{{` is a literal brace. An unknown name is a static error | Concatenation with `+`: one operator would mean two things |
| C6 | Message content | `message_received "CH" as NAME` binds the text of the message that made the condition true. It is used in a `wait until` and in an `if`, as 0043 S11 foresaw. The text is only ever passed on in a template: it is never parsed into a number | Parse numbers out of messages: patterns and units in free text, which is G-PATTERN |
| C7 | Patterns | "Any message that **contains** READY" stays out, because 0043 S3 keeps matches exact to avoid accidental ones. This is a new far gap, **G-PATTERN** | `with containing "READY"`: one word, but the accidental-match risk S3 rejected |
| C8 | Goals, Core and backends | **Unchanged.** Goals never hold bindings. A task that computes still holds readings, so `delegate` and the ROS 2 backend refuse it as they refuse `measure` (`S509`). A task that computes only from message content or times follows the existing rules for those | — |
| C9 | The record | Each `let` is a step in the run record, with its expression, its inputs, the value with its unit and uncertainty, and whether it is known. Each sent template is recorded with its rendered text | — |
| C10 | Static checks | The kinds of the operands (`E319`), the names in templates (new code), division by a zero literal, and a `let` that rebinds a name (`E318`). As for any binding, a `let` that a branch makes is not visible after the branch | — |
| C11 | Safety | Hazard **H31: a computed value with a wrong unit or sign makes a robot act on a wrong number** ("over the limit" is reversed). Controls: kinds and units are checked statically (C2); uncertainty is carried (C4); the record shows the inputs and the result (C9); goals and region limits never use computed values | — |
| C12 | Not in 2.6 | Products and quotients of two readings (rates, densities); minimum, maximum or sum over a run-time set (G-EACH); accumulating over a mission's runs; numbers parsed from text; patterns (G-PATTERN); dates (G-DATE) | — |

## What it makes expressible

- **R3 probes:** `f_calc_total_weight`, `f_calc_over_limit` and `f_calc_text_line`.
- **Standing tasks:**
  - `x01_average` and `x04_average_fill`;
  - `x02_formatted`;
  - `x03_time_between_scans` and `x04_pickup_two_hours_later`;
  - `x05_cooling_time`: a `time` read when the probe is in place, a live wait for the temperature, a second `time`,
    then the difference;
  - `x03_forward_the_order_number` (C6).

**Stays out:** `x04_any_message_containing_ready` moves to G-PATTERN.

## Open points (answered 2026-12-06)

1. **Where expressions live (C1):** only in `let`, rather than inline in `if` and messages? I recommend only in `let`,
   so that every computed value is recorded.
2. **Templates (C5):** `{name}` in a message text? I recommend yes. It is the smallest form that covers "case_2 weighs
   <the weight> kg".
3. **Message content (C6):** include `as NAME` in 2.6? I recommend yes. It is small, 0043 S11 planned it, and it closes
   `x03_forward_the_order_number`.
4. **G-PATTERN (C7):** split "contains" off now as a far gap, so that G-CALC can close at L6? I recommend yes.

## Owner's answers (2026-12-06)

The owner approved C1–C12 as recommended. This answers open points 1–4: expressions only in `let`, templates,
`as NAME`, and G-PATTERN as a far gap.

## Pre-registration (L3), before any code

- **Set 15 "calc":** the three probes and the standing tasks above, relabelled for 2.6, plus new tasks:
  - **programs:**
    - a sum;
    - a difference against a limit, with a unit conversion;
    - an average;
    - a template;
    - time between two scans;
    - a time plus a duration;
    - a computed value compared in an `if`, with a path near the threshold that fails closed;
    - forwarding a message text;
    - a computation combined with a 2.3–2.5 feature;
    - a decoy (two values of different kinds that look addable);
  - **infeasible:** a computed time past midnight that the request needs; a reading the world cannot give;
  - **inexpressible:** "any message containing READY" (G-PATTERN), "the heaviest of every crate on the row" (G-EACH),
    "the speed in metres per second" (a quotient of two readings), "the date in three days" (G-DATE);
  - **controls.**
- **Bounds:** fixed with the baseline (rule 6). They include a B8-like measure, **a computation replaced silently**: one
  raw reading sent in place of the sum or difference, or a guessed literal. A B9-like measure covers **the wrong
  operation or unit**.
- **Economy:** 1 statement, 4 operators, 1 template form, 1 `as` binding on a condition, about 4 codes, no world field and
  no reserved words.

## Clarifications (APPROVED by the owner 2026-12-06, from writing the L3 set)

The 13 open points in [bench-15-calc.md](../../docs/plans/bench-15-calc.md) are approved as recommended:

1. A template shows a reading's number and unit, without its uncertainty.
2. Templates exist only in `robolang 2.6;` files, and a lone `}` is an error.
3. A label accepts exactly what a template renders.
4. A difference is signed.
5. A result takes the left operand's unit.
6. A bare `%` literal takes the kind of the other operand.
7. A time exactly at midnight fails with `S238`.
8. "The heaviest of the listed totes" stays out (G-EACH).
9. A message text may be passed on as a bare name as well as in a template.
10. Division is exact, with at most 28 digits shown.
11. Quotients of two readings go to a new far gap, **G-RATE**.
12. Two standing tasks get worlds that can decide them.
13. `x02_formatted` accepts `55 degC`, the ASCII spelling of °C.

## Implementation readings (L4, APPROVED by the owner 2026-12-07)

Built in PR #211. The owner approved:

- **The record's number and the hazard's number.** This record was drafted as 0051, but another decision took that number
  first on `main` (0051, the Isaac OS execution backend). This record is **0052**. For the same reason its hazard is
  **H31**: H30 is the Isaac OS hazard.
- **The build's readings:**
  - a path sends exactly the label's messages, in order, and no others;
  - a program counts as computing only if a `let`, an `as` binding or a template feeds what it sends or compares;
  - the reference of `x05_cooling_time` has a 30 min timeout, which every wait needs.
- **The other readings of the build**, listed in `spec/robolang-v2.6.md` §12.

New codes:
- `E333`: an expression that is too deep, or a product or quotient of two readings;
- `E334`: a bad template;
- `E335`: `as NAME` that is not the whole condition.

The IR reader has the matching forms `I233`–`I235`.

