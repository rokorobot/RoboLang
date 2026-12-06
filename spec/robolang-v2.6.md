# RoboLang 2.6: calculation and text built from values

**Status:** front end, Task IR 1.13 (Mission IR 1.6 for a file with a mission), the simulation (run record 1.13, mission record
1.6), the refusals of `delegate` and the backends, and the IR reader complete in code. Taught in the language reference and the
benchmark prompts at the second L4 commit; the acceptance run on benchmark set 15 is the next step (L5), and until it meets the
bounds B1 to B9 2.6 is not accepted.
Decision: [0051](decisions/0051-calculation-and-text.md) (C1 to C12 and the 13 clarifications, approved 2026-12-06).
Grammar: [grammar-v2.6.ebnf](grammar-v2.6.ebnf). IR: [Task IR 1.13](ir-schema-v1.13.md) and [Mission IR 1.6](mission-ir-v1.0.md).
Simulation: [section 24](simulation-v1.0.md). Everything not stated here is exactly as in [RoboLang 2.5](robolang-v2.5.md).

## 1. Version

`robolang 2.6;` selects 2.6. A file with this marker is read with the 2.5 rules plus the statement `let`, the operators `+ - * /` and
parentheses inside it, message templates, and `as NAME` after a `message_received`. A 2.5 front end rejects the marker with `E213`.
Files with no marker or with `1.1` to `2.5` are read, validated, compiled and run exactly as before, byte for byte; **in them `let`
is an unknown statement (`E203`), `=`, `+`, `-` and `*` are `E101`, and a string with braces is a plain text** (clarification 2).

**One new statement (`let`), four operators, one template form, one `as` on a condition, no new reserved word and no new field in the
world file.** `let` is recognised by its position (the first word of a statement) and is **not reserved** (C1): a program of any
version that uses `let` as a name still parses. Core, goals and world files are unchanged.

## 2. The statement `let` (C1)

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

`let NAME = EXPRESSION;` binds a new name to a computed value, as `measure` binds a reading. The name follows the rules of a
binding (V3, `E318`): it is new in the task, it does not share a name with a parameter or a `choose`, and a `let` made inside an
`if` branch or a failure handler is not visible after it. **Expressions appear only in `let`** (C1): an `if`, a `wait until` and a
message use names and literals as before, so every computed value that decides something is in the record. A `let` has no failure
handler (section 12, reading 4). It reads nothing from the world.

## 3. Expressions (C2, points 4 to 6, 10)

An operand is a binding, a quantity (`20 kg`, `1000 g`, `120 min`, `20 %`), a time of day (`22:00`), a plain number (`2`), or an
expression in parentheses. `*` and `/` bind tighter than `+` and `-`; each is taken left to right.

| Form | Meaning |
|---|---|
| `a + b`, `a - b` | **the same kind**, with exact unit conversion (`kg` with `g`, `kPa` with `bar`, `min` with `s`). The result is in **the left operand's unit** (point 5) and is **signed** (point 4): `14 kg - 20 kg` is `-6 kg` |
| `a * 2`, `2 * a`, `a / 2` | by a **plain number literal** only (`*` on either side, `/` on the right). The result keeps the kind and the unit. Division is exact; a value shown has at most **28 significant digits** (point 10) |
| `(a + b) / 2` | parentheses group; an average is this |
| a `%` literal | takes **the kind of the other operand** (point 6): `charge - 20 %` is a charge, `100 % - fill` a fill. Two `%` literals alone are `E319` |
| `t2 - t1` of two `time`s | an `elapsed` (C3) |
| `t + 120 min`, `t - 5 min` | a `time` on the same day; a result before midnight or **at or past the next midnight** fails the step with `S238` (C3, point 7). Two times cannot be added |
| `elapsed + elapsed` | an `elapsed` |

Kinds are those of the readings: `temperature`, `mass`, `distance`, `fill`, `confidence`, `pressure`, `count`, `charge`, `time`,
`elapsed`. Mixing kinds, a `label` or a message text in a calculation, or a bare number added to a non-count is **`E319`**. A bare number
in a sum or a difference is a count's literal, so it is whole (`E328`). A product or quotient of **two readings** (a rate, a density) is
not in 2.6 and is **`E333`** (C12); `/ 0` is `E305`. An expression has at most 8 levels of parentheses and 32 operators (`E333`).
There is no unary minus and no function.

### 3.1 Uncertainty (C4)

A computed value has an interval, as a reading does: `v +- u`. A sum or difference adds the uncertainties (in the result's unit, so
`1.2 kg +- 0.01 - 1000 g` is `0.2 kg +- 0.01`); scaling scales it by the absolute value of the number; a `count` stays exact. A
comparison of a computed value that the interval cannot decide is **unknown** and fails closed, exactly as a reading's does (0036 V7): an
`if` on it fails with `S261`, a `wait until` keeps waiting. Comparisons use the exact value, not the 28-digit value that is shown.

## 4. Times (C3)

`measure r time as t1;` reads the clock (1.9); `let pickup = t1 + 120 min;` is a `time`; `let took = t2 - t1;` an `elapsed`. A time
is a time of day on the day the task started (0042 T4): a result before 00:00:00 or at or after the next midnight is not a time, and the
`let` fails with `S238`, fails closed (point 7). Dates are not in 2.6 (G-DATE).

## 5. Templates (C5, points 1 and 9)

**Only in a `robolang 2.6;` file**, a message text may hold `{name}`: a binding made by `measure`, `let` or `as`, written into the
text **as a sent value is** (0036 V13): its number and unit, **without its uncertainty** (point 1): `36 kg`, `55 degC`, `0.2 kg`, `60 %`,
`-6 kg`; a `count` is its number; a `time` is `HH:MM:SS`; an `elapsed` is in seconds, `120 s`; a label or a message text is as it is. The
unit comes with the value: **write `{w}`, never `{w} kg`** (that sends `14 kg kg`). `{{` and `}}` are the braces themselves; **a lone `}`,
a `{` that holds no name, and a name that is not a visible binding are `E334`.** A text with no `{name}` is a plain message, as before.
A binding may also be sent alone, `communicate r to "ch" with total;` (a value, as in 1.6), and a message text binding too (point 9).

## 6. `as NAME` on a message (C6, point 9)

```rob
wait until message_received "orders" as order timeout 10 min else { fail "no order"; }
communicate r to "labels" with "order {order}";
```

`message_received "CH" [with "TEXT"] as NAME` binds the **text of the message that made the condition true**: the first accepted
message from a declared sender with the text asked for (if any) at or after the start of the run, **as it arrived** (not trimmed). It is
allowed only where the **whole** condition of an `if` or a `wait until` is this one atom (`E335` under `and`, `or`, `not`, in a `pre`, a
goal or a mission's `until`). In a `wait until` the name is visible after the step (not in its handler); in an `if` only in the `then`
branch. The binding has its own kind, `text`: it is passed on in a template or alone, never compared and never read as a number
(`E319`). A text that holds braces is passed on as it is.

## 7. The record (C9)

Run record 1.13 (and mission record 1.6) adds to every step `computed`: for a `let` its `expression` as written (with the parentheses
it needs), its `inputs` (each name with the reading it holds), the `value`, `unit` and `uncertainty`, and `known` (true; false when the
step failed or did not run); null for any other step. A message built from a template records the **rendered text** in `message.message`;
a value sent alone is recorded in `message.value`, as in 1.6, with the `let` as its `sensor`. Nothing else changes.

## 8. Static rules (`validate`)

1. A `let` name is new and visible after the `let` in its block and nested blocks (`E318`, `E317`).
2. The kinds of the operands agree (`E319`); a `%` literal takes the other operand's kind.
3. `*` and `/` have a plain number on one side (the right for `/`); no product or quotient of two readings (`E333`); `/ 0` is `E305`.
4. In a template every `{` closes over the name of a visible binding and every `}` is doubled or closes one (`E334`).
5. `as NAME` stands alone as the whole condition of an `if` or a `wait until` (`E335`); the name is new (`E318`).
6. A computed value or a text binding is not in a goal (`E321`) and no goal holds a template: goals never hold values (0036 V1).

## 9. Core, backends and approvals (C8)

**Core 0.2, goals and world files are unchanged.** A task that computes holds values, so `delegate` and the ROS 2 and Unitree backends
refuse it as they refuse `measure` (`measure_unsupported`; `S509`): `let`, a template and `as` are all refused, also in a task that
reads no sensor. A task that computes only from message content or times follows the existing rules for those.

## 10. What 2.6 cannot say (C12)

Declined as `inexpressible`: products and quotients of two readings, rates and densities, "metres per second" (**G-RATE**); the
minimum, maximum or sum over a set that is known only at run time, and totals accumulated over a mission's runs (**G-EACH**); a message
that merely **contains** a word, or any pattern (**G-PATTERN**; a match is exact, 0043 S3); dates, "in three days" (**G-DATE**); a number
read out of a text; rounding and any format the template does not give. A request for a number the world cannot read is `infeasible`
as before (`S234`, `S231`); a time that the day cannot hold is `infeasible` (`S238`).

## 11. Safety (C11)

**H30: a computed value with a wrong unit or sign makes a robot act on a wrong number** ("over the limit" is reversed). Controls: kinds
and units are checked statically (C2); uncertainty is carried (C4) and an undecidable comparison fails closed; the record shows the
inputs and the result (C9); goals and region limits never use computed values (C8). See [safety-case-draft.md](../docs/safety-case-draft.md).

## 12. Readings the decision leaves to the build

0051 and its approved points decide the behaviour; these are the places where the build had to fix a detail they do not state (each is
tested in `tests/test_lang26.py`):

1. **`*` by a number on the left** (`2 * w`) is allowed as well as `w * 2`; `/` takes the number only on the right.
2. **A bare number in a sum or difference is a count's literal** (`n + 1`), whole (`E328`); `let n = 3;` is a count.
3. **`time - elapsed`** is allowed and is a `time`; it fails with `S238` before midnight as `time + elapsed` does past it.
4. **A `let` has no failure handler**: only a time that leaves the day can fail it, and a handler would let a program invent a fallback.
5. **`as NAME`** is for a lone atom; in an `if` it is visible in `then` only; the first matching message is the one; the text is untrimmed.
6. **The `text` kind** is not comparable (`E319`), may be sent alone or in a template, and is not a number.
7. **Limits:** 8 levels of parentheses, 32 operators (`E333`), so an expression is never a deep walk.
8. **Unary minus** and functions are not in 2.6. A `let` of a single `%` literal has no kind (`E319`).
9. **Exactness:** values are rationals; what is shown is cut to 28 significant digits; comparisons and later calculations use the exact value.
10. **`known` is false** for a `let` that failed (`S238`) or did not run, and has no `value`.
11. **`delegate` and the backends** carry one line each to refuse `let`, a template and `as` (0051 C8 says unchanged otherwise).
12. **Mission IR 1.6 and mission record 1.6** exist so that a 2.6 file with a mission has a version; their shape is that of 1.5.

## 13. Diagnostics

| Code | Stage | Meaning |
|---|---|---|
| `E203` | syntax | (existing) `let` in a file below 2.6 |
| `E101` | lexical | (existing) `=`, `+`, `-`, `*` in a file below 2.6 |
| `E212` | syntax | (existing) a reserved word as a binding name |
| `E305` | static | (existing) division by a zero literal |
| `E317`, `E318` | static | (existing) a name that is not visible; a name that is not new |
| `E319` | static | (existing) mixed kinds in a sum or a difference, a label or a text in a calculation, two times added |
| `E328` | static | (existing) a bare number with a fraction where a count is meant |
| **`E333`** | static | A product or quotient of two readings (`*` or `/` with no plain number), more than 8 levels of parentheses or 32 operators |
| **`E334`** | static | A message template with a lone `}`, a `{` that holds no name, or a name that is not a visible binding |
| **`E335`** | static | `as NAME` on a `message_received` that is not the whole condition of an `if` or a `wait until` |
| `S238` | step | (existing, 1.9) a `time` that is before midnight or at or past the next one, in a clock reading or a `let` |
| `S261` | step | (existing) an `if` on a computed value that its interval cannot decide |

In the IR reader the forms are `I115` (a `let`, a template or a `binding` in an older schema), `I124`, `I205`, `I218` to `I220`, `I233`
(`E334`), `I234` (`E335`) and `I235` (`E333`). `E213` lists `1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5 and 2.6`.

## 14. Compatibility

Nothing changes for 1.1 to 2.5 files, their IR, their run records or their world files. A 2.6 task is Task IR 1.13; a file with a mission
is Mission IR 1.6. World files 1.0 to 1.9 serve a 2.6 task as before.
