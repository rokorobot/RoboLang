# RoboLang Task IR — schema 1.13

**Schema identifier:** `robolang.task-ir`
**Schema version:** `1.13`
**Produced from:** RoboLang language version `2.6` ([specification](robolang-v2.6.md))
**Builds on:** [Task IR schema 1.12](ir-schema-v1.12.md) and the schemas below it, unchanged.
Implemented in `src/robolang/ir.py` and read back by `src/robolang/ir_reader.py`.

Schema 1.13 is schema 1.12 plus one step, `let`, one communicate form, `template`, and one key on a condition, `binding`
(decision [0052](decisions/0052-calculation-and-text.md)). Schema versions are ordered as written: `1.13` comes after `1.12`.

## 1. Version

- A 2.6 source **with tasks only** produces `"ir_schema_version": "1.13"` and `"language_version": "2.6"`.
- A 2.6 source **with a mission** produces a [Mission IR 1.6](mission-ir-v1.0.md) document, which holds Task IR 1.13 tasks (its shape is that of 1.5).
- A 1.1 to 2.5 source still produces schemas 1.0 to 1.12 and Mission IR 1.0 to 1.5, byte-identical to before.

## 2. The step `let`

```json
{ "kind": "let", "binding": "total",
  "expression": { "kind": "binary", "op": "+",
                  "left":  { "kind": "binding", "name": "wa" },
                  "right": { "kind": "binding", "name": "wb" } } }
```

| Key | Meaning |
|---|---|
| `binding` | the name the computed value is bound to, a new name (`I219`, `I218`) |
| `expression` | an operand or a `binary` |

An operand is `{"kind": "binding", "name"}`, `{"kind": "quantity", "value", "unit"}` (no `unit` key: a plain number, as a count's literal in
schema 1.10) or `{"kind": "time", "value": "HH:MM:SS"}`. A `binary` has `op` (`+`, `-`, `*`, `/`: `I124`), `left` and `right`, each an
expression; parentheses are the nesting. The rules of the language apply: kinds agree (`I220`), `*` and `/` have a plain number literal
(on the right for `/`; `I235`), no divisor is zero (`I205`), and an expression has at most 32 operators (`I235`). A `let` has no `else`.

## 3. The step `communicate`

Exactly one of `message` (text, sent as it is), `binding` (the value of a name) and the new `template`: an array of text pieces and
`{"name": NAME}` placeholders, in order. A template is canonical: no empty text, no two text pieces in a row, at least one placeholder,
every name a visible binding (`I233`). The compiler writes a `template` only for a 2.6 message that holds a `{name}`; a 2.6 message
with only `{{` and `}}` is a `message` with the braces resolved, and a message of an older file is a `message` untouched.

## 4. The condition `message_received`

An optional `binding` (a new name, `I219`): the text of the message that made the condition true. It is allowed only on the whole condition
of an `if` or a `wait_until` (`I234`). The name has the kind `text`.

## 5. Reading and the record

The reader (`I115` for any of these in an older schema) restates the static rules of 2.6 (`E317` to `E319`, `E333` to `E335`) as
`I218` to `I220`, `I233` to `I235`. Run record 1.13 adds `computed` to every step ([robolang-v2.6.md](robolang-v2.6.md) section 7).
