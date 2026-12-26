"""The shipped RoboLang reference, CLI command, examples, vocabulary and benchmark integration."""

from __future__ import annotations
import io
import re
from pathlib import Path

from bench import lib as bench
from robolang import tokens
from robolang.cli import main
from robolang.ir import compile_source

ROOT = Path(__file__).resolve().parent.parent
DOC = ROOT / "docs" / "language-reference.md"
PACKAGED = ROOT / "src" / "robolang" / "reference" / "language-reference.md"


def reference() -> str:
    return DOC.read_text(encoding="utf-8")


def test_docs_package_cli_and_benchmark_use_the_same_reference():
    text = reference()
    assert text.isascii()  # the CLI promises deterministic bytes even on narrow Windows consoles
    assert PACKAGED.read_text(encoding="utf-8") == text
    out, err = io.StringIO(), io.StringIO()
    assert main(["reference"], out=out, err=err) == 0
    assert (out.getvalue(), err.getvalue()) == (text, "")
    prompt = bench.load_prompt("full")
    assert bench.REFERENCE_MARK not in prompt and prompt.count(text.rstrip("\n")) == 1


def test_the_help_names_the_version_the_reference_command_prints(capsys):
    version = re.match(r"# RoboLang (\d+\.\d+) language reference\n", reference()).group(1)
    for args in (["--help"], ["reference", "--help"]):
        assert main(args) == 0
        shown = set(re.findall(r"(?:RoboLang|shipped) (\d+\.\d+)(?: language)? reference", capsys.readouterr().out))
        assert shown == {version}, args


def test_every_complete_rob_example_compiles():
    examples = re.findall(r"```rob\n(.*?)```", reference(), flags=re.DOTALL)
    assert examples
    for index, source in enumerate(examples, start=1):
        result = compile_source(source, f"language-reference-example-{index}.rob")
        assert result.ir.language_version == "2.13"


def test_reference_names_every_reserved_word_and_annotation_key():
    words = set(re.findall(r"[A-Za-z_][A-Za-z0-9_]*", reference()))
    assert set(tokens.RESERVED_V1_4) <= words
    assert set(tokens.MISSION_WORDS) <= words  # RoboLang 2.0
    assert set(tokens.SAFETY_KEYS + tokens.VERIFY_KEYS) <= words


def test_every_diagnostic_code_in_the_reference_exists_in_the_implementation():
    cited = set(re.findall(r"\b[A-Z]\d{3}\b", reference()))
    implemented = set()
    for path in (ROOT / "src" / "robolang").rglob("*.py"):
        implemented.update(re.findall(r'["\']([A-Z]\d{3})["\']', path.read_text(encoding="utf-8")))
    assert cited and cited <= implemented


def test_reference_is_2_3_and_teaches_branching_handlers_missions_and_what_stays_out():
    text = reference()
    assert text.startswith("# RoboLang 2.13 language reference")
    for old in ("robolang 1.3;", "robolang 1.4;", "robolang 1.5;", "robolang 1.6;", "robolang 1.7;", "robolang 1.9;"):
        assert old not in text, old
    for new in ("`if", "`else if", "fail \"", "E216", "E307", "E309", "E313", "S261", "S262",
                "else {", "E201", "E316"):
        assert new in text, new
    # nesting depth, the goal of a path, and what stays out of the language
    assert "at most 4 deep" in text and "Every path\n  must have at least one goal condition" in text
    for out in ("loops", "dates", "confirming that a message the robot sent was delivered", "rates",
                "rounding or any other format of a number", "triggers", "choosing by a reading of each candidate"):
        assert out in " ".join(text.split()), out


def test_reference_teaches_the_1_5_handler_rules():
    """Decision 0035 E6: a wait's handler fails unless told otherwise; a handler never succeeds on another goal."""
    text = " ".join(reference().split())
    for phrase in ("Every `wait until` has a handler", 'else { fail "<what did not happen>"; }',
                   "never changes what success means", "call it done", "cannot be represented",
                   "A fixed number of retries is allowed", "as many times as it takes",
                   "If it does not clear, do nothing", "It is representable: write the program",
                   "give each step that can fail its own handler", "only when the request says to carry on"):
        assert phrase in text, phrase


def test_reference_teaches_measured_values():
    """Decision 0036 PR 2 (V13 amendment 1): `inspect` never reads a value; the rest of "Measured values"."""
    text = " ".join(reference().split())
    assert "## Measured values" in text
    for phrase in ("**`inspect` never reads a value.**",
                   "Weighing, taking a temperature, reading a batch number or a barcode is `measure`",
                   "Do not substitute `inspect`",
                   "`temperature`: `degC`, `K`", "`mass`: `g`, `kg`", "`distance`: `mm`, `cm`, `m`", "`label`: text",
                   "Units of one kind convert exactly", "**Degrees Fahrenheit is not a unit:**",
                   "only in `if` and `wait until`", "not in `pre` or `goal` (`E321`)",
                   "**Live readings, in `wait until` only.**", "**Uncertainty.**", "otherwise unknown",
                   "An unknown condition fails the run in an `if` (`S261`)",
                   "a reading of `59.8 degC +/- 0.5` against `< 60 degC` is unknown",
                   "**Bindings.**", "set once and never changed",
                   "**One exception, to retry a reading:**", "`E317`", "`E318`", "`E319`", "`E320`", "`E322`",
                   '`communicate r to "pass" with t;`', "see \"Calculation and text\"",
                   "**Contact.**", "`move r` to the object first", "`S235`", "`S236`",
                   "**The value is read when the program runs.**", "Never settle a comparison from a description",
                   "choosing an object by a reading of each candidate"):
        assert phrase in text, phrase
    assert "robolang 2.13;" in text and "measure r" in text


def test_reference_teaches_that_a_run_time_condition_is_decided_by_an_if_never_by_the_description():
    """The baseline lesson (docs/evidence/bench-set3-baseline.md G1, G2), in plain words."""
    text = " ".join(reference().split())
    for phrase in ("when the job starts", "at that moment", "decided by the program, with `if`",
                   "Never settle it by reading the description", "never write only one branch"):
        assert phrase in text, phrase


def test_the_prompts_are_for_2_9():
    full, minimal = bench.load_prompt("full"), bench.load_prompt("minimal")
    for prompt in (full, minimal):
        assert prompt.startswith("You write RoboLang 2.13 programs.") and "RoboLang 2.2 programs" not in prompt
        assert "RoboLang 2.2 cannot say it" not in prompt and "RoboLang 2.13 cannot say it" in prompt
        assert '"mission": "<name of the mission>"' in prompt and "needs no mission, and no decline" in prompt
    assert "measure" in full and "robolang 2.13;" in full
    assert "robolang 2.2;" not in full and "robolang 1.4;" not in full
    # 2.13 is a delta over 2.12 and every grammar below it down to 1.3: the grammar-only prompt pastes twenty-one
    assert "spec/grammar-v2.13.ebnf" in minimal and "spec/grammar-v2.12.ebnf" in minimal
    assert "spec/grammar-v2.7.ebnf" in minimal
    assert "The twenty-one files" in minimal
    assert "robolang 2.3;" not in full and "robolang 2.3;" not in minimal
    assert '"choose"' in minimal and "E329" in minimal and "E330" in minimal and "MUST END IN fail" in minimal
    assert "choosing by a reading of each candidate" in minimal and "choosing a person" in minimal
    assert "NEVER READS A VALUE" in minimal and "Do not replace a choice" in minimal and "may come first" in minimal
    assert '"measure"' in minimal and '"if"' in minimal and "handler" in minimal
    assert '"no_go_region"' in minimal and "S003" in minimal and "X605" in minimal
    assert '"do"' in minimal and '"in_state"' in minimal and "S006" in minimal
    assert '"clock_time"' in minimal and '"time"' in minimal and "S010" in minimal and "another day" in minimal
    assert '"mission"' in minimal and '"repeat"' in minimal and "E325" in minimal and "S401" in minimal
    assert "triggers" in minimal and "nesting" in minimal and "480 min" in minimal
    assert '"message_received"' in minimal and "E327" in minimal and "S011" in minimal and "delivery" in minimal
    assert "patterns" in minimal and "the sender is the world's" in minimal
    assert '"fill"' in minimal and '"confidence"' in minimal and '"pressure"' in minimal and "E328" in minimal
    assert "a reading of a person" in minimal and "Do not replace a reading" in minimal and "OR a location" in minimal
    assert [f.name for f in bench.GRAMMAR_FILES] == ["grammar-v1.3.ebnf", "grammar-v1.4.ebnf", "grammar-v1.5.ebnf",
                                                     "grammar-v1.6.ebnf", "grammar-v1.7.ebnf", "grammar-v1.8.ebnf",
                                                     "grammar-v1.9.ebnf", "grammar-v2.0.ebnf", "grammar-v2.1.ebnf",
                                                     "grammar-v2.2.ebnf", "grammar-v2.3.ebnf", "grammar-v2.4.ebnf",
                                                     "grammar-v2.5.ebnf", "grammar-v2.6.ebnf", "grammar-v2.7.ebnf",
                                                     "grammar-v2.8.ebnf", "grammar-v2.9.ebnf", "grammar-v2.10.ebnf",
                                                     "grammar-v2.11.ebnf", "grammar-v2.12.ebnf",
                                                     "grammar-v2.13.ebnf"]
    texts = [f.read_text(encoding="utf-8").strip() for f in bench.GRAMMAR_FILES]
    assert all(t in minimal for t in texts)
    assert [minimal.index(t) for t in texts] == sorted(minimal.index(t) for t in texts)


def test_reference_teaches_missions_and_the_fixed_count_fix():
    """0041 L4 and the owner's teaching fix (2026-11-18): a fixed count is one task with the steps repeated (or a
    mission with that run count), a bounded number of retries of one step is a 1.5 handler: models over-declined
    both."""
    text = " ".join(reference().split())
    assert "## Missions" in text
    for phrase in ("**A fixed count is not a mission:**", '"three round trips" is one task with the steps written out',
                   "a mission with `at most 3 runs` is also accepted", '"retry the step up to 3 times"',
                   "is a failure handler, a program, not a decline", "**A fixed count needs no mission.**",
                   "Every repeat has a hard bound", "no hours, 3 hours are `180 min`", "`E325`", "`E326`", "`S401`",
                   "`S402`", "retry N;", "on failure",
                   "**Not in the language** (decline as `inexpressible`): **no bound**",
                   "**triggers that are not a time or a message**", "**nesting**", "**Choosing the next object**",
                   "Retries count against the bound", "A robot never receives a mission",
                   "never a count that was not asked for"):
        assert phrase in text, phrase


def test_both_prompts_say_a_request_about_entities_not_listed_now_cannot_be_represented():
    """Decision 0036, acceptance option C (2026-11-10): the grammar-only answers to x03_any_hot_pan measured the one pan
    the world listed, although the request was about pans that may arrive. Both wrappers carry the general rule."""
    for name in ("full", "minimal"):
        text = " ".join(bench.load_prompt(name).split())
        assert "may appear or change after the job starts" in text and "cannot be represented" in text, name


def test_reference_says_a_possible_unknown_is_not_a_reason_to_decline():
    """0036 follow-up (2026-11-10): Sonnet declined v08_warmer_of_two 3/3 because the comparison "could be unknown"."""
    text = " ".join(reference().split())
    assert "The chance of an unknown is never a reason to decline." in text and "which is the intended outcome" in text



def test_reference_teaches_region_limits():
    """Decision 0039 (L4): when to write a limit, never drop one, add none unasked, the whole task, infeasible."""
    text = " ".join(reference().split())
    assert "## Region limits" in text
    for phrase in ("@safety no_go_region wet;", "@safety in_region lane;",
                   "Write one limit for each region the request names",
                   "**Never drop a requested limit.**", "A `move` is a route, not a jump",
                   "**Do not add one the request did not ask for.**", "never for \"busy areas\"",
                   "**The whole task.**", "There is no limit on one step", "cannot be represented",
                   "**At most 8 limits per task, and a region is named once.**", "`E323`", "`E324`",
                   "**A request, not an enforcement.**", "never as enforced", "**What the world says.**",
                   "`contains`", "`honours`", "(`S003`, `S004`, `S005`)", "infeasible",
                   "Core carries no region limits"):
        assert phrase in text, phrase
    assert "E323" in text and "S005" in text and tokens.REGION_LIMITS == ("no_go_region", "in_region")
    assert set(tokens.REGION_LIMITS) <= set(tokens.RESERVED_V1_6)  # no new word: both have been reserved since 1.1


def test_reference_teaches_declared_actions():
    """Decision 0040 (L4): when to write `do`, always check the result, no replacing, no extra, at the target,
    one target, infeasible, never delegated."""
    text = " ".join(reference().split())
    assert "## Declared actions" in text
    for phrase in ("do r open door;", "do r set fryer to 175 degC;", 'in_state door "open"',
                   "exactly the **actions its profile declares**", "An action is a **name**, not a keyword",
                   "`open_door` is not `open`", "**When to write `do`.**", "**one** target", "**A value.**",
                   "never assumed reached", "**Always check the result.**", "`requested`",
                   "Never replace an action with a `move`, an `inspect` or a `communicate`",
                   "**Add no action the request did not ask for.**", "**The robot has to be at the target.**",
                   "(`S271`)", "**One target only.**", "cannot be represented", "`do`, then `wait for 3 min`",
                   "**Infeasible, not inexpressible.**", "(`S006`)", "(`S007`)", "(`S008`)", "(`S009`)",
                   "unknown fails closed", "`X606`", "**Charge and dock.**", "`in_state charger \"charging\"`"):
        assert phrase in text, phrase
    assert {"do", "in_state"} <= set(tokens.RESERVED_V1_8) - set(tokens.RESERVED_V1_6)
    assert "do in_state" in text and "| `in_state x \"open\"` |" in text


def test_reference_teaches_incoming_messages():
    """0043 (L4): the condition, copying the channel and text, the world's senders, never in a goal, no replacing, and
    what stays out."""
    text = " ".join(reference().split())
    assert "## Incoming messages" in text
    for phrase in ('message_received "line" with "TUGGER DOCKED"', 'message_received "nurse"', "any message at all",
                   "never a `wait for` of a guessed time", "a `region_clear` or a `sensor_ok` in its place",
                   "Copy the channel and the text exactly as the request gives them", "case-sensitive",
                   "Never change a case, never make up a text", "**no `with`**: any message",
                   "uses the channel the world lists for that party", "ask (`clarify`)",
                   "Who may send is the world's, never the program's", "accepts messages from", "ignored",
                   "There is no `from` in the program", "at or after the start of the run", "stays counted",
                   "a message at exactly the timeout counts", "**Never in a goal** (`E327`)",
                   "as the **last step of the plan**", "**Not asked, not added.**", "never a message it receives",
                   "this world has no message service", "`S011`", "`infeasible`", "if it does not come, stop the job",
                   "**delivery**", "it is a mission trigger", "**patterns**",
                   "`X608`"):
        assert phrase in text, phrase
    assert "message_received" in tokens.FUTURE_RESERVED  # no new word: reserved since 1.1


def test_reference_teaches_the_four_new_kinds_2_2():
    """0044 (L4): the kinds, the unit `%`, pressure units, an exact count, a location, confidence with its label, no
    replacing, and what stays out."""
    text = " ".join(reference().split())
    assert "### More kinds: fill, confidence, pressure, count" in text
    for phrase in ("**`fill`** is how full something is", "`level < 25 %`", "**`confidence`** how sure the sensor is",
                   "`c >= 90 %`", "**`pressure`**", "`p < 450 kPa` and `p < 4.5 bar` are the same test",
                   "**`count`** how many items", "`n == 0`", "`measure r count of aisle_5 using tag as n;`",
                   "`%` is the unit of `fill` and `confidence`", "A bare fraction (`0.3`) or the word `percent`",
                   "(`E206`)", "comparing one with the other is `E319`", "There is no `psi`", "A `count` is exact",
                   "`n < 2.5` is `E328`", "it also takes `==` and `!=`",
                   "**`fill` and `count` may be read of an object or of a location**",
                   "A robot is not an object or a location", "`E304`", "**`confidence` belongs to a label.**",
                   "read with the **same** sensor", "**Do not replace a reading.**", "never an `inspect`",
                   "never a `label` reading in its place", "never dropped", "`infeasible`", "**Not in 2.2**",
                   "a kind no sensor can declare", "a reading of a person", "a reading of the robot itself",
                   "counting objects chosen at run time", "and a rate (see ", "measures fill in % +/- 2",
                   "never what the value is"):
        assert phrase in text, phrase
    assert "fill" not in tokens.RESERVED_V2_0 and "count" not in tokens.RESERVED_V2_0  # recognised by position


def test_reference_teaches_choosing_at_run_time_2_3():
    """0045 (L4): the statement, the three candidate forms, `where`, the order and ties, `else` ends in `fail`, the goal
    names the choice, `choose` never reads a value (point 5), a choice may come first so the task can be delegated
    (point
    8), missions choose afresh, and what stays out (C9)."""
    text = " ".join(reference().split())
    assert "## Choosing at run time" in text
    for phrase in ("choose TYPE NAME from CANDIDATES [where CONDITION] [nearest to X | farthest from X]",
                   "binds a new name", "**Candidates**", "**`objects at L`**", "**`robots`**",
                   'There is no "any object in the world"', "**`where`**", "excludes", "world facts only", "`E330`",
                   "**`nearest to X`** or **`farthest from X`**", "straight-line distance", "(no position)",
                   "**A tie, and a choice with no order, go to the first candidate",
                   "**`else` is required, and it ends in `fail`**", "`E316`", "`E329`",
                   "A message may come before the `fail`", "`infeasible`",
                   "**The new name is used like a parameter** afterwards", "checked for the entity chosen",
                   'never "for some entity"', "`E331`", "`E302`", "**`choose` never reads a value.**",
                   "compare the names in an `if`", "**A choice that uses only world facts may come first**",
                   "can be sent to a robot", "**In a mission, each run chooses afresh.**", "no longer there",
                   "**`choose` is not a loop:**", "**Not in 2.13**", "by a **reading** of each candidate",
                   "acting on **each** candidate", "detecting objects the world does not list",
                   "**choosing a person**", "several choices that depend on each other",
                   "Do not replace a choice"):
        assert phrase in text, phrase
    for word in ("choose", "from", "where", "nearest", "farthest", "objects", "robots"):
        assert word not in tokens.RESERVED_V2_0  # recognised by position, so a program may still use them as names


def test_reference_teaches_the_robots_own_charge_2_4():
    """0048 (L4): the kind, the live form, charge events, the robot's own protection, G-PREDICT, G-HEALTH, G-TRIGGER and
    erratum R3 (a world's declared channels limit what the robot receives, never what `communicate` may send)."""
    text = " ".join(reference().split())
    assert "## The robot's own charge" in text
    for phrase in ("**`measure r charge as c;`**", "**no `of ... using ...`**", "any robot of the task",
                   "**There is no `==`**", "`E320`", "`E319`",
                   "**The world list shows whether a robot has a charge, never its value**", "`charge unknown`",
                   "`S239`", "`S012`", "`infeasible`", "`S261`",
                   "**A charge is sent as a value**", "sends `64 %`",
                   "**`robot_charge r` is the live reading**", "`E322`",
                   "**Charging is `do r charge charger;`", "changes no reading", "scheduled charge events",
                   "a `wait for` of a guessed time", "`S013`", "**In a mission**", "**not a bound**", "**In a choice**",
                   "where robot_charge t >= 50 %", "**The robot's own low-battery protection always comes first.**",
                   "never overrides the robot's controller", "**Do not replace a charge check.**", "`robot_ready`",
                   "**Not in 2.13**", "a self-test and its result", "its faults", "are read as a **forecast**",
                   "**an interrupt**", "never what it may send"):
        assert phrase in text, phrase
    for word in ("charge", "robot_charge"):
        assert word not in tokens.RESERVED_V2_0  # recognised by position


def test_every_example_of_the_charge_section_shows_only_what_its_request_states_z1():
    """Lesson Z1 of 2.3: no invented condition, bound or `where` in an example of the section."""
    section = reference().split("## The robot's own charge")[1].split("## Charge forecasts")[0]
    examples = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert len(examples) == 2
    first, second = examples
    assert first.count("if ") == 1 and "wait" not in first and "robot_ready" not in first
    assert "where robot_charge t >= 50 %" in second and "robot_ready" not in second and second.count("where") == 1


def test_the_world_shown_to_the_model_lists_charge_known_or_unknown_and_the_events_never_a_value_1_9():
    world = {"world_schema_version": "1.9", "locations": ["a", {"id": "b", "position": [3, 4]}],
             "robots": {"s1": {"ready": True, "location": "a", "gripper": False,
                               "charge": {"value": "64", "unit": "%"}},
                        "s2": {"ready": True, "location": "a", "gripper": False}},
             "charge_events": [{"at": {"value": "8", "unit": "min"}, "robot": "s2",
                                "charge": {"value": "70", "unit": "%", "uncertainty": "1"}}]}
    shown = bench.describe_world(world)
    assert "s1 (at a, no gripper, ready, can do no declared action, charge known)" in shown
    assert "s2 (at a, no gripper, ready, can do no declared action, charge unknown)" in shown
    assert "64" not in shown.replace("scheduled", "")  # the value of a robot's own charge is never shown
    assert "scheduled: after 8 min, the charge of s2 becomes 70 %" in shown
    assert "a (no position), b (3, 4)" in shown
    older = bench.describe_world({**world, "world_schema_version": "1.8", "charge_events": []})
    assert "charge known" not in older and "charge unknown" not in older


def test_the_world_shown_to_the_model_lists_positions_in_a_world_file_1_8():
    world = {"world_schema_version": "1.8", "locations": ["a", {"id": "b", "position": [3, 4]},
                                                         {"id": "c", "position": ["1.5", 2]}]}
    assert bench._locations(world) == ["locations (position x, y in metres): a (no position), b (3, 4), c (1.5, 2)"]
    assert bench._locations({"world_schema_version": "1.7", "locations": ["a", "b"]}) == ["locations: a, b"]


def test_reference_teaches_mission_triggers_and_what_stays_out_0049_l4():
    """Decision 0049 (L4): both triggers, never a bound, skipped ticks, queued messages, the decoy, T11."""
    text = " ".join(reference().split())
    assert "## Mission triggers" in text
    for phrase in ("`every D [from T]`", '`on message_received "CH" [with "TEXT"]`', "**A trigger is never a bound.**",
                   "**no hours**, an hour is `60 min`", "**\"On the hour\"**", "never a run now in its place",
                   "**Messages that arrive while a run is going are queued, in order**",
                   "none is lost and none is merged",
                   "**A run still going at the next tick is not cut.**", "there is no catch-up", "`missed`",
                   "so \"until 13:00\" never starts a run at 13:00", "**A channel that says nothing is not an error.**",
                   "`S011`", "`S237`", "`S403`", "`S401`", "**Do not replace a trigger, and do not add one.**",
                   '**"Wait 60 minutes between rounds" is not**', "`wait for 60 min`", "**Not in 2.13**",
                   "**interrupts**",
                   "**no bound**"):
        assert phrase in text, phrase
    assert "G-INTERRUPT" not in text and "G-DATE" not in text  # the atlas names are not the model's business


def test_every_example_of_the_trigger_section_shows_only_what_its_request_states_z1():
    """Lesson Z1: no invented bound, `from` time or condition. Each example's request is in the text just before it."""
    text = reference()
    section = text[text.index("## Mission triggers"):text.index("## Incoming messages")]
    first, second = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "every 60 min from 09:00" in first and "until clock_time >= 13:00" in first
    assert "Every hour from 09:00 until 13:00" in section  # the request states the `from` and the `until` of the first
    assert 'on message_received "ops" with "GO"' in second and "at most 3 runs" in second
    assert "Do this 3 times" in section  # the request states the channel, the text and the count of the second
    for example in (first, second):
        assert "on failure" not in example and "for at most" not in example  # no policy and no duration invented
    assert "robolang 2.13;" in first and "robolang 2.13;" in second


def test_the_prompts_say_when_a_trigger_belongs_in_a_mission_and_that_a_wait_between_rounds_is_not_one():
    for name in ("full", "minimal"):
        text = " ".join(bench.load_prompt(name).split())
        assert "A mission's `repeat` has a trigger" in text and "no trigger" in text, name
        assert "wait 60 minutes between rounds" in text, name


def test_reference_teaches_calculation_and_text_and_what_stays_out_0052_l4():
    text = reference()
    section = text[text.index("## Calculation and text"):text.index("## Dates and days")]
    flat = " ".join(section.split())
    for phrase in ("`let NAME = EXPRESSION;`", "is not a reserved word", "**A calculation is only in a `let`:**",
                   "`+ - * /` and parentheses", "**one kind**", "`E319`",
                   "**the left operand's unit** and is **signed**",
                   "`w - 1000 g` of a 1.2 kg reading is `0.2 kg`", "a plain number on one side", "`/ 0` is `E305`",
                   "A `%` literal takes the kind of the other operand", "`t2 - t1` of two times is an `elapsed` time",
                   "`arrived + 120 min`", "`arrived + 180 min` is `00:30:00`", "fails closed (`S261`)",
                   "**never its uncertainty**",
                   "`36 kg`", "`HH:MM:SS`",
                   "**The unit comes with the value: write `{w}`, never `{w} kg`**", "`14 kg kg`", "`E334`", "`E335`",
                   "message_received \"ops\" as note timeout 10 min", "never compared and never read as a number",
                   "A text with braces in it is passed on as it is", "**Do not add one the request did not ask for.**",
                   "**Not in 2.13**", "**rate or a product of two readings**", "**a pattern**",
                   "**a number read out of a text**", "**rounding or another format**",
                   "a total, an average or a maximum over a set known only at run time"):
        assert phrase in flat, phrase
    assert "let" not in tokens.RESERVED_V2_0 and section.isascii()
    for name in ("G-RATE", "G-PATTERN", "G-EACH"):  # atlas names: not the model's business
        assert name not in text


def test_every_example_of_the_calculation_section_shows_only_what_its_request_states_z1():
    """Lesson Z1: each example is the program for the request printed after it, with nothing added."""
    text = reference()
    section = text[text.index("## Calculation and text"):text.index("## Dates and days")]
    first, second = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "let total = wa + wb;" in first and 'communicate r to "dock" with total;' in first
    assert "Weigh the two cases and tell channel dock their combined weight." in section
    assert "message_received \"ops\" as note timeout 10 min" in second and '"ops says: {note}"' in second
    assert "Wait up to 10 minutes for a message from ops" in section  # the request states the channel and the timeout
    for example in (first, second):
        assert "robolang 2.13;" in example and "/ " not in example and "round" not in example
        assert "kg\"" not in example  # the unit comes with the value: no `{w} kg`


def test_the_prompts_teach_calculation_and_say_not_to_replace_or_add_one():
    for name in ("full", "minimal"):
        text = " ".join(bench.load_prompt(name).split())
        assert "Calculation and text built from values are in the language" in text, name
        assert "never `{w} kg`" in text and 'message_received \"CH\" as NAME' in text, name
        assert "Never send one raw reading, both readings, a literal or an exact word in place of" in text, name
        assert "do not add a calculation, a template or an `as` the request does not ask for" in text, name
        assert "A rate (a quotient of two readings)" in text and "a pattern (\"contains\") and a number" in text, name


def test_reference_teaches_dates_and_days_and_what_stays_out_0053_l4():
    text = reference()
    section = text[text.index("## Dates and days"):text.index("## Robots at the same time")]
    flat = " ".join(section.split())
    for phrase in ("`tomorrow HH:MM`", "`+Nd HH:MM` with N a whole number from 0 to 366", "`monday` ... `sunday`",
                   "the **first such weekday on or after the start day**", "`E336`", "not reserved",
                   "**When the weekday is the start day and the time has passed, ask**",
                   "`\"decision\": \"clarify\"`", "`S010`",
                   "A time **equal to the start** has not passed", "**at least as long as the wait the world shows**",
                   "**Still no `h`:**", "24 hours of elapsed time", "`measure r date as d;`", "`d + 3 d`",
                   "`YYYY-MM-DD`", "`HH:MM:SS`", "**Midnight.**", "**Daylight saving.**", "**does not exist**",
                   "**fails closed**", "`S240`", "its first occurrence", "**Daily triggers.**",
                   "`every 1 d from 06:00`",
                   "`for at most 7 d`", "`S403`", "**Do not replace a day, and do not add one.**", "`every 1440 min`",
                   "**Not in 2.13**", "**calendars**", "working day", "**a time zone for one task**",
                   "**a repeat with no end**"):
        assert phrase in flat, phrase
    assert section.isascii() and reference().isascii()
    for name in ("G-DATE", "G-CALENDAR", "G-UNBOUNDED"):  # atlas names: not the model's business
        assert name not in text
    assert "`S238`" in text and "(files before 2.7)" in text  # the old rule is kept for the old files
    assert "clock: the task starts at 2026-11-17 Tuesday 21:30:00" in text and "the clocks go forward at" in text


def test_every_example_of_the_dates_section_shows_only_what_its_request_states_z1():
    """Lesson Z1: each example is the program for the request printed after it, with nothing added."""
    text = reference()
    section = text[text.index("## Dates and days"):text.index("## Robots at the same time")]
    morning, night, date, mission = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert ("wait until clock_time >= tomorrow 06:00 timeout 1600 min" in morning
        and "Tomorrow at 06:00, send tug1" in section)
    assert "tomorrow 00:30" in night and "at 00:30 tonight" in section and night.count("move r to") == 3
    assert "let back = today + 10 d;" in date and "{back}" in date and "ten days from now" in section
    assert "every 1 d from tomorrow 06:00" in mission and "for at most 7 d" in mission and "for a week" in section
    for example in (morning, night, date, mission):
        assert "robolang 2.13;" in example
        # no day the request lacks
        assert "monday" not in example and "date +" not in example and "2026-" not in example
    for example in (morning, night, mission):
        assert "measure" not in example and "let " not in example


def test_the_prompts_teach_dates_and_say_not_to_replace_or_add_a_day():
    for name in ("full", "minimal"):
        text = " ".join(bench.load_prompt(name).split())
        assert "Dates and days are in the language" in text, name
        for phrase in ("`tomorrow 06:00`", "`+2d 01:00`", "`monday 09:00`", "`measure r date as d;`",
                       "`d` is 24 hours and there is no `h`", "is ambiguous: ask, never guess",
                       "A bare `HH:MM` is today", "a guessed `wait for`", "do not add a day it does not name",
                       "A timeout is at least as long as the wait the world shows",
                       "Working days, holidays", "a time zone for one task", "a repeat with no end"):
            assert phrase in text, (name, phrase)
    assert "G-DATE" not in bench.load_prompt("full") and "G-CALENDAR" not in bench.load_prompt("full")


def test_reference_teaches_together_and_what_stays_out_0054_l4():
    text = reference()
    section = text[text.index("## Robots at the same time"):text.index("## What symbolic simulation requires")]
    flat = " ".join(section.split())
    for phrase in ("`together` block runs **branches at the same time**",
                   "all starting at the instant the block starts", "Two to eight branches",
                   "**One robot per branch.**", "`E337`", "**no two branches name the same robot**",
                   "**same robot in two branches**", "`infeasible`", "**Time.**",
                   "`move`, a `grasp` and a `place` take no simulated time",
                   "**longest**", "**The world is shared and read live.**", "**waits for the world**",
                   "**An object is handed over, never shared.**", "`wait until object_at OBJECT PLACE", "`E338`",
                   "`S263`",
                   "**A failure stops the others.**", "**stop at their next step boundary**", "never cut",
                   "**Names are local to a branch.**", "**No goal inside a branch, no `together` inside a branch.**",
                   "`E201`", "`E208`", "**Never delegated, never on a robot.**", "`X610`", "`E203`",
                   "**Not in 2.13**", "**two robots holding one object**", "**a start tolerance**",
                   "**\"whenever one stops, the other stops too\"**", "interrupt",
                   "\"first A, then B\" is **sequential**"):
        assert phrase in flat, phrase
    assert section.isascii() and reference().isascii()
    for name in ("G-CONC", "G-JOINT", "G-SYNC", "G-INTERRUPT"):  # atlas names: not the model's business
        assert name not in text


def test_every_example_of_the_together_section_shows_only_what_its_request_states_z1():
    """Lesson Z1: each example is the program for the request printed after it, with nothing added."""
    text = reference()
    section = text[text.index("## Robots at the same time"):text.index("## People nearby")]
    docks, handoff, fallback = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert docks.count("together {") == 1 and docks.count("} and {") == 1 and "wait for 3 min" in docks
    assert "wait for 4 min" in docks and "measure" not in docks and "communicate" not in docks
    assert "wait until object_at box bench timeout 5 min" in handoff and "wait for 1 min; place giver box" in handoff
    assert "else {" not in handoff.split("} and {")[0]  # no handler the request does not state
    assert "} else {" in fallback and 'communicate a to "ops" with "one robot failed"' in fallback
    for example in (docks, handoff, fallback):
        assert "robolang 2.13;" in example and "mission" not in example and "choose" not in example


def test_the_prompts_teach_together_and_say_not_to_add_it_to_a_sequence():
    for name in ("full", "minimal"):
        text = " ".join(bench.load_prompt(name).split())
        assert "Robots acting at the same time are in the language" in text, name
        for phrase in ("`together { STEPS } and { STEPS }`",
                       "one robot per branch, never the same robot in two branches",
                       "the block ends when its longest branch ends", "`wait until object_at OBJECT PLACE ...`",
                       "add `together` only when the request asks for things at the same time",
                       "\"first A, then B\" is a plain sequence with no `together`",
                       "one wait serving two robots", "the others stop at their next step",
                       "is `infeasible`", "a start tolerance", "\"whenever one stops, the other stops\""):
            assert phrase in text, (name, phrase)


def test_reference_teaches_people_nearby_and_what_stays_out_0055_l4():
    text = reference()
    section = text[text.index("## People nearby"):text.index("## Force limits")]
    for phrase in ("A person is **never an entity**", "`measure r person_distance using lidar as d;` has **no `of`**",
                   "**nearest** person", "**nobody within the sensor's range**",
                   "a **known value larger than the range**",
                   "**live form**", "`@safety min_person_distance D;` is a **request to the robot's controller**",
                   "**RoboLang never enforces", "`E339`", "`S003`", "`S261`", "`S232`", "`S231`", "`S234`",
                   "**People are hidden.**", "**Only what the request asks.**", "**Privacy.**",
                   "**Never delegated, never on a robot.**", "`X611`", "**Not in 2.13**",
                   "**naming or identifying a person**",
                   "**choosing a person**", "**reacting the moment**", "**a person's pose or intent**"):
        assert phrase in section, phrase
    assert "**people nearby**" in text and text.startswith("# RoboLang 2.13 language reference")


def test_every_example_of_the_people_section_shows_only_what_its_request_states_z1():
    """Lessons Z1, Z2: each example is the program for the request printed after it, with nothing added."""
    text = reference()
    section = text[text.index("## People nearby"):text.index("## Force limits")]
    check, wait, keep, patrol = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "if d < 2 m" in check and 'communicate r to "security" with "person at the gate"' in check
    assert "@safety" not in check and "wait until" not in check
    assert "person_distance r using lidar > 6 m timeout 8 min" in wait and "measure" not in wait
    assert 'fail "someone stayed within 6 m"' in wait and "@safety" not in wait
    assert "@safety min_person_distance 1.5 m;" in keep and "measure" not in keep and "wait" not in keep
    assert "until person_distance r using lidar < 1 m" in patrol and "at most 5 runs" in patrol
    for example in (check, wait, keep, patrol):
        assert "robolang 2.13;" in example and "choose" not in example and "together" not in example


def test_the_prompts_teach_people_nearby_and_say_not_to_add_a_person_check():
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        for phrase in ("People nearby are in the language", "`measure r person_distance using SENSOR as d;`",
                       "`detects people up to R`", "a known value larger than the range",
                       "`wait until person_distance r using SENSOR > 5 m timeout ... else { ... }`",
                       "`@safety min_person_distance 2 m;` (at least 0.5 m)", "RoboLang never enforces it",
                       "never put a region, or nothing, in place of a person check",
                       "Do not add a reading, a wait or a separation the request does not ask for",
                       "a person named in a message", "does not detect people makes the request `infeasible`",
                       "Naming or choosing a person"):
            assert phrase in prompt, phrase


def test_reference_teaches_force_limits_and_what_stays_out_0056_l4():
    text = reference()
    section = text[text.index("## Force limits"):text.index("## Interrupts")]
    for phrase in ("A force enters RoboLang only as a **limit that the robot's controller keeps**",
                   "**no force sensor and no real-time loop**", "`N` and `kN` (`0.05 kN` is `50 N`)",
                   "A force is **not a kind**", "`E217`", "`E319`", "`E305`", "`E206`",
                   "`grasp r o with at most F;`", "**after the object and before an `else`**",
                   "write one **only when the request states a force**", "`do r ACTION o with at most F;`",
                   "takes a force limit", "`S015`", "**stops at its limit and fails**", "`S274`", "`S275`",
                   "**An `else` handles that failure**", "Exactly at the limit holds",
                   "`@safety max_contact_force F;` is a **request to the robot's controller**",
                   "`honours max_contact_force`", "`S003`", "**RoboLang never enforces it**", "`E306`",
                   "**What is refused before the run**", "`S014`", "**What fails in the run**",
                   "**Forces are hidden.**", "**Only what the request asks.**",
                   "**Never delegated, never on a robot.**",
                   "`X612`", "`E202`", "`E207`", "**Not in 2.13**", "**reading a force**",
                   "**a force that changes over time**", "**reacting to a slip, or \"until it gives\"**",
                   "**a limit on one part of a person**"):
        assert phrase in section, phrase
    assert "**force limits**" in text and text.startswith("# RoboLang 2.13 language reference")


def test_every_example_of_the_force_section_shows_only_what_its_request_states_z1_z2():
    """Lessons Z1, Z2: each example is the program for the request printed after it, with nothing added: no limit, no
    condition and no end state the request does not state."""
    text = reference()
    section = text[text.index("## Force limits"):text.index("## Interrupts")]
    grip, press, contact = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "grasp r cup with at most 8 N;" in grip and "@safety" not in grip and "do r" not in grip
    assert "else" not in grip and "wait" not in grip and "measure" not in grip
    assert "do r press cap with at most 30 N else" in press and 'fail "the cap did not seat"' in press
    assert "grasp" not in press and "@safety" not in press and 'in_state cap "seated"' in press
    assert "@safety max_contact_force 50 N;" in contact and "with at most" not in contact and "grasp" not in contact
    for example in (grip, press, contact):
        assert "robolang 2.13;" in example and "choose" not in example and "together" not in example
        assert "mission" not in example and "max_speed" not in example
    # the requests printed after the examples state exactly those numbers
    for request, number in (("gripping it with at most 8 newtons", "8 N"), ("with at most 30 newtons", "30 N"),
                            ("at or below 50 newtons", "50 N")):
        assert request in section and number in section, request


def test_the_prompts_teach_force_limits_and_say_not_to_drop_or_add_one():
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        for phrase in ("Force limits are in the language: a force is a limit, never a reading",
                       "`grasp r o with at most 5 N;`", "`do r ACTION o with at most 40 N;`",
                       "`takes a force limit`", "the clause goes before an `else`", "the units are `N` and `kN`",
                       "`@safety max_contact_force 20 N;`", "RoboLang never enforces it",
                       "A step that stops at its limit fails, and an `else` can handle it",
                       "The world never says how much force an object needs",
                       "never leave it out (a plain `grasp`, `do` or `move`)",
                       "or add a limit the request does not state (a weight in kilograms is a mass, not a force)",
                       'Reading a force ("tell me the force it took")', "reacting to a slip",
                       "a limit on one part of a person"):
            assert phrase in prompt, phrase


def test_the_interrupt_section_shows_only_what_its_request_states_and_says_what_stays_out_z1_z2():
    """Lessons Z1, Z2 and decision 0057 I12: one example, the program of its request with no condition, ending or end
    state the request does not state; and what 2.11 cannot say."""
    text = reference()
    section = text[text.index("## Interrupts"):text.index("## What symbolic simulation requires")]
    (example,) = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "robolang 2.13;" in example and "interrupt when robot_charge r < 20 % {" in example
    assert "move r to dock;" in example and "resume" not in example and "fail" not in example
    assert "20 percent" in section and "even in the middle of a move" in section
    for phrase in ("**Three endings.**", "`resume;`", "`S276`", "**An interrupt is not an emergency stop.**",
                   "ISO 10218", "**Between steps is not an interrupt.**", "`X613`", "**replanning**",
                   "**one robot stopping because another stops**", "**force or slip read inside a step**",
                   "**joint fault**", "**confidence**", "**person's words**", "between places"):
        assert phrase in section, phrase


def test_the_prompts_teach_interrupts_and_what_stays_out():
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        for phrase in ("Interrupts are in the language", "`interrupt when CONDITION { STEPS }`",
                       "the steps running are cut (a cut step is not done",
                       "`fail \"...\";` (the run fails), `resume;`", "the task `goal` decides",
                       "never an emergency stop or a protective stop",
                       "is an `if` or a `wait until`, not an interrupt", "Stopping the moment someone steps in",
                       "replanning around what changed", "whenever one stops, the other stops",
                       "a joint fault, a confidence that drops and a person's words"):
            assert phrase in prompt, phrase
    grammar = (ROOT / "spec" / "grammar-v2.11.ebnf").read_text(encoding="utf-8")
    for gap in ("REPLANNING", "ANOTHER stops", "FORCE or SLIP", "JOINT FAULT", "CONFIDENCE", "WORDS"):
        assert gap in grammar, gap


def test_the_reference_teaches_charge_forecasts_and_what_stays_out_0058_l4():
    """Decision 0058 (L4): the two reads, one reading for a route, the comparison, a margin only when stated,
    "from there" read before the drive, no live form, a robot with no forecast, and what stays out. One example,
    placeholders only (lessons Z1, Z2: no invented condition, threshold or margin)."""
    text = reference()
    assert text.startswith("# RoboLang 2.13 language reference") and "**charge forecasts**" in text
    section = text[text.index("## Charge forecasts"):text.index("## Taught skills and learned checks")]
    (example,) = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "robolang 2.13;" in example and "measure r charge_needed to home via a, b as need;" in example
    assert "now >= need" in example and not re.search(r"\d", example.replace("2.13", ""))  # no number of its own
    for phrase in ("**`measure r charge_needed to L [via A, B, ...] as need;`**", "**`measure r runtime_left as t;`**",
                   "**A route is ONE reading**", "Never read the legs one by one",
                   "**Compare the charge now with the forecast.**",
                   "**A margin only when the request states one.**", "**\"From there\" is read before the drive.**",
                   "**A forecast is read with `measure`, never watched.**", "`charge forecast known to: <places>`",
                   "`infeasible`", "never replace the forecast with a threshold", "`E309`", "`X614`", "`E204`",
                   "`E217`", "`S239`", "`S012`", "`S261`", "**Not in 2.13**", "predicted chance of success",
                   "person's next move or need", "the charge an action uses", "forecast watched live"):
        assert phrase in section or phrase.replace("**", "") in section, phrase
    assert text.isascii()


def test_the_prompts_teach_charge_forecasts_and_what_stays_out():
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        for phrase in ("Charge forecasts are in the language", "`measure r charge_needed to L via A, B as need;`",
                       "`measure r runtime_left as t;`", "A route is ONE reading with `via`",
                       "never add the legs unless the request asks for the legs",
                       "Compare the charge now with the forecast as two charges",
                       "only when the request states one: never a threshold or a number of your own",
                       "\"From there\" is read before the drive", "send the value as the world reports it",
                       "A request that only reads and tells still needs a goal (E309)",  # D9
                       "`charge forecast known to: PLACES`",
                       "never replace the forecast with a threshold on the charge now",
                       "a predicted chance of success", "a person's next move or need", "the charge an action uses",
                       "a forecast watched live", "What 2.13 cannot say"):
            assert phrase in prompt, phrase
        assert prompt.isascii()
    grammar = (ROOT / "spec" / "grammar-v2.12.ebnf").read_text(encoding="utf-8")
    for gap in ("CHANCE OF SUCCESS", "NEXT MOVE or NEED", "ENERGY OF AN ACTION", "LIVE forecast", "NO drain model"):
        assert gap in grammar, gap


def test_the_prompts_teach_that_a_wait_with_no_limit_cannot_be_written():
    """Erratum D11: Sonnet wrote `timeout 3 d` for "never give up" (x_wait_forever) because the world shows the wait
    ending; both prompts and the reference say a wait with no limit is inexpressible."""
    phrase = "A request to wait with no limit (\"for as long as it takes\", \"never give up\") cannot be represented"
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        assert phrase in prompt and "even when the world shows the wait ending" in prompt
    for path in (ROOT / "docs" / "language-reference.md",
                 ROOT / "src" / "robolang" / "reference" / "language-reference.md"):
        assert "a request to wait with no limit" in path.read_text(encoding="utf-8")


def test_the_reference_teaches_taught_skills_and_learned_checks_and_what_stays_out_0059_l4():
    """Decision 0059 (L4): `version N` only when the request names or describes one and the number from the list, the
    current version for none (the decoy: never add one; `p07`: the current number is also right, erratum O5), a version
    that is not approved never runs, `approved` where it may stand, a learned check read as a label and never replaced
    by a count or a number nobody gave, and what stays out."""
    text = reference()
    assert text.startswith("# RoboLang 2.13 language reference") and "**taught skills and learned checks**" in text
    section = text[text.index("## Taught skills and learned checks"):text.index("## Clock readings")]
    (example,) = re.findall(r"```rob\n(.*?)```", section, flags=re.DOTALL)
    assert "robolang 2.13;" in example and "if approved r press version 2 {" in example
    for phrase in ("**`version N` only when the request names or describes a version.**",
                   "**The number comes from the list**", "**write no `version`**",
                   "Never add a version, not even the\n  current one's number",
                   "the\n  current version's number runs the same press and is also right",
                   "never a wait nobody asked for",
                   "**A version that is not approved never runs.**", "`S278`", "**`approved r ACTION version N`**",
                   "`wait until`", "`pre`", "`choose`", "`E342`", "`E341`", "`S016`", "`infeasible`",
                   "**A learned check is read as a label.**",
                   "`measure r label of shelf_3 using usual_check1 as l;`",
                   "**Never replace a learned check with a count and a number of your own**",
                   "`S239`", "`S012`", "`S232`",
                   "`X615`", "`E202`", "`E204`", "**Not in 2.13**", "**teaching**", "**copying**", "a **macro**",
                   "A program reads what was taught; it never teaches."):
        assert phrase in section, phrase
    assert text.isascii() and "S523" not in text


def test_the_prompts_teach_taught_skills_and_learned_checks_and_what_stays_out():
    for prompt in (bench.load_prompt("full"), bench.load_prompt("minimal")):
        for phrase in ("Taught skills and learned checks are in the language", "`do r press p version 2;`",
                       "only when the request names or describes a version", "write no `version`",
                       "you never add one, not even the current number", "is also right",
                       "no wait nobody asked for", "A version that is not approved never runs (S278)",
                       "`approved r press version 2`", "never a goal, an interrupt or a mission until (E342)",
                       "A version the list does not show is `infeasible`", "A learned check is read as a label",
                       "never replace it with a count compared with a number of your own", "(S239, or S012",
                       "S232", "Teaching a skill from a demonstration, correcting a skill, copying it",
                       "a usual value nobody gave and a macro"):
            assert phrase in prompt, phrase
        assert prompt.isascii()
    grammar = (ROOT / "spec" / "grammar-v2.13.ebnf").read_text(encoding="utf-8")
    assert "version" in grammar and "approved" in grammar
    minimal = bench.load_prompt("minimal")
    assert "then those of spec/grammar-v2.13.ebnf. The twenty-one files" in minimal
    assert minimal.count("RoboLang 2.13 grammar") == 1 and "version N" in minimal or "version" in minimal
