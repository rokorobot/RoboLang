"""
`export-goal`: a RoboLang 1.3 task's goal as a signed Core 0.1 `propose_goal` message
(spec/export-goal-v0.1.md, decision record 0019).

The goal triples and identifiers come from `bridge`; this module adds the envelope, the success
criteria, the constraints, the things and the simulation signature. Nothing is sent: the message is
built and returned. SIMULATION ONLY: the signature is `sim-hmac-sha256` under a published key.
"""

from __future__ import annotations
import hashlib
import re
from dataclasses import dataclass
from decimal import Decimal

from . import bridge, ir
from .core import SIM_HMAC, Key, canonical_bytes, sign_sim
from .measured import convert
from .sim import World
from .sim.ground import GroundError, ground

DEFAULT_MIN_CONFIDENCE = "0.9"
DEFAULT_MAX_AGE = {"value": "10", "unit": "s"}
ACCEPTED_SOURCES = ["any_participant_in_domain"]
MESSAGE_LIFETIME_MS = 30_000
SIM_KEY_LABEL = b"robolang export-goal simulation key 1:"
PARTICIPANT = re.compile(r"rl:[a-z][a-z_]*:[A-Za-z0-9][A-Za-z0-9._:@-]{0,127}")  # an identifier without '#'


def simulation_key(key_ref: str) -> Key:
    """
    The fixed key of a sender, `<participant>#k1`. Its secret is the SHA-256 of a published label
    and the key reference, so anyone can compute it: it shows that a check happens, never who signed.
    """
    participant = key_ref.partition("#")[0]
    return Key(participant, SIM_HMAC, hashlib.sha256(SIM_KEY_LABEL + key_ref.encode("utf-8")).digest())


class ExportError(Exception):
    """
    The goal cannot be exported. `code` is X601 (no Core form), X602 (a thing lacks class or mass), X605 (the task
    has a region limit, which Core carries no form for: RoboLang 1.7, decision 0039 P8) or X606 (the goal has an
    `in_state`: Core 0.2 has no state triples, RoboLang 1.8, decision 0040 A8), X610 (the task has a `together`:
    Core has no start barrier, RoboLang 2.8, decision 0054 P9) X611 (the task reads or asks about people:
    RoboLang 2.9, decision 0055 X7), X612 (the task has a force limit: RoboLang 2.10, decision 0056 F8) or X613 (the
    task has an interrupt: RoboLang 2.11, decision 0057 I10), X614 (the task reads a charge forecast: RoboLang 2.12,
    decision 0058 P9) or X615 (the task names a version of a skill or asks if one is approved: RoboLang 2.13,
    decision 0059 T9).
    `delegate` also raises X608 (the task
    waits for a message: RoboLang 2.1, decision 0043 S8); `export-goal` never does, as a goal holds no message.
    """

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


@dataclass(frozen=True)
class Exported:
    message: dict
    warnings: tuple[str, ...]
    choices: tuple = ()  # RoboLang 2.3: the choices the planner made (sim.choice.Choice), in order


def valid_participant(text: str) -> bool:
    return PARTICIPANT.fullmatch(text) is not None


def default_recipient(task: ir.Task, bindings: dict[str, str]) -> str | None:
    """The Core ID of the only robot parameter's robot; None when the task has none or several."""
    robots = [p.name for p in task.parameters if p.type == "robot"]
    return bridge.core_id("robot", bindings[robots[0]]) if len(robots) == 1 else None


def _criterion(triple: bridge.Triple, verify: ir.Verify | None) -> dict:
    confidence = verify.min_confidence if verify else None
    max_age = verify.max_age if verify else None
    return {
        "kind": "observed",
        **triple.as_dict(),
        "min_confidence": DEFAULT_MIN_CONFIDENCE if confidence is None else ir.decimal_text(confidence),
        "max_age": dict(DEFAULT_MAX_AGE) if max_age is None else
        {"value": ir.decimal_text(max_age.value), "unit": max_age.unit},
        "accepted_sources": list(ACCEPTED_SOURCES),
    }


MAX_REGION_CONSTRAINTS = 8  # Core 0.3 (decision 0063 R2, matching E324)
MIN_PERSON_DISTANCE_M = Decimal("0.5")  # Core 0.3 (decision 0063 R2, matching E339)


def _constraints(task: ir.Task, bindings: dict[str, str] | None = None,
                 core: str = "0.1") -> tuple[list[dict], list[str]]:
    """
    `max_speed` limits in m/s become constraints (others give a warning).
    In Core 0.3 (decision 0063 R2), task-level `no_go_region`, `in_region`, `min_person_distance` (normalized to exact
    SI `"m"`), and `max_contact_force` (normalized to exact SI `"N"`) are exported as typed Core 0.3 constraints.
    """
    constraints, warnings = [], []
    seen_regions: dict[str, str] = {}
    region_count = 0
    seen_separation = False
    seen_contact = False
    for limit in task.safety:
        if isinstance(limit, ir.SafetyLimit):
            if limit.limit.unit == "m/s":
                speed = {"value": ir.decimal_text(limit.limit.value), "unit": "m/s"}
                constraints.append({"kind": "max_speed", "limit": speed})
            else:
                shown = f"{ir.decimal_text(limit.limit.value)} {limit.limit.unit or '(no unit)'}"
                warnings.append(f"skipped {limit.kind} {shown}: Core {core} has only m/s limits")
        elif core == "0.3" and isinstance(limit, ir.RegionLimit):
            assert bindings is not None
            region_id = bridge.core_id("region", bindings[limit.region])
            previous = seen_regions.get(region_id)
            if previous is not None:
                if previous != limit.kind:
                    raise ExportError(
                        "X605",
                        f"region '{bindings[limit.region]}' is constrained as both '{previous}' and '{limit.kind}'; "
                        "Core 0.3 forbids contradictory constraints on the same region",
                    )
                continue
            region_count += 1
            if region_count > MAX_REGION_CONSTRAINTS:
                raise ExportError(
                    "X605",
                    f"the task has more than {MAX_REGION_CONSTRAINTS} region limits; Core 0.3 allows at most "
                    f"{MAX_REGION_CONSTRAINTS}",
                )
            seen_regions[region_id] = limit.kind
            constraints.append({"kind": limit.kind, "region": region_id})
        elif core == "0.3" and isinstance(limit, ir.SeparationLimit):
            if seen_separation:
                raise ExportError("X611", "Core 0.3 allows at most one min_person_distance constraint per goal")
            seen_separation = True
            metres = convert(limit.limit.value, limit.limit.unit, "m")
            if metres < MIN_PERSON_DISTANCE_M:
                raise ExportError(
                    "X611",
                    f"min_person_distance {ir.decimal_text(metres)} m is below the Core 0.3 minimum of 0.5 m",
                )
            constraints.append({"kind": "min_person_distance",
                                "limit": {"value": ir.decimal_text(metres), "unit": "m"}})
        elif core == "0.3" and isinstance(limit, ir.ContactLimit):
            if seen_contact:
                raise ExportError("X612", "Core 0.3 allows at most one max_contact_force constraint per goal")
            seen_contact = True
            newtons = convert(limit.limit.value, limit.limit.unit, "N")
            constraints.append({"kind": "max_contact_force",
                                "limit": {"value": ir.decimal_text(newtons), "unit": "N"}})
    return constraints, warnings


def _things(task: ir.Task, world: World, bindings: dict[str, str]) -> list[dict]:
    things: dict[str, dict] = {}
    for parameter in task.parameters:
        if parameter.type != "object":
            continue
        entity = world.objects[bindings[parameter.name]]
        missing = [name for name, value in (("class", entity.object_class), ("mass", entity.mass)) if value is None]
        if missing:
            raise ExportError(
                "X602",
                f"object '{entity.id}' (parameter '{parameter.name}') has no {' and no '.join(missing)} in the world "
                "file; a Core thing needs both (world_schema_version 1.1)",
            )
        thing_id = bridge.core_id("object", entity.id)
        things[thing_id] = {
            "kind": "thing",
            "id": thing_id,
            "class": entity.object_class,
            "mass": {
                "value": ir.decimal_text(entity.mass.value),
                "unit": entity.mass.unit,
                "uncertainty": ir.decimal_text(entity.mass.uncertainty),
            },
        }
    return list(things.values())


def _hash(*parts: object) -> str:
    return hashlib.sha256(canonical_bytes(list(parts))).hexdigest()


CORE_VERSIONS = ("0.1", "0.2", "0.3")


def _goal_01(task: ir.Task, bindings: dict[str, str]) -> tuple[bridge.Triple, ...]:
    """The triples of a Core 0.1 goal; a goal that needs two or more alternatives says to use --core 0.2 (C8)."""
    try:
        return bridge.goal_triples(task, bindings)
    except bridge.PathsDiffer:
        raise  # its message already says to use --core 0.2
    except bridge.NotExportable as error:
        try:
            count = len(bridge.goal_alternatives(task, bindings))
        except bridge.NotExportable:
            raise error from None
        raise error if count < 2 else bridge.NeedsCore02(error, count) from None


def refuse_taught(task: ir.Task) -> None:
    """X615: the task names a version or asks if one is approved (RoboLang 2.13). `delegate` calls it first."""
    if ir.uses_taught(task):
        raise ExportError("X615", "the task names a version of a skill or asks if one is approved (RoboLang 2.13: "
                                  "'version' or 'approved'): a goal holds no version and no backend keeps one, so "
                                  "the task is refused rather than sent without it")


def refuse_forecast(task: ir.Task) -> None:
    """X614: the task reads a charge forecast (RoboLang 2.12). `delegate` calls it first, as `export_goal` does."""
    if ir.uses_forecast(task):
        raise ExportError("X614", "the task reads a charge forecast (RoboLang 2.12: 'charge_needed' or "
                                  "'runtime_left'): a goal holds no forecast and no backend reports one, so "
                                  "the task is refused rather than sent without it")


def refuse_interrupt(task: ir.Task) -> None:
    """X613: the task has an interrupt (RoboLang 2.11). `delegate` calls it first, as `export_goal` does."""
    if ir.uses_interrupt(task):
        raise ExportError("X613", "the task has an interrupt (RoboLang 2.11: 'interrupt when'): a goal holds no "
                                  "stop that cuts a step and no backend keeps one, so the task is refused rather "
                                  "than sent without it")


def export_goal(task: ir.Task, world: World, *, sender: str, recipient: str | None = None,
                sent_at: str | None = None, core: str = "0.1") -> Exported:
    """
    The signed `propose_goal` message for `task` bound as in `world.task`. `recipient` defaults to the
    task's only robot. `core` is the message version: "0.1" (default), "0.2" (one alternative per path,
    spec/core-v0.2.md), or "0.3" (adds `in_state` triples and task-level region, person-separation, and
    contact-force constraints, spec/core-v0.3.md).
    Raises ExportError, or bridge.NotExportable for a goal without a Core form for that version.
    """
    if core not in CORE_VERSIONS:
        raise ValueError(f"unknown Core version '{core}': use one of {', '.join(CORE_VERSIONS)}")
    refuse_taught(task)  # RoboLang 2.13 (decision 0059 T9): before everything, as the forecast check below
    refuse_forecast(task)  # RoboLang 2.12 (decision 0058 P9): before everything, as the interrupt check below
    refuse_interrupt(task)  # RoboLang 2.11 (decision 0057 I10): before everything; Core has no form for a stop
    if core == "0.3":
        if ir.uses_step_force(task):  # decision 0063 R5: step-level `with at most F` stays refused
            raise ExportError("X612", "the task has a step-level force limit (RoboLang 2.10: 'with at most'): Core "
                                      "0.3 carries task-level max_contact_force only, not per-step force limits, so "
                                      "the task is refused rather than sent without it")
        if ir.reads_person_distance(task):  # decision 0063 R5: live `person_distance` readings stay refused
            raise ExportError("X611", "the task reads a person's distance (RoboLang 2.9: 'person_distance'): Core "
                                      "0.3 carries task-level min_person_distance only, not live person readings, so "
                                      "the task is refused rather than sent without it")
    else:
        if ir.uses_force(task):  # RoboLang 2.10 (decision 0056 F8): first of all; Core 0.1/0.2 has no force limit
            hint = "; Core 0.3 can carry task-level max_contact_force: use --core 0.3" \
                if not ir.uses_step_force(task) else ""
            raise ExportError("X612", "the task has a force limit (RoboLang 2.10: 'max_contact_force' or "
                                      "'with at most'): a goal holds no force and no backend keeps one, so the task "
                                      f"is refused rather than sent without it{hint}")
        if ir.reads_people(task):  # RoboLang 2.9 (decision 0055 X7): Core 0.1/0.2 has no separation constraint
            hint = "; Core 0.3 can carry task-level min_person_distance: use --core 0.3" \
                if not ir.reads_person_distance(task) else ""
            raise ExportError("X611", "the task reads or asks about people (RoboLang 2.9: 'person_distance' or "
                                      "'min_person_distance'): a goal holds no reading of a person and no separation "
                                      "request, and no backend reports people yet, so the task is refused rather than "
                                      f"sent without them{hint}")
    if any(isinstance(step, ir.Together) for _, step in ir.walk(task.steps)):  # RoboLang 2.8 (decision 0054 P9)
        raise ExportError("X610", "the task has a 'together' (RoboLang 2.8): two robots that must start together need "
                                  f"a start barrier, which Core {core} does not have, so the task is refused rather "
                                  "than sent as two goals that would not start at the same time")
    try:  # RoboLang 2.3 (decision 0045 C8): the planner makes the choices and sends the goal with them filled in
        grounded = ground(task, world)
    except GroundError as error:
        raise ExportError(error.code, error.message) from None
    task, world, choices = grounded.task, grounded.world, grounded.choices
    if task.goal_states:
        if core != "0.3":  # never dropped: a goal sent without its state would be a silent goal (A8)
            shown = ", ".join(f'in_state {s.target} "{s.label}"' for s in task.goal_states)
            raise ExportError("X606", f"the goal has {shown}; Core {core} has no state triples, so the task is "
                                      "refused rather than sent without it; Core 0.3 can: use --core 0.3")
        bad = [s for s in task.goal_states if not bridge.valid_state_label(s.label)]
        if bad:
            raise ExportError("X606", f"in_state label for '{bad[0].target}' is not a valid Core 0.3 state_label "
                                      "(must be 1 to 128 characters with no control characters)")
    bindings = dict(world.task.bindings)
    alternatives = bridge.alternative_triples(task, bindings, allow_in_state=(core == "0.3")) \
        if core in ("0.2", "0.3") else ()
    triples = () if core in ("0.2", "0.3") else _goal_01(task, bindings)
    if recipient is None:
        recipient = default_recipient(task, bindings)
    if recipient is None:
        raise ValueError("the task does not have exactly one robot parameter: name the recipient")
    sent_at = sent_at or bridge.core_time(0)
    if task.region_limits and core != "0.3":  # never dropped: a goal sent without its limit would be silent (P8)
        shown = ", ".join(f"{r.kind} {r.region}" for r in task.region_limits)
        raise ExportError("X605", f"the task has region limits ({shown}); Core {core} carries no region limit, so "
                                  "the task is refused rather than sent without them; Core 0.3 can: use --core 0.3")
    constraints, warnings = _constraints(task, bindings, core)
    goal = {
        "kind": "goal",
        "id": f"rl:goal:{task.name}",
        "requested_by": sender,
        **({"alternatives": [{"desired_state": [t.as_dict() for t in alt],
                              "success_criteria": [_criterion(t, task.verify) for t in alt]} for alt in alternatives]}
           if core in ("0.2", "0.3") else
           {"desired_state": [t.as_dict() for t in triples],
            "success_criteria": [_criterion(t, task.verify) for t in triples]}),
        "constraints": constraints,
        "priority": "normal",
    }
    payload = {"goal": goal, "things": _things(task, world, bindings)}
    digest = _hash(sender, recipient, payload)
    message = {
        "schema": "robolang.core.message",
        "schema_version": core,
        "message_id": f"m-{digest[:32]}",
        "conversation_id": f"rl:conv:{digest[32:48]}",
        "sequence": 1,
        "in_reply_to": None,
        "profile": "a2r",
        "type": "propose_goal",
        "sender": sender,
        "recipient": recipient,
        "sent_at": sent_at,
        "expires_at": bridge.core_time_after(sent_at, MESSAGE_LIFETIME_MS),
        "payload": payload,
    }
    key_ref = f"{sender}#k1"
    return Exported(sign_sim(message, key_ref, simulation_key(key_ref)), tuple(warnings), choices)
