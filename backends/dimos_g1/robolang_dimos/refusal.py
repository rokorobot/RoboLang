"""Static pre-motion refusal and binding checks for the dimOS G1 backend (decision 0061 Y3, Y4).

Compiles `.rob` source through `robolang.ir.compile_source` and checks every step, precondition, and goal
before any simulator starts or any command is sent. Anything outside walking and station arrival is refused
deterministically with its standard RoboLang backend failure code.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from robolang.ir import compile_source, to_dict

from . import (
    S507_SITE_OR_BINDING,
    S508_UNSUPPORTED_STEP,
    S509_UNSUPPORTED_MEASURE,
    S522_UNSUPPORTED_FORECAST,
    S523_UNSUPPORTED_TAUGHT_VERSION,
)

SUPPORTED_STEP_KINDS = frozenset({"move", "wait_for"})
SUPPORTED_ATOM_KINDS = frozenset({"robot_at", "robot_ready"})


class RefusalError(Exception):
    """Structured refusal raised before any robot motion."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message


@dataclass(frozen=True)
class CheckedTask:
    """A validated, single-task IR document approved for dimOS G1 walking execution."""

    ir: dict[str, Any]
    task: dict[str, Any]
    bindings: dict[str, str]
    ir_schema_version: str
    language_version: str


def _check_condition(cond: dict[str, Any], *, where: str) -> None:
    kind = cond.get("kind")
    if kind in ("and", "or"):
        for sub in cond.get("items", ()):
            _check_condition(sub, where=where)
        return
    if kind == "not":
        _check_condition(cond["item"], where=where)
        return
    if kind == "approved":
        raise RefusalError(
            S523_UNSUPPORTED_TAUGHT_VERSION,
            f"{where} uses taught-skill approval condition 'approved', refused by dimos-g1",
        )
    if kind not in SUPPORTED_ATOM_KINDS:
        raise RefusalError(
            S508_UNSUPPORTED_STEP,
            f"{where} uses unsupported condition {kind!r}; dimos-g1 supports {sorted(SUPPORTED_ATOM_KINDS)}",
        )


def _check_step(step: dict[str, Any]) -> None:
    kind = step.get("kind")
    if kind == "read_forecast":
        raise RefusalError(
            S522_UNSUPPORTED_FORECAST,
            f"forecast step {step.get('reading')!r} is refused by dimos-g1",
        )
    if kind in ("measure", "read_charge"):
        raise RefusalError(
            S509_UNSUPPORTED_MEASURE,
            f"{kind!r} steps are refused by dimos-g1 (walking and station arrival only)",
        )
    if kind == "do" and step.get("version") is not None:
        raise RefusalError(
            S523_UNSUPPORTED_TAUGHT_VERSION,
            f"taught-skill versioned step {step.get('action')!r} is refused by dimos-g1",
        )
    if kind == "wait_until":
        raise RefusalError(
            S508_UNSUPPORTED_STEP,
            "step 'wait_until' is refused by dimos-g1 (only 'move' and 'wait_for' duration are supported)",
        )
    if kind not in SUPPORTED_STEP_KINDS:
        raise RefusalError(
            S508_UNSUPPORTED_STEP,
            f"step {kind!r} is refused by dimos-g1 (fixed rubber hands / walking only; "
            f"supported: {sorted(SUPPORTED_STEP_KINDS)})",
        )
    if step.get("on_fail") or step.get("handler"):
        raise RefusalError(
            S508_UNSUPPORTED_STEP,
            f"step {kind!r} failure handler is not supported by dimos-g1",
        )


def check_task(
    source: str,
    *,
    filename: str = "<string>",
    task_name: str | None = None,
    bindings: Mapping[str, str] | None = None,
    known_locations: set[str] | frozenset[str] | None = None,
) -> CheckedTask:
    """Compile `.rob` source, verify bindings, and refuse unsupported constructs before any motion."""
    try:
        res = compile_source(source, filename=filename)
    except Exception as exc:
        raise RefusalError(S507_SITE_OR_BINDING, f"RoboLang compilation failed: {exc}") from exc

    ir = to_dict(res.ir)
    if ir.get("missions"):
        raise RefusalError(S508_UNSUPPORTED_STEP, "missions are refused by dimos-g1 (single task only)")

    tasks = ir.get("tasks", [])
    if not tasks:
        raise RefusalError(S507_SITE_OR_BINDING, "program contains no task")
    if task_name is not None:
        matched = [t for t in tasks if t["name"] == task_name]
        if not matched:
            raise RefusalError(S507_SITE_OR_BINDING, f"task {task_name!r} not found in {filename}")
        task = matched[0]
    else:
        if len(tasks) != 1:
            raise RefusalError(S507_SITE_OR_BINDING, "multiple tasks present; specify task_name")
        task = tasks[0]

    for cond in task.get("preconditions", ()):
        _check_condition(cond, where="precondition")
    for cond in task.get("goal", ()):
        _check_condition(cond, where="goal")
    for step in task.get("steps", ()):
        _check_step(step)

    bound = dict(bindings or {})
    for param in task.get("parameters", ()):
        pname = param["name"]
        ptype = param["type"]
        if pname not in bound:
            raise RefusalError(S507_SITE_OR_BINDING, f"missing binding for parameter {pname!r} ({ptype})")
        if ptype == "location" and known_locations is not None and bound[pname] not in known_locations:
            raise RefusalError(
                S507_SITE_OR_BINDING,
                f"location binding {pname}={bound[pname]!r} is not in site locations {sorted(known_locations)}",
            )

    return CheckedTask(
        ir=ir,
        task=task,
        bindings=bound,
        ir_schema_version=ir["ir_schema_version"],
        language_version=ir["language_version"],
    )


__all__ = ["CheckedTask", "RefusalError", "SUPPORTED_ATOM_KINDS", "SUPPORTED_STEP_KINDS", "check_task"]
