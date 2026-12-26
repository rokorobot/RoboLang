"""
Recursive-descent parser for RoboLang v1.1 (spec/grammar.ebnf), v1.2 (spec/grammar-v1.2.ebnf) and
v1.3 (spec/grammar-v1.3.ebnf), v1.4 (spec/grammar-v1.4.ebnf), v1.5 (grammar-v1.5.ebnf), v1.6 (grammar-v1.6.ebnf),
v1.7 (grammar-v1.7.ebnf), v1.8 (grammar-v1.8.ebnf), v1.9 (grammar-v1.9.ebnf), v2.0 (grammar-v2.0.ebnf) and
v2.1 (grammar-v2.1.ebnf).

Produces the AST of `nodes.py` or raises RoboLangError carrying every syntax error found.
After a syntax error the parser resynchronises (see `_resync`) and carries on, so independent
errors in different statements or tasks are all reported. Stages run in order: a lexical error
anywhere in the file is fatal and is reported before any syntax error. It performs no name
binding, type checking or range checking (RL-11C) and never touches an adapter: parsing a file
executes nothing.

A program accepted here is syntactically valid. That says nothing about
whether it is safe to run on a robot.
"""

from __future__ import annotations
from collections import deque
from dataclasses import dataclass
from decimal import Decimal
from itertools import islice
from pathlib import Path
from typing import NoReturn

from . import nodes as ast
from .diagnostics import MAX_ERRORS, Diagnostic, RoboLangError, Severity
from .lexer import Lexer
from .nodes import Span
from .tokens import (
    CHARGE_KIND,
    INTERRUPT_WORD,
    MAX_INTERRUPTS,
    RESUME_WORD,
    FORCE_KEY,
    FORCE_UNITS,
    FORECAST_KINDS,
    VIA_WORD,
    PERSON_KIND,
    SEPARATION_KEY,
    CHOOSE_TYPES,
    CONDITIONS,
    CONDITIONS_V1_3,
    CONDITIONS_V1_8,
    CONDITIONS_V2_1,
    CONDITIONS_V2_13,
    CLOCK_KINDS,
    CLOCK_KINDS_V2_7,
    DAY_TOMORROW,
    DAY_UNIT,
    DURATION_UNITS,
    DURATION_UNITS_V2_7,
    KIND_UNITS,
    KIND_UNITS_V2_2,
    LET_WORD,
    LIVE_CHARGE,
    LIVE_PERSON,
    LIVE_CLOCK,
    MAX_BRANCHES,
    MAX_DAY_OFFSET,
    MAX_EXPRESSION_DEPTH,
    MAX_EXPRESSION_OPERATORS,
    PARAM_TYPES,
    PARAM_TYPES_V1_3,
    REGION_LIMITS,
    SAFETY_KEYS,
    SPEED_UNITS,
    STATEMENTS,
    STATEMENTS_V1_6,
    STATEMENTS_V1_8,
    TOGETHER_WORD,
    TRIGGER_EVERY,
    TRIGGER_ON,
    TRIGGER_PERIOD_UNITS,
    TRIGGER_PERIOD_UNITS_V2_7,
    VERIFY_KEYS,
    WEEKDAYS,
    VERSIONS,
    Token,
    TokenKind,
    since,
)

DEFAULT_VERSION = "1.1"  # the version of a file without a marker
SUPPORTED_VERSIONS = VERSIONS
SUPPORTED_VERSION = DEFAULT_VERSION  # kept for existing imports
MAX_CONDITION_DEPTH = 8  # spec/robolang-v1.2.md section 3.3
MAX_IF_DEPTH = 4  # spec/robolang-v1.4.md section 3.3 (E216)

_NOT_IN_V1_1 = "is documented for v1 but is not part of v1.1"


def _listed(words) -> str:
    return ", ".join(f"'{w}'" for w in words)


# 1.3 atoms with two names: word -> (node, what the first name is, what the second name is)
_PAIR_ATOMS = {
    "object_at": (ast.ObjectAt, "an object name", "a location name"),
    "robot_at": (ast.RobotAt, "a robot name", "a location name"),
    "holding": (ast.Holding, "a robot name", "an object name"),
}


def _versions_text() -> str:
    return f"{', '.join(SUPPORTED_VERSIONS[:-1])} and {SUPPORTED_VERSIONS[-1]}"


@dataclass(frozen=True)
class ParseResult:
    program: ast.Program
    warnings: tuple[Diagnostic, ...]


@dataclass(frozen=True)
class Parsed:
    """
    What the parser found, with recovery. `program` holds only the tasks that parsed without
    error; a task with a syntax error is left out so that it is not validated (no cascades).
    """

    program: ast.Program
    warnings: tuple[Diagnostic, ...]
    errors: tuple[Diagnostic, ...]


class _Stop(Exception):
    """Too many errors: stop parsing."""


class _LostTask(Exception):
    """The rest of the current task cannot be parsed; skip to the next one."""


class _Parser:
    def __init__(self, lexer: Lexer, filename: str):
        self._lexer = lexer
        self._filename = filename
        self._warnings: list[Diagnostic] = []
        self._errors: list[Diagnostic] = []
        self._prev: Token | None = None
        self._buffer: deque[Token] = deque()
        self._language = DEFAULT_VERSION
        self._bound_kinds: dict[str, str] = {}
        self._operators = 0  # operators read so far in the `let` being parsed (RoboLang 2.6)
        self._ifs = 0  # `if` statements open around the one being parsed (RoboLang 1.4)
        self._tok = lexer.next_token()

    # -------- helpers --------

    @property
    def _typed(self) -> bool:
        """True in 1.3 to 1.8 files: goal blocks, outcome atoms and sensor parameters."""
        return self._language in since("1.3")

    @property
    def _branching(self) -> bool:
        """True in 1.4 to 1.8 files: `if`, `else` and `fail`."""
        return self._language in since("1.4")

    @property
    def _handlers(self) -> bool:
        """True in 1.5 to 1.8 files: a step may end with a failure handler `else { ... }`."""
        return self._language in since("1.5")

    @property
    def _values(self) -> bool:
        """True in 1.6 to 1.8 files: `measure`, comparisons, live readings and sending a binding (decision 0036)."""
        return self._language in since("1.6")

    @property
    def _regions(self) -> bool:
        """True in 1.7 and 1.8 files: `@safety no_go_region R;` and `@safety in_region R;` (decision 0039)."""
        return self._language in since("1.7")

    @property
    def _actions(self) -> bool:
        """True in 1.8 files: `do` and `in_state` (decision 0040)."""
        return self._language in since("1.8")

    @property
    def _clock(self) -> bool:
        """True in 1.9 files: `measure r time as t;`, time literals and `clock_time` (decision 0042)."""
        return self._language in since("1.9")

    @property
    def _messages(self) -> bool:
        """True in 2.1 files: the condition `message_received` (decision 0043)."""
        return self._language in since("2.1")

    @property
    def _kinds(self) -> bool:
        """True in 2.2 files: the kinds `fill`, `confidence`, `pressure` and `count` and the unit `%` (0044)."""
        return self._language in since("2.2")

    @property
    def _choosing(self) -> bool:
        """True in 2.3 files: the statement `choose` (decision 0045); the word is recognised by position."""
        return self._language in since("2.3")

    @property
    def _charging(self) -> bool:
        """True in 2.4 files: `measure r charge as c;` and `robot_charge r` (decision 0048), recognised by position."""
        return self._language in since("2.4")

    @property
    def _calc(self) -> bool:
        """True in 2.6 files: `let`, the operators of its expression and `as NAME` on a message (decision 0052)."""
        return self._language in since("2.6")

    @property
    def _dates(self) -> bool:
        """True in 2.7 files: day forms in time literals, `date` and the unit `d` (decision 0053), by position."""
        return self._language in since("2.7")

    @property
    def _concurrent(self) -> bool:
        """True in 2.8 files: the block `together { ... } and { ... }` (decision 0054), recognised by position."""
        return self._language in since("2.8")

    @property
    def _people(self) -> bool:
        """True in 2.9 files: `person_distance` and `@safety min_person_distance` (decision 0055), by position."""
        return self._language in since("2.9")

    @property
    def _forces(self) -> bool:
        """True in 2.10 files: `@safety max_contact_force` and `with at most F` (decision 0056), by position."""
        return self._language in since("2.10")

    @property
    def _interrupting(self) -> bool:
        """True in 2.11 files: the task clause `interrupt when` and the step `resume` (decision 0057), by position."""
        return self._language in since("2.11")

    @property
    def _forecasting(self) -> bool:
        """True in 2.12 files: `measure r charge_needed to L [via ...] as c;` and `runtime_left` (decision 0058)."""
        return self._language in since("2.12")

    @property
    def _teaching(self) -> bool:
        """True in 2.13 files: `do ... version N` and the condition `approved r ACTION version N` (decision 0059)."""
        return self._language in since("2.13")

    @property
    def _kind_units(self) -> dict[str, tuple[str, ...]]:
        return KIND_UNITS_V2_2 if self._kinds else KIND_UNITS

    @property
    def _triggers(self) -> bool:
        """True in 2.5 files: a mission's `every` and `on` trigger (decision 0049), recognised by position."""
        return self._language in since("2.5")

    @property
    def _missions(self) -> bool:
        """True in 2.0 files: the top-level `mission` (decision 0041)."""
        return self._language in since("2.0")

    @property
    def _statements(self) -> tuple[str, ...]:
        if self._actions:
            return STATEMENTS_V1_8
        return STATEMENTS_V1_6 if self._values else STATEMENTS

    def _peek(self) -> Token | None:
        """The token after the current one (the rest of the file is lexed before any task is parsed)."""
        return self._buffer[0] if self._buffer else None

    def _error(self, code: str, message: str, span: Span | None = None) -> NoReturn:
        raise RoboLangError(Diagnostic(code, message, span or self._tok.span, filename=self._filename))

    def _record(self, diagnostic: Diagnostic):
        self._errors.append(diagnostic)
        if len(self._errors) > MAX_ERRORS:  # one more than is listed, so "too many" is known
            raise _Stop

    def _resync(self, error: RoboLangError):
        """
        Record a syntax error and skip to a point where parsing can go on: past the next `;`, or
        up to the next `}`. A missing `;` (E202) skips nothing when the next token already starts
        an item, so the item after it is still parsed. Raises _LostTask at `task` or end of file.
        """
        self._record(error.diagnostic)
        starts = self._at(TokenKind.RBRACE) or self._at(TokenKind.LPAREN)
        starts = starts or self._at(TokenKind.AT_SAFETY) or self._at(TokenKind.AT_VERIFY)
        starts = starts or self._at_keyword(*self._statements, *CONDITIONS, "in_state", "approved", "not", "pre",
                                            "plan")
        starts = starts or (self._branching and self._at_keyword("if", "fail"))
        starts = starts or (self._calc and self._at_word(LET_WORD))
        skip = not (error.code == "E202" and starts)
        while skip and not self._at_boundary():
            self._advance()
        if skip and self._at(TokenKind.SEMICOLON):
            self._advance()
        if self._at(TokenKind.EOF) or self._at_keyword("task", "mission"):
            raise _LostTask

    def _at_boundary(self) -> bool:
        return (
            self._at(TokenKind.SEMICOLON)
            or self._at(TokenKind.RBRACE)
            or self._at(TokenKind.EOF)
            or self._at_keyword("task", "mission")
        )

    def _skip_to_task(self):
        while not (self._at(TokenKind.EOF) or self._at_keyword("task", "mission")):
            self._advance()

    def _warn(self, code: str, message: str, span: Span):
        self._warnings.append(Diagnostic(code, message, span, Severity.WARNING, self._filename))

    def _advance(self) -> Token:
        token = self._tok
        self._prev = token
        self._tok = self._buffer.popleft() if self._buffer else self._lexer.next_token()
        return token

    def _lex_remaining(self):
        """Lex the rest of the file now, so a lexical error anywhere precedes any syntax error."""
        last = self._buffer[-1] if self._buffer else self._tok
        while last.kind is not TokenKind.EOF:
            last = self._lexer.next_token()
            self._buffer.append(last)

    def _found(self) -> str:
        if self._tok.kind is TokenKind.EOF:
            return "end of file"
        return f"'{self._tok.text}'"

    def _at(self, kind: TokenKind) -> bool:
        return self._tok.kind is kind

    def _at_keyword(self, *words: str) -> bool:
        return self._tok.kind is TokenKind.KEYWORD and self._tok.text in words

    def _expect(self, kind: TokenKind, what: str) -> Token:
        if not self._at(kind):
            self._error("E201", f"expected {what}, found {self._found()}")
        return self._advance()

    def _expect_keyword(self, word: str, context: str) -> Token:
        if not self._at_keyword(word):
            self._error("E201", f"expected '{word}' {context}, found {self._found()}")
        return self._advance()

    def _semicolon(self, after: str) -> Token:
        if not self._at(TokenKind.SEMICOLON):
            end = self._prev.span
            here = Span(end.end_line, end.end_column, end.end_line, end.end_column)
            self._error("E202", f"missing ';' after {after}", here)
        return self._advance()

    def _name(self, what: str) -> ast.Name:
        if self._at(TokenKind.KEYWORD):
            self._error("E212", f"'{self._tok.text}' is a reserved word and cannot be used as {what}")
        token = self._expect(TokenKind.IDENT, what)
        return ast.Name(token.text, token.span)

    def _string(self, what: str) -> ast.StringLit:
        token = self._expect(TokenKind.STRING, what)
        return ast.StringLit(token.value, token.span)

    # -------- program --------

    def parse_program(self) -> ParseResult:
        start = self._tok.span
        # The version marker is read token by token: an unsupported version (E213)
        # must be reported without interpreting the rest of the file.
        version = self._version() if self._at_keyword("robolang") else None
        self._lex_remaining()
        tasks = []
        missions = []
        try:
            while not self._at(TokenKind.EOF):
                if self._at_keyword("task"):
                    task = self._task()
                    if task is not None:
                        tasks.append(task)
                    continue
                if self._at_keyword("mission"):  # a reserved word in 2.0 files only
                    mission = self._mission()
                    if mission is not None:
                        missions.append(mission)
                    continue
                if self._at_keyword("robolang"):
                    message = "the version marker may appear only once, before the first task"
                else:
                    message = f"expected 'task' or 'mission', found {self._found()}" if self._missions \
                        else f"expected 'task', found {self._found()}"
                self._record(Diagnostic("E201", message, self._tok.span, filename=self._filename))
                self._skip_to_task()
            if not tasks and not missions and not self._errors:
                self._record(
                    Diagnostic("E210", "no task in file: a program must define at least one task",
                               self._tok.span, filename=self._filename)
                )
        except _Stop:
            pass
        return Parsed(
            ast.Program(version, tuple(tasks), start.to(self._prev.span if self._prev else start), tuple(missions)),
            tuple(self._warnings),
            tuple(self._errors),
        )

    def _version(self) -> ast.VersionDecl:
        start = self._advance()
        if self._at(TokenKind.NUMBER) and self._tok.text not in SUPPORTED_VERSIONS:
            self._error(
                "E213",
                f"unsupported language version {self._tok.text}; "
                f"this front end implements {_versions_text()}",
            )
        number = self._expect(TokenKind.NUMBER, f"a version number after 'robolang' (for example {DEFAULT_VERSION})")
        self._language = number.text
        self._lexer.set_language(self._language)  # the token after ';' is not lexed yet
        end = self._semicolon("the version marker")
        return ast.VersionDecl(number.text, start.span.to(end.span))

    # -------- mission (RoboLang 2.0, decision 0041) --------

    def _mission(self) -> ast.Mission | None:
        """The mission, or None when it has a syntax error (the first error of a mission is recorded, none raised)."""
        before = len(self._errors)
        try:
            mission = self._mission_body()
        except RoboLangError as error:
            if len(self._errors) == before:
                self._record(error.diagnostic)
            self._skip_to_task()
            return None
        return mission if len(self._errors) == before else None

    def _mission_body(self) -> ast.Mission:
        self._bound_kinds = {}
        start = self._advance()
        name = self._name("a mission name")
        self._expect(TokenKind.LPAREN, "'(' after the mission name")
        params = []
        if not self._at(TokenKind.RPAREN):
            params.append(self._param())
            while self._at(TokenKind.COMMA):
                self._advance()
                params.append(self._param())
        self._expect(TokenKind.RPAREN, "',' or ')' in the parameter list")
        self._expect(TokenKind.LBRACE, "'{' to open the mission body")
        repeat = None
        if self._at_keyword("repeat"):
            repeat, runs = self._repeat()
        elif self._at_keyword("run"):
            runs = [self._run()]
            if self._at_keyword("run"):
                self._error("E201", "a mission without 'repeat' has one 'run' line; put several in a 'repeat' block")
        else:
            self._error("E201", f"expected 'repeat' or 'run' in the mission body, found {self._found()}")
        on_failure = self._on_failure() if self._at(TokenKind.IDENT) and self._tok.text == "on" else None
        if self._at_keyword("repeat", "run"):
            self._error("E201", "a mission has one 'repeat' block or one 'run' line, and missions do not nest; "
                                f"found {self._found()} after it")
        end = self._expect(TokenKind.RBRACE, "'}' to close the mission")
        return ast.Mission(name, tuple(params), tuple(runs), repeat, on_failure, start.span.to(end.span))

    def _count(self, where: str) -> ast.Count:
        token = self._expect(TokenKind.NUMBER, f"a whole number {where}")
        if not token.text.isdigit():
            self._error("E201", f"expected a whole number {where}, found '{token.text}'", token.span)
        return ast.Count(int(token.text), token.span)

    def _repeat(self) -> tuple[ast.Repeat, list[ast.RunLine]]:
        start = self._advance()
        max_runs = max_duration = trigger = None
        if self._triggers and self._at_trigger():  # RoboLang 2.5: a trigger and no bound
            trigger = self._trigger()
        elif self._at_keyword("at", "for"):
            while True:
                if self._at_keyword("at"):
                    if max_runs is not None:
                        self._error("E201", "'at most N runs' is given twice")
                    self._advance()
                    self._expect_word("most", "after 'at'")
                    max_runs = self._count("after 'at most'")
                    self._expect_keyword("runs", "after the number of runs")
                elif self._at_keyword("for"):
                    if max_duration is not None:
                        self._error("E201", "'for at most D' is given twice")
                    self._advance()
                    self._expect_keyword("at", "after 'for'")
                    self._expect_word("most", "after 'for at'")
                    max_duration = self._duration("after 'for at most'")
                else:
                    self._error("E201", f"expected 'at most N runs' or 'for at most D' after ',', "
                                        f"found {self._found()}")
                if not self._at(TokenKind.COMMA):
                    break
                self._advance()
                if self._triggers and self._at_trigger():  # RoboLang 2.5: the trigger follows the bounds
                    trigger = self._trigger()
                    break
        if trigger is not None and (self._at(TokenKind.COMMA) or self._at_trigger()):
            self._error("E332", "a repeat has one trigger, and it comes last: after 'at most N runs' and 'for at "
                                f"most D', before '{{' (decision 0049 T1, T8); found {self._found()} after it")
        self._expect(TokenKind.LBRACE, "'{' to open the repeat block")
        runs = []
        while not self._at(TokenKind.RBRACE):
            if not self._at_keyword("run"):
                what = "missions do not nest: a 'repeat' block holds 'run' lines only" \
                    if self._at_keyword("repeat", "mission") else "expected 'run' or '}'"
                self._error("E201", f"{what}, found {self._found()}")
            runs.append(self._run())
        if not runs:
            self._error("E208", "empty repeat: a repeat block must contain at least one 'run' line")
        self._advance()
        until = None
        if self._at_keyword("until"):
            self._advance()
            until = self._condition("a condition after 'until'")
        end = self._semicolon("the repeat statement")  # `};` or `} until CONDITION;`
        return ast.Repeat(max_runs, max_duration, until, start.span.to(end.span), trigger), runs

    def _at_trigger(self) -> bool:
        return self._at_word(TRIGGER_EVERY, TRIGGER_ON)

    def _trigger(self) -> ast.Trigger:
        """`every D [from T]` or `on message_received "CH" [with "TEXT"]` (RoboLang 2.5, decision 0049 T1 to T4)."""
        start = self._advance()
        if start.text == TRIGGER_ON:
            if not self._at_keyword("message_received"):
                self._error("E201", f"expected 'message_received' after 'on' in a repeat, found {self._found()}")
            self._advance()
            channel = self._string("a channel name in quotes after 'message_received'")
            if not self._at_keyword("with"):
                return ast.MessageTrigger(channel, None, start.span.to(channel.span))
            self._advance()
            text = self._string("the message text in quotes after 'with'")
            return ast.MessageTrigger(channel, text, start.span.to(text.span))
        period = self._duration("after 'every'")
        period_units = TRIGGER_PERIOD_UNITS_V2_7 if self._dates else TRIGGER_PERIOD_UNITS
        if period.unit.value not in period_units:
            self._error("E206", f"unknown duration unit '{period.unit.value}' for a period; expected one of "
                                f"{_listed(period_units)}", period.span)
        if not self._at_word("from"):
            return ast.EveryTrigger(period, None, start.span.to(period.span))
        self._advance()
        if not (self._at(TokenKind.TIME) or self._at_day_form()):
            self._error("E201", f"expected a time of day such as 09:00 after 'from'"
                                f"{', or a day and a time such as tomorrow 06:00' if self._dates else ''}, "
                                f"found {self._found()}")
        at = self._time_lit()
        return ast.EveryTrigger(period, at, start.span.to(at.span))

    def _run(self) -> ast.RunLine:
        start = self._advance()
        task = self._name("a task name after 'run'")
        self._expect(TokenKind.LPAREN, "'(' after the task name")
        args = []
        if not self._at(TokenKind.RPAREN):
            args.append(self._name("an argument: a parameter of the mission"))
            while self._at(TokenKind.COMMA):
                self._advance()
                args.append(self._name("an argument: a parameter of the mission"))
        self._expect(TokenKind.RPAREN, "',' or ')' in the argument list")
        end = self._semicolon("the run statement")
        return ast.RunLine(task, tuple(args), start.span.to(end.span))

    def _on_failure(self) -> ast.OnFailure:
        start = self._advance()
        self._expect_word("failure", "after 'on'")
        self._expect(TokenKind.LBRACE, "'{' after 'on failure'")
        if not self._at_keyword("stop", "continue", "retry"):
            self._error("E201", f"expected 'stop;', 'continue;' or 'retry N;' after 'on failure {{', "
                                f"found {self._found()}")
        policy = self._advance()
        retries = self._count("after 'retry'") if policy.text == "retry" else None
        self._semicolon(f"'{policy.text}'")
        end = self._expect(TokenKind.RBRACE, "'}' to close 'on failure'")
        return ast.OnFailure(ast.Name(policy.text, policy.span), retries, start.span.to(end.span))

    # -------- task --------

    def _task(self) -> ast.Task | None:
        """The task, or None when it has a syntax error (every error is recorded, none raised)."""
        before = len(self._errors)
        try:
            task = self._task_body()
        except RoboLangError as error:
            # A structural error after errors already found in this task is most likely a
            # consequence of them: record only the first error of a task's structure.
            if len(self._errors) == before:
                self._record(error.diagnostic)
            self._skip_to_task()
            return None
        except _LostTask:
            self._skip_to_task()
            return None
        return task if len(self._errors) == before else None

    def _task_body(self) -> ast.Task:
        self._bound_kinds = {}  # RoboLang 2.2: binding name -> its kind, as the `measure` steps so far declare them
        start = self._advance()
        name = self._name("a task name")
        self._expect(TokenKind.LPAREN, "'(' after the task name")
        params = []
        if not self._at(TokenKind.RPAREN):
            params.append(self._param())
            while self._at(TokenKind.COMMA):
                self._advance()
                params.append(self._param())
        self._expect(TokenKind.RPAREN, "',' or ')' in the parameter list")
        self._expect(TokenKind.LBRACE, "'{' to open the task body")

        annotations = []
        verify = []
        while self._at(TokenKind.AT_SAFETY) or self._at(TokenKind.AT_VERIFY):
            try:
                if self._at(TokenKind.AT_VERIFY):
                    verify.append(self._verify())
                else:
                    annotations.append(self._annotation())
            except RoboLangError as error:
                self._resync(error)
        pre = self._pre() if self._at_keyword("pre") else None
        goal = self._goal() if self._typed and self._at_keyword("goal") else None
        interrupts = self._interrupt_clauses() if self._interrupting else ()

        if not self._at_keyword("plan"):
            if self._at(TokenKind.AT_SAFETY) or self._at(TokenKind.AT_VERIFY):
                self._error("E208", f"{self._tok.text} annotations must come before the pre block")
            if self._interrupting and self._at_word(INTERRUPT_WORD):
                self._error("E208", "the interrupt clauses must come right after the goal block and before the plan")
            if self._at_keyword("pre"):
                if goal is not None:
                    self._error("E208", "the pre block must come before the goal block")
                self._error("E208", "a task has at most one pre block")
            if self._at_keyword("goal"):
                self._error("E208", "a task has at most one goal block")
            if self._at(TokenKind.RBRACE):
                self._error("E208", "a task must have a plan block")
            self._error("E201", f"expected 'plan', found {self._found()}")
        plan = self._plan()

        blocks = ("pre", "goal", "plan") if self._typed else ("pre", "plan")
        if self._interrupting and self._at_word(INTERRUPT_WORD):
            self._error("E208", "the interrupt clauses must come before the plan block")
        if self._at(TokenKind.AT_SAFETY) or self._at(TokenKind.AT_VERIFY) or self._at_keyword(*blocks):
            order = "pre, goal, then one plan" if self._typed else "pre, then one plan"
            annotations_text = "@safety and @verify annotations" if self._typed else "@safety annotations"
            self._error(
                "E208",
                f"{self._found()} cannot follow the plan block; a task is: {annotations_text}, {order}",
            )
        end = self._expect(TokenKind.RBRACE, "'}' to close the task")
        span = start.span.to(end.span)
        return ast.Task(name, tuple(params), tuple(annotations), pre, plan, span, goal, tuple(verify), interrupts)

    def _interrupt_clauses(self) -> tuple[ast.Interrupt, ...]:
        """`interrupt when CONDITION { STEPS }`, up to four (RoboLang 2.11, decision 0057 I1), after the goal."""
        found: list[ast.Interrupt] = []
        while self._at_word(INTERRUPT_WORD):
            start = self._advance()
            self._expect_word("when", "after 'interrupt'")
            condition = self._condition("a condition after 'interrupt when'")
            body = self._branch("interrupt", handler=True)
            found.append(ast.Interrupt(condition, body, start.span.to(body.span)))
            if len(found) == MAX_INTERRUPTS + 1:  # recorded, not raised: the clause is read
                self._record(Diagnostic(
                    "E340", f"a task has at most {MAX_INTERRUPTS} interrupts (decision 0057 I1); this one has a "
                    "fifth", start.span, filename=self._filename))
        return tuple(found)

    def _param(self) -> ast.Param:
        token = self._tok
        types = PARAM_TYPES_V1_3 if self._typed else PARAM_TYPES
        if self._at_keyword("scalar", "duration"):
            self._error("E211", f"parameter type '{token.text}' {_NOT_IN_V1_1}")
        if self._at(TokenKind.IDENT):
            self._error("E205", f"unknown parameter type '{token.text}'; expected one of {_listed(types)}")
        if not self._at_keyword(*types):
            self._error("E201", f"expected a parameter type ({_listed(types)}), found {self._found()}")
        self._advance()
        name = self._name("a parameter name")
        return ast.Param(ast.ParamType(token.text), name, token.span.to(name.span))

    def _force(self, after: str) -> ast.QuantityLit:
        """`NUMBER N` or `NUMBER kN` (RoboLang 2.10, decision 0056 F2): a force, the only unit dimension that is not a
        reading."""
        number = self._expect(TokenKind.NUMBER, f"a force such as '5 N' {after}")
        if not (self._at(TokenKind.IDENT) and self._tok.text in FORCE_UNITS):
            self._error("E206", f"a force limit takes a force in 'N' or 'kN', found {self._found()}")
        unit = self._advance()
        return ast.QuantityLit(Decimal(number.text), unit.text, number.span.to(unit.span))

    def _skill_version(self, after: str) -> ast.VersionNo:
        """`version N` (RoboLang 2.13, decision 0059 T3, T4): the word and a number; the validator checks it (E341)."""
        if not self._at_keyword("version"):
            self._error("E201", f"expected 'version' {after}, found {self._found()}")
        word = self._advance()
        number = self._expect(TokenKind.NUMBER, "a version number such as '2' after 'version'")
        return ast.VersionNo(Decimal(number.text), word.span.to(number.span))

    def _limit_clause(self) -> ast.QuantityLit | None:
        """`with at most F` after a `grasp` or a declared `do` (RoboLang 2.10, decision 0056 F4, F5), before `else`."""
        if not (self._forces and self._at_keyword("with")):
            return None
        self._advance()
        self._expect_keyword("at", "after 'with': the clause is 'with at most F'")
        self._expect_word("most", "after 'with at'")
        return self._force("after 'with at most'")

    def _annotation(self) -> ast.SafetyAnnotation | ast.RegionAnnotation | ast.SeparationAnnotation \
            | ast.ContactAnnotation:
        start = self._advance()
        key = self._tok
        keys = (*SAFETY_KEYS, *REGION_LIMITS) if self._regions else SAFETY_KEYS
        keys = (*keys, SEPARATION_KEY) if self._people else keys
        keys = (*keys, FORCE_KEY) if self._forces else keys
        if self._forces and self._at(TokenKind.IDENT) and key.text == FORCE_KEY:  # decision 0056 F3
            self._advance()
            force = self._force(f"after '{key.text}'")
            end = self._semicolon("the @safety annotation")
            return ast.ContactAnnotation(ast.Name(key.text, key.span), force, start.span.to(end.span))
        if self._people and self._at(TokenKind.IDENT) and key.text == SEPARATION_KEY:  # decision 0055 X5
            self._advance()
            number = self._expect(TokenKind.NUMBER, f"a distance such as '2 m' after '{key.text}'")
            if not (self._at(TokenKind.IDENT) and self._tok.text in KIND_UNITS["distance"]):
                self._error("E206", f"'{key.text}' takes a distance in 'm', 'cm' or 'mm', found {self._found()}")
            unit = self._advance()
            distance = ast.QuantityLit(Decimal(number.text), unit.text, number.span.to(unit.span))
            end = self._semicolon("the @safety annotation")
            return ast.SeparationAnnotation(ast.Name(key.text, key.span), distance, start.span.to(end.span))
        if self._regions and self._at_keyword(*REGION_LIMITS):
            self._advance()
            region = self._name(f"a region name after '{key.text}'")
            end = self._semicolon("the @safety annotation")
            return ast.RegionAnnotation(ast.Name(key.text, key.span), region, start.span.to(end.span))
        if self._at_keyword("no_go_region", "require_guard"):
            self._error("E211", f"'@safety {key.text}' {_NOT_IN_V1_1}")
        if not self._at(TokenKind.IDENT):
            self._error("E201", f"expected a @safety key ({_listed(keys)}), found {self._found()}")
        if key.text not in SAFETY_KEYS:
            self._error("E207", f"unknown @safety key '{key.text}'; expected one of {_listed(keys)}")
        self._advance()

        number = self._expect(TokenKind.NUMBER, f"a number after '{key.text}'")
        if self._at(TokenKind.SPEED_UNIT):
            unit = self._advance()
            speed = ast.Speed(Decimal(number.text), ast.SpeedUnit(unit.text), number.span.to(unit.span))
        elif self._at(TokenKind.IDENT):
            self._error("E206", f"unknown speed unit '{self._tok.text}'; expected one of {_listed(SPEED_UNITS)}")
        else:
            speed = ast.Speed(Decimal(number.text), None, number.span)
            self._warn(
                "W401",
                f"'{key.text}' has no unit; write 'm/s' or 'rad/s'. "
                "A unitless limit is deprecated and is never treated as an enforced limit",
                number.span,
            )
        end = self._semicolon("the @safety annotation")
        return ast.SafetyAnnotation(ast.Name(key.text, key.span), speed, start.span.to(end.span))

    def _verify(self) -> ast.VerifyAnnotation:
        """`@verify min_confidence <decimal>;` or `@verify max_age <duration>;` (RoboLang 1.3)."""
        start = self._advance()
        key = self._tok
        if not self._at(TokenKind.IDENT):
            self._error("E201", f"expected a @verify key ({_listed(VERIFY_KEYS)}), found {self._found()}")
        if key.text not in VERIFY_KEYS:
            self._error("E207", f"unknown @verify key '{key.text}'; expected one of {_listed(VERIFY_KEYS)}")
        self._advance()
        if key.text == "max_age":
            duration = self._duration("after 'max_age'")
            value, value_span = duration, duration.span
        else:
            number = self._expect(TokenKind.NUMBER, "a decimal number after 'min_confidence'")
            value, value_span = Decimal(number.text), number.span
        end = self._semicolon("the @verify annotation")
        return ast.VerifyAnnotation(ast.Name(key.text, key.span), value, value_span, start.span.to(end.span))

    def _pre(self) -> ast.PreBlock:
        start = self._advance()
        self._expect(TokenKind.LBRACE, "'{' after 'pre'")
        conditions = []
        while not self._at(TokenKind.RBRACE):
            try:
                conditions.append(self._condition("a condition or '}'"))
                self._semicolon("the condition")
            except RoboLangError as error:
                self._resync(error)
        end = self._advance()
        return ast.PreBlock(tuple(conditions), start.span.to(end.span))

    def _goal(self) -> ast.GoalBlock:
        start = self._advance()
        self._expect(TokenKind.LBRACE, "'{' after 'goal'")
        conditions = []
        while not self._at(TokenKind.RBRACE):
            conditions.append(self._condition("a condition or '}'"))
            self._semicolon("the condition")
        if not conditions:
            self._error("E208", "empty goal: a goal block must contain at least one condition")
        end = self._advance()
        return ast.GoalBlock(tuple(conditions), start.span.to(end.span))

    def _plan(self) -> ast.PlanBlock:
        start = self._advance()
        self._expect(TokenKind.LBRACE, "'{' after 'plan'")
        statements = []
        before = len(self._errors)
        while not self._at(TokenKind.RBRACE):
            try:
                if not self._stray_goal():
                    statements.append(self._statement())
            except RoboLangError as error:
                self._resync(error)
        if not statements and len(self._errors) == before:
            self._error("E208", "empty plan: a plan must contain at least one statement")
        end = self._advance()
        return ast.PlanBlock(tuple(statements), start.span.to(end.span))

    # -------- conditions --------

    def _condition(self, expected: str) -> ast.Condition:
        """One atom in 1.1; a combined condition in 1.2 and later (spec/robolang-v1.2.md section 3)."""
        if self._language == "1.1":
            return self._atom(expected)
        start = self._tok
        condition, depth = self._combined(expected, start, 0)
        if depth > MAX_CONDITION_DEPTH:
            self._too_deep(start)
        return condition

    def _too_deep(self, start: Token) -> NoReturn:
        self._error(
            "E215",
            f"condition is deeper than {MAX_CONDITION_DEPTH} levels; "
            "each 'not', each '( )' and each and/or chain is a level",
            start.span,
        )

    def _combined(self, expected: str, start: Token, groups: int) -> tuple[ast.Condition, int]:
        """Operands joined by one operator word, and the depth of the result (section 3.3)."""
        first, depth = self._operand(expected, start, groups)
        if not self._at_keyword("and", "or"):
            return first, depth
        word = self._tok.text
        operands = [first]
        while self._at_keyword(word):
            self._advance()
            operand, operand_depth = self._operand(f"a condition after '{word}'", start, groups)
            operands.append(operand)
            depth = max(depth, operand_depth)
        if self._at_keyword("and", "or"):
            other = self._tok.text
            self._error(
                "E214",
                f"'{other}' cannot follow '{word}' at the same level; "
                f"group with parentheses, for example '(a {word} b) {other} c'",
            )
        node = ast.And if word == "and" else ast.Or
        return node(tuple(operands), operands[0].span.to(operands[-1].span)), depth + 1

    def _operand(self, expected: str, start: Token, groups: int) -> tuple[ast.Condition, int]:
        """`not` operand, `( condition )` or an atom. `groups` counts the open `not` and `(`."""
        if not (self._at_keyword("not") or self._at(TokenKind.LPAREN)):
            return self._atom(expected), 0
        if groups == MAX_CONDITION_DEPTH:
            self._too_deep(start)  # depth is at least the number of open groups
        token = self._advance()
        if token.kind is TokenKind.LPAREN:
            inner, depth = self._combined("a condition after '('", start, groups + 1)
            self._expect(TokenKind.RPAREN, "')' to close the group")
            return inner, depth + 1
        operand, depth = self._operand("a condition after 'not'", start, groups + 1)
        return ast.Not(operand, token.span.to(operand.span)), depth + 1

    def _atom(self, expected: str) -> ast.Condition:
        token = self._tok
        atoms = CONDITIONS_V2_13 if self._teaching else CONDITIONS_V2_1 if self._messages \
            else CONDITIONS_V1_8 if self._actions else CONDITIONS_V1_3 if self._typed else CONDITIONS
        if self._at_keyword("message_received") and not self._messages:
            self._error("E211", f"'message_received' {_NOT_IN_V1_1}")
        if self._values and (self._at(TokenKind.IDENT) or (self._clock and self._at_keyword(*LIVE_CLOCK))):
            return self._compare(atoms)
        if self._at(TokenKind.IDENT):
            self._error("E204", f"unknown condition '{token.text}'; expected one of {_listed(atoms)}")
        if not self._at_keyword(*atoms):
            self._error("E201", f"expected {expected}, found {self._found()}")
        self._advance()

        if token.text == "message_received":  # RoboLang 2.1 (decision 0043 S1)
            channel = self._string("a channel name in quotes after 'message_received'")
            text = None
            if self._at_keyword("with"):
                self._advance()
                text = self._string("the message text in quotes after 'with'")
            last = (text or channel).span
            binding = None
            if self._calc and self._at_keyword("as"):  # RoboLang 2.6 (decision 0052 C6): the text that arrived
                self._advance()
                binding = self._name("a binding name after 'as'")
                last = binding.span
            return ast.MessageReceived(channel, text, token.span.to(last), binding)
        if token.text == "approved":  # RoboLang 2.13 (decision 0059 T4): `approved r ACTION version N`
            robot = self._name("a robot name after 'approved'")
            action = self._name("an action name after the robot")
            number = self._skill_version("after the action name")
            return ast.Approved(robot, action, number, token.span.to(number.span))
        if token.text == "in_state":  # RoboLang 1.8 (decision 0040 A2)
            target = self._name("an object or location name after 'in_state'")
            label = self._string("a state label in quotes after the name")
            return ast.InState(target, label, token.span.to(label.span))
        if token.text == "sensor_ok":
            sensor = self._sensor("sensor_ok")
            return ast.SensorOk(sensor, token.span.to(sensor.span))
        if token.text in _PAIR_ATOMS:
            node, first, second = _PAIR_ATOMS[token.text]
            one = self._name(f"{first} after '{token.text}'")
            other = self._name(second)
            return node(one, other, token.span.to(other.span))
        name = self._name(f"a name after '{token.text}'")
        node = {"robot_ready": ast.RobotReady, "region_clear": ast.RegionClear, "object_exists": ast.ObjectExists}
        return node[token.text](name, token.span.to(name.span))

    def _compare(self, atoms: tuple[str, ...]) -> ast.Compare:
        """
        `NAME OP operand` or `KIND of NAME using NAME OP operand` (RoboLang 1.6, decision 0036 V6 and V4). The left
        side is a binding or a live reading; the right side a quantity, a string or a binding.
        """
        token, after = self._tok, self._peek()
        live = token.text in self._kind_units and after is not None and after.kind is TokenKind.IDENT \
            and after.text == "of"
        if self._clock and self._at_keyword(*LIVE_CLOCK):  # RoboLang 1.9 (decision 0042 T6)
            self._advance()
            left = ast.LiveClock(ast.Name(token.text, token.span), token.span)
        elif self._charging and token.text == LIVE_CHARGE and after is not None and after.kind is TokenKind.IDENT:
            self._advance()  # RoboLang 2.4 (decision 0048 S3): by position; `robot_charge < 5 %` is still a binding
            robot = self._name("a robot name after 'robot_charge'")
            left = ast.LiveCharge(ast.Name(token.text, token.span), robot, token.span.to(robot.span))
        elif self._people and token.text == LIVE_PERSON and after is not None and after.kind is TokenKind.IDENT:
            self._advance()  # RoboLang 2.9 (decision 0055 X4): by position; `person_distance < 3 m` is a binding
            robot = self._name("a robot name after 'person_distance'")
            self._expect_keyword("using", "after the robot name")
            sensor = self._sensor("using")
            left = ast.LivePerson(ast.Name(token.text, token.span), robot, sensor, token.span.to(sensor.span))
        elif live:
            left = self._live()
        elif after is not None and after.kind is TokenKind.OPERATOR:
            left = self._name("a binding name")
        else:
            self._error("E204", f"unknown condition '{token.text}'; expected one of {_listed(atoms)}, or a comparison "
                                "such as 't < 60 degC' (a binding name, an operator, a value)")
        if not self._at(TokenKind.OPERATOR):
            self._error("E201", f"expected a comparison operator ('<', '<=', '>', '>=', '==' or '!=') after "
                                f"the live reading, found {self._found()}")
        op = self._advance()
        counted = self._kinds and (left.kind.text if isinstance(left, ast.LiveReading)
                                   else self._bound_kinds.get(getattr(left, "text", None))) == "count"
        if self._clock and (self._at(TokenKind.TIME) or self._at_day_form()):  # 1.9 (0042 T2); 2.7 (0053 D1)
            right = self._time_lit()
        elif self._dates and self._at(TokenKind.DATE):  # RoboLang 2.7 (decision 0053 D3)
            right = self._date_lit()
        elif self._at(TokenKind.NUMBER):
            right = self._quantity(bare_ok=counted)  # RoboLang 2.2: a bare number is a count's literal, and only its
        elif self._at(TokenKind.STRING):
            right = self._string("a string")
        elif self._at(TokenKind.IDENT):
            right = self._name("a binding name")
        else:
            self._error("E201", f"expected a quantity such as '60 degC', a string or a binding name after "
                                f"'{op.text}', found {self._found()}")
        return ast.Compare(left, op.text, right, left.span.to(right.span))

    def _time_lit(self) -> ast.TimeLit:
        """
        `HH:MM` or `HH:MM:SS` (the lexer has checked the form and the ranges, E105); in 2.7 files also with its day in
        front (decision 0053 D1): `tomorrow 06:00`, `+4d 08:00` (0 to 366, E336) or `friday 08:30`.
        """
        start = self._tok
        day = None
        if self._at_day_form():
            day = self._day()
        token = self._advance()
        hours, minutes, *seconds = (int(part) for part in token.text.split(":"))
        return ast.TimeLit(hours * 3600 + minutes * 60 + (seconds[0] if seconds else 0), start.span.to(token.span),
                           day)

    def _at_day_form(self) -> bool:
        """
        A day word, or `+N d`, followed by a time of day (RoboLang 2.7, decision 0053 D1, D9). The words are recognised
        by this position only: `monday` followed by anything else is a name, and `+` opens a day only before
        `N d HH:MM`.
        """
        if not self._dates:
            return False
        ahead = list(islice(self._buffer, 3))
        if self._at(TokenKind.IDENT) and self._tok.text in (DAY_TOMORROW, *WEEKDAYS):
            return bool(ahead) and ahead[0].kind is TokenKind.TIME
        return (self._at(TokenKind.PLUS) and len(ahead) == 3 and ahead[0].kind is TokenKind.NUMBER
                and ahead[1].kind is TokenKind.IDENT and ahead[1].text == DAY_UNIT
                and ahead[2].kind is TokenKind.TIME)

    def _day(self) -> int | str:
        """The day of a day form (`_at_day_form` is true): `tomorrow` is 1, `+Nd` is N (0 to 366), else a weekday."""
        token = self._advance()
        if token.kind is TokenKind.IDENT:
            return 1 if token.text == DAY_TOMORROW else token.text
        number = self._advance()
        self._advance()  # the `d`
        if not number.text.isdigit() or int(number.text) > MAX_DAY_OFFSET:
            self._error("E336", f"'+{number.text}d' is not a day offset: write a whole number of days from 0 to "
                                f"{MAX_DAY_OFFSET} (decision 0053 D9)", token.span.to(number.span))
        return int(number.text)

    def _date_lit(self) -> ast.DateLit:
        token = self._advance()
        return ast.DateLit(token.text, token.span)

    def _live(self) -> ast.LiveReading:
        """`KIND of OBJECT using SENSOR`: a reading taken whenever the enclosing `wait until` is evaluated."""
        kind = self._kind()
        self._expect_word("of", "after the kind")
        obj = self._name("an object name after 'of'")
        self._expect_keyword("using", "after the object name")
        sensor = self._sensor("using")
        return ast.LiveReading(kind, obj, sensor, kind.span.to(sensor.span))

    def _measure_forecast(self, start: Token, robot: ast.Name) -> ast.MeasureForecast:
        """
        `measure r charge_needed to L [via A, B, ...] as NAME;` or `measure r runtime_left as NAME;` (RoboLang 2.12,
        decision 0058 P2, P3). A forecast has no object and no sensor; `via` is recognised by position.
        """
        kind = self._advance()
        target, via = None, []
        if kind.text == "charge_needed":
            self._expect_keyword("to", "after 'charge_needed': the place the drive ends at")
            target = self._name("a location name after 'to'")
            if self._at(TokenKind.IDENT) and self._tok.text == VIA_WORD:
                self._advance()
                via.append(self._name("a location name after 'via'"))
                while self._at(TokenKind.COMMA):
                    self._advance()
                    via.append(self._name("a location name after ','"))
            self._expect_keyword("as", "after the route: the forecast is bound to a name")
        else:
            self._expect_keyword("as", "after the kind: the forecast is bound to a name (it has no 'to', no 'of' and "
                                       "no 'using')")
        binding = self._name("a binding name after 'as'")
        handler, end = self._end("the measure statement")
        return ast.MeasureForecast(robot, ast.Name(kind.text, kind.span), target, tuple(via), binding,
                                   start.span.to(end.span), handler)

    def _kind(self) -> ast.Name:
        """A measured kind: `temperature`, `mass`, `distance` or `label` (2.2: also `fill`, `confidence`, `pressure` and
        `count`). Kinds are names, recognised here only."""
        token = self._tok
        if self._at(TokenKind.IDENT) and token.text not in self._kind_units:
            kinds = (*self._kind_units, *(CLOCK_KINDS_V2_7 if self._dates else CLOCK_KINDS)) if self._clock \
                else self._kind_units
            kinds = (*kinds, CHARGE_KIND) if self._charging else kinds
            kinds = (*kinds, PERSON_KIND) if self._people else kinds
            kinds = (*kinds, *FORECAST_KINDS) if self._forecasting else kinds
            self._error("E217", f"unknown measured kind '{token.text}'; expected one of {_listed(kinds)}")
        if not self._at(TokenKind.IDENT):
            self._error("E201", f"expected a measured kind ({_listed(self._kind_units)}), found {self._found()}")
        self._advance()
        return ast.Name(token.text, token.span)

    def _expect_word(self, word: str, context: str) -> Token:
        """A word that is not reserved (`of`), recognised by its position."""
        if not (self._at(TokenKind.IDENT) and self._tok.text == word):
            self._error("E201", f"expected '{word}' {context}, found {self._found()}")
        return self._advance()

    def _quantity(self, bare_ok: bool = False) -> ast.QuantityLit:
        """
        `NUMBER UNIT` with a unit of any kind; whether it fits the compared kind is a static rule (E319). In a 2.2
        comparison of a count (`bare_ok`) a number without a unit is read too, as the literal of a count; for any other
        kind the unit is required (E206, decision 0044 D3).
        """
        number = self._advance()
        units = list(dict.fromkeys(unit for each in self._kind_units.values() for unit in each))
        if self._forces:  # RoboLang 2.10 (decision 0056 F2): a force is never compared with another dimension (E319)
            units += FORCE_UNITS
        if self._clock:  # RoboLang 1.9 (decision 0042 T2): an elapsed time compares with a duration
            units += DURATION_UNITS_V2_7 if self._dates else DURATION_UNITS  # 2.7: also `d` (decision 0053 D4)
        if self._at(TokenKind.IDENT) and self._tok.text in units:
            unit = self._advance()
            return ast.QuantityLit(Decimal(number.text), unit.text, number.span.to(unit.span))
        if self._kinds and self._at(TokenKind.PERCENT):
            unit = self._advance()
            return ast.QuantityLit(Decimal(number.text), unit.text, number.span.to(unit.span))
        if bare_ok and not (self._at(TokenKind.IDENT) or self._at(TokenKind.SPEED_UNIT)):
            return ast.QuantityLit(Decimal(number.text), None, number.span)
        if self._at(TokenKind.IDENT) or self._at(TokenKind.SPEED_UNIT):
            self._error("E206", f"unknown unit '{self._tok.text}'; expected one of {_listed(units)}")
        end = number.span
        self._error("E206", f"quantity '{number.text}' has no unit; expected one of {_listed(units)}",
                    Span(end.end_line, end.end_column, end.end_line, end.end_column))

    def _sensor(self, after: str) -> ast.StringLit | ast.Name:
        """A quoted sensor name in 1.1 and 1.2; a sensor parameter in 1.3 and 1.4 (a string is read, then E310)."""
        if not self._typed:
            return self._string(f"a sensor name in quotes after '{after}'")
        if self._at(TokenKind.STRING):
            return self._string("a sensor parameter")
        return self._name(f"a sensor parameter name after '{after}'")

    # -------- statements --------

    def _statement(self) -> ast.Statement:
        token = self._tok
        if self._at(TokenKind.AT_SAFETY):
            self._error("E211", f"'@safety' between statements {_NOT_IN_V1_1}; annotate the task instead")
        if self._choosing and self._at(TokenKind.IDENT) and token.text == "choose":  # RoboLang 2.3 (decision 0045 C1)
            self._advance()
            return self._choose(token)
        if self._interrupting and self._at(TokenKind.IDENT) and token.text == RESUME_WORD:  # RoboLang 2.11 (0057 I7)
            self._advance()
            end = self._semicolon("the resume statement")
            return ast.Resume(token.span.to(end.span))
        if self._concurrent and self._at(TokenKind.IDENT) and token.text == TOGETHER_WORD:  # RoboLang 2.8 (0054 P1)
            self._advance()
            return self._together(token)
        if self._calc and self._at(TokenKind.IDENT) and token.text == LET_WORD:  # RoboLang 2.6 (decision 0052 C1)
            self._advance()
            return self._let(token)
        if self._at(TokenKind.IDENT):
            self._error("E203", f"unknown statement '{token.text}'; expected one of {_listed(self._statements)}")
        if self._branching and self._at_keyword("if", "fail"):
            self._advance()
            return self._if(token) if token.text == "if" else self._fail(token)
        if not self._at_keyword(*self._statements):
            self._error("E201", f"expected a statement or '}}', found {self._found()}")
        self._advance()
        return getattr(self, f"_{token.text}")(token)

    def _word(self, word: str, context: str) -> Token:
        """A word recognised by its position, not reserved (RoboLang 2.3: `from`, `where`, `nearest`, ...)."""
        if not (self._at(TokenKind.IDENT) and self._tok.text == word):
            self._error("E201", f"expected '{word}' {context}, found {self._found()}")
        return self._advance()

    def _at_word(self, *words: str) -> bool:
        return self._at(TokenKind.IDENT) and self._tok.text in words

    def _choose(self, start: Token) -> ast.Choose:
        """
        `choose TYPE NAME from CANDIDATES [where C] [nearest to X | farthest from X] else { ... }` (RoboLang 2.3,
        decision 0045 C1 to C6). CANDIDATES is `(a, b, c)`, `objects at L` or `robots`. The `else` is mandatory (E316).
        """
        if not self._at_keyword(*CHOOSE_TYPES):
            self._error("E201", f"expected the type of the choice ({_listed(CHOOSE_TYPES)}) after 'choose', "
                                f"found {self._found()}")
        kind = ast.Name(self._tok.text, self._advance().span)
        name = self._name("a name for the chosen entity")
        self._word("from", "after the name: the candidates follow")
        end = self._tok
        if self._at(TokenKind.LPAREN):
            self._advance()
            names = [self._name("a candidate name")]
            while self._at(TokenKind.COMMA):
                self._advance()
                names.append(self._name("a candidate name after ','"))
            close = self._expect(TokenKind.RPAREN, "')' to close the list of candidates")
            source: ast.ChooseList | ast.ObjectsAt | ast.AllRobots = ast.ChooseList(tuple(names),
                                                                                   end.span.to(close.span))
        elif self._at_word("objects"):
            self._advance()
            self._expect_keyword("at", "after 'objects'")
            place = self._name("a location name after 'objects at'")
            source = ast.ObjectsAt(place, end.span.to(place.span))
        elif self._at_word("robots"):
            source = ast.AllRobots(self._advance().span)
        else:
            self._error("E201", f"expected the candidates: a list '(a, b)', 'objects at LOCATION' or 'robots', "
                                f"found {self._found()}")
        where = None
        if self._at_word("where"):
            self._advance()
            where = self._condition("a condition after 'where'")
        order = None
        if self._at_word("nearest", "farthest"):
            word = self._advance()
            if word.text == "nearest":
                self._expect_keyword("to", "after 'nearest'")
            else:
                self._word("from", "after 'farthest'")
            reference = self._name(f"a location, robot or object name after '{word.text}'")
            order = ast.ChooseOrder(ast.Name(word.text, word.span), reference, word.span.to(reference.span))
        if not self._at_keyword("else"):
            self._error("E316", "a 'choose' needs an 'else' that says what happens when no candidate is left "
                                f"(decision 0045 C6): add 'else {{ ... fail \"...\"; }}', found {self._found()}")
        else_token = self._advance()
        if self._ifs == MAX_IF_DEPTH:  # recorded, not raised, as for a step's `else`
            self._record(Diagnostic(
                "E216", f"a choose's 'else' is nested deeper than {MAX_IF_DEPTH} levels; an 'if' and an 'else' "
                "each count as one", else_token.span, filename=self._filename))
        self._ifs += 1
        try:
            handler = self._branch("else", handler=True)
        finally:
            self._ifs -= 1
        return ast.Choose(kind, name, source, where, order, start.span.to(handler.span), handler)

    def _fail(self, start: Token) -> ast.Fail:
        reason = self._string("a reason in quotes after 'fail'")
        end = self._plain_end("fail", "the fail statement")
        return ast.Fail(reason, start.span.to(end.span))

    def _if(self, start: Token) -> ast.If:
        """`if C { ... }`, then `else { ... }` or `else if ...` (spec/robolang-v1.4.md section 3)."""
        if self._ifs == MAX_IF_DEPTH:  # recorded, not raised: the if is still read, so its braces stay balanced
            self._record(Diagnostic(
                "E216", f"'if' is nested deeper than {MAX_IF_DEPTH} levels; "
                "an 'else if' is a nested 'if' too", start.span, filename=self._filename))
        condition = self._condition("a condition after 'if'")
        self._ifs += 1
        try:
            then = self._branch("if")
            orelse = None
            if self._at_keyword("else"):
                else_token = self._advance()
                if self._at_keyword("if"):
                    inner = self._advance()
                    nested = self._if(inner)
                    orelse = ast.Branch(None, (nested,), else_token.span.to(nested.span))
                else:
                    orelse = self._branch("else")
        finally:
            self._ifs -= 1
        return ast.If(condition, then, orelse, start.span.to((orelse or then).span))

    def _together(self, start: Token) -> ast.Together:
        """
        `together { STEPS } and { STEPS } [and { STEPS }] [else { ... }]` (RoboLang 2.8, decision 0054 P1, P5): 2 to 8
        branches, each a sequence of statements with no goal block; the optional `else` is a failure handler as for
        any other step. The block counts as one nesting level, as an `if` does (E216).
        """
        if self._ifs == MAX_IF_DEPTH:  # recorded, not raised, as for `if`
            self._record(Diagnostic(
                "E216", f"'together' is nested deeper than {MAX_IF_DEPTH} levels; an 'if', a step's 'else' and a "
                "'together' each count as one", start.span, filename=self._filename))
        self._ifs += 1
        try:
            branches = [self._branch("together", together=True)]
            while self._at_keyword("and"):
                self._advance()
                branches.append(self._branch("together", together=True))
            if len(branches) < 2:  # recorded, not raised: the block is read, so its braces stay balanced
                self._record(Diagnostic(
                    "E201", "a 'together' needs at least two branches: write 'together { ... } and { ... }' "
                    "(decision 0054 P1)", start.span, filename=self._filename))
            if len(branches) > MAX_BRANCHES:
                self._record(Diagnostic(
                    "E338", f"a 'together' has at most {MAX_BRANCHES} branches; this one has {len(branches)} "
                    "(decision 0054 P1)", start.span, filename=self._filename))
            handler = None
            if self._handlers and self._at_keyword("else"):
                self._advance()
                handler = self._branch("else", handler=True)
        finally:
            self._ifs -= 1
        return ast.Together(tuple(branches), start.span.to((handler or branches[-1]).span), handler)

    def _stray_goal(self, handler: bool = False, together: bool = False) -> bool:
        """In a 1.4 or 1.5 plan or branch, a `goal` block that is not first in a branch: read it and report E208."""
        if not (self._branching and self._at_keyword("goal")):
            return False
        span = self._tok.span
        self._goal()
        message = "a goal block may appear only as the first item inside an if or else branch"
        if together:
            self._record(Diagnostic("E338", "a 'goal' block cannot stand in a branch of 'together': the task's goal is "
                                            "checked after the block (decision 0054 P7)", span,
                                    filename=self._filename))
            return True
        if handler:
            message = ("a failure handler has no goal block: it recovers and reaches the task's goal, or cleans up "
                       "and ends in 'fail' (decision 0034)")
        self._record(Diagnostic("E208", message, span, filename=self._filename))
        return True

    def _branch(self, word: str, handler: bool = False, together: bool = False) -> ast.Branch:
        """
        `{ [goal { ... }] statement... }`: an if or else body; a failure handler has no goal (decision 0034), and nor
        has a branch of `together` (RoboLang 2.8, decision 0054 P7).
        """
        start = self._expect(TokenKind.LBRACE, f"'{{' to open the {word} branch")
        handler = handler or together
        goal = self._goal() if self._at_keyword("goal") and not handler else None
        statements = []
        before = len(self._errors)
        while not self._at(TokenKind.RBRACE):
            try:
                if not self._stray_goal(handler, together):
                    statements.append(self._statement())
            except RoboLangError as error:
                self._resync(error)
        end = self._advance()
        if not statements and len(self._errors) == before:  # recorded, not raised: the branch is already closed
            self._record(Diagnostic("E208", f"empty {word} branch: a branch must contain at least one statement",
                                    start.span.to(end.span), filename=self._filename))
        return ast.Branch(goal, tuple(statements), start.span.to(end.span))

    def _end(self, after: str):
        """
        `;`, or in 1.5 and 1.6 a failure handler `else { ... }` (decision 0033). Returns (handler or None, the last
        token or branch, for the span). A handler counts as a nesting level, as an `if` does (E216).
        """
        if not (self._handlers and self._at_keyword("else")):
            return None, self._semicolon(after)
        start = self._advance()
        if self._ifs == MAX_IF_DEPTH:  # recorded, not raised, as for `if`
            self._record(Diagnostic(
                "E216", f"a failure handler is nested deeper than {MAX_IF_DEPTH} levels; "
                "an 'if' and a step's 'else' each count as one", start.span, filename=self._filename))
        self._ifs += 1
        try:
            handler = self._branch("else", handler=True)
        finally:
            self._ifs -= 1
        return handler, handler

    def _plain_end(self, what: str, after: str):
        """`;` after a statement that takes no failure handler. In 1.5 and 1.6 an `else { ... }` there is reported."""
        if not (self._handlers and self._at_keyword("else")):
            return self._semicolon(after)
        start = self._advance()
        self._record(Diagnostic("E201", f"'{what}' takes no failure handler; only move, grasp, place, inspect and "
                                        "wait until may be followed by 'else { ... }'", start.span,
                                filename=self._filename))
        return self._branch("else")  # read, so the braces stay balanced

    def _move(self, start: Token) -> ast.Move:
        robot = self._name("a robot name after 'move'")
        self._expect_keyword("to", "after the robot name")
        target = self._name("a location name after 'to'")
        if self._at_keyword("with_approach", "in_region"):
            if self._regions and self._at_keyword("in_region"):
                self._error("E211", "'in_region' on one move is not part of RoboLang 1.7; a region limit is a task "
                                    "annotation for the whole task: '@safety in_region R;' (decision 0039 P2)")
            self._error("E211", f"'{self._tok.text}' {_NOT_IN_V1_1}")
        handler, end = self._end("the move statement")
        return ast.Move(robot, target, start.span.to(end.span), handler)

    def _grasp(self, start: Token) -> ast.Grasp:
        robot = self._name("a robot name after 'grasp'")
        obj = self._name("an object name")
        limit = self._limit_clause()  # RoboLang 2.10: before the handler
        handler, end = self._end("the grasp statement")
        return ast.Grasp(robot, obj, start.span.to(end.span), handler, limit)

    def _place(self, start: Token) -> ast.Place:
        robot = self._name("a robot name after 'place'")
        obj = self._name("an object name")
        self._expect_keyword("at", "after the object name")
        target = self._name("a location name after 'at'")
        handler, end = self._end("the place statement")
        return ast.Place(robot, obj, target, start.span.to(end.span), handler)

    def _inspect(self, start: Token) -> ast.Inspect:
        robot = self._name("a robot name after 'inspect'")
        obj = self._name("an object name")
        if not self._at_keyword("using"):
            hint = " ('with' is not accepted here)" if self._at_keyword("with") else ""
            shown = "using <sensor>" if self._typed else 'using "<sensor>"'
            self._error("E209", f"inspect must name its sensor: expected '{shown}', found {self._found()}{hint}")
        self._advance()
        sensor = self._sensor("using")
        handler, end = self._end("the inspect statement")
        return ast.Inspect(robot, obj, sensor, start.span.to(end.span), handler)

    def _let(self, start: Token) -> ast.Let:
        """`let NAME = EXPRESSION;` (RoboLang 2.6, decision 0052 C1). A `let` takes no failure handler."""
        name = self._name("a name after 'let'")
        self._expect(TokenKind.EQUALS, "'=' after the name in a let")
        self._operators = 0
        expression = self._expression(0)
        # the kind of a computed value is known only to the static rules; a bare number after it is read like a
        # count's literal here, and `measured.Scopes` reports E206 when the value is of another kind
        self._bound_kinds.setdefault(name.text, "count")
        end = self._plain_end("let", "the let statement")
        return ast.Let(name, expression, start.span.to(end.span))

    def _expression(self, depth: int) -> ast.Expression:
        """`term (('+' | '-') term)*`: left to right (decision 0052 C2)."""
        left = self._term(depth)
        while self._at(TokenKind.PLUS) or self._at(TokenKind.MINUS):
            op = self._advance()
            right = self._term(depth)
            left = self._operation(op, left, right)
        return left

    def _term(self, depth: int) -> ast.Expression:
        """`factor (('*' | '/') factor)*`. Whether one side is a plain number is a static rule (E333)."""
        left = self._factor(depth)
        while self._at(TokenKind.STAR) or self._at(TokenKind.SLASH):
            op = self._advance()
            right = self._factor(depth)
            left = self._operation(op, left, right)
        return left

    def _operation(self, op: Token, left: ast.Expression, right: ast.Expression) -> ast.BinaryOp:
        self._operators += 1
        if self._operators > MAX_EXPRESSION_OPERATORS:
            self._error("E333", f"an expression has at most {MAX_EXPRESSION_OPERATORS} operators", op.span)
        return ast.BinaryOp(op.text, left, right, left.span.to(right.span))

    def _factor(self, depth: int) -> ast.Expression:
        """A binding, a quantity `20 kg` or a plain number, a time of day, or a parenthesised expression."""
        token = self._tok
        if self._at(TokenKind.LPAREN):
            if depth >= MAX_EXPRESSION_DEPTH:
                self._error("E333", f"an expression has at most {MAX_EXPRESSION_DEPTH} levels of parentheses")
            self._advance()
            inner = self._expression(depth + 1)
            self._expect(TokenKind.RPAREN, "')' to close the parenthesis")
            return inner
        if self._at(TokenKind.NUMBER):
            return self._quantity(bare_ok=True)
        if self._at(TokenKind.TIME) or self._at_day_form():
            return self._time_lit()
        if self._dates and self._at(TokenKind.DATE):
            return self._date_lit()
        if self._at(TokenKind.IDENT):
            return self._name("a binding name")
        if self._at(TokenKind.KEYWORD):
            self._error("E212", f"'{token.text}' is a reserved word and cannot be used as a binding name")
        self._error("E201", "expected a binding name, a quantity such as '20 kg', a time of day or '(' in an "
                            f"expression, found {self._found()}")

    def _measure(self, start: Token) -> ast.Measure:
        """`measure r KIND of o using s as NAME;`, or with a failure handler (RoboLang 1.6, decision 0036 V2)."""
        robot = self._name("a robot name after 'measure'")
        clock_kinds = CLOCK_KINDS_V2_7 if self._dates else CLOCK_KINDS  # 2.7 also reads the date (decision 0053 D3)
        if self._clock and self._at(TokenKind.IDENT) and self._tok.text in clock_kinds:  # decision 0042 T1
            kind = self._advance()
            self._expect_keyword("as", "after the kind: a clock reading is bound to a name (it has no 'of' and no "
                                       "'using')")
            binding = self._name("a binding name after 'as'")
            handler, end = self._end("the measure statement")
            return ast.MeasureClock(robot, ast.Name(kind.text, kind.span), binding, start.span.to(end.span), handler)
        if self._charging and self._at(TokenKind.IDENT) and self._tok.text == CHARGE_KIND:  # decision 0048 S1
            kind = self._advance()
            self._expect_keyword("as", "after the kind: the robot's charge is bound to a name (it has no 'of' and "
                                       "no 'using')")
            binding = self._name("a binding name after 'as'")
            handler, end = self._end("the measure statement")
            return ast.MeasureCharge(robot, ast.Name(kind.text, kind.span), binding, start.span.to(end.span), handler)
        if self._forecasting and self._at(TokenKind.IDENT) and self._tok.text in FORECAST_KINDS:  # decision 0058
            return self._measure_forecast(start, robot)
        if self._people and self._at(TokenKind.IDENT) and self._tok.text == PERSON_KIND:  # decision 0055 X2
            kind = self._advance()
            if self._at(TokenKind.IDENT) and self._tok.text == "of":
                self._error("E201", "a person is never named: 'person_distance' has no 'of' (decision 0055 X1); write "
                                    "'measure r person_distance using SENSOR as d;'")
            self._expect_keyword("using", "after the kind: the sensor that detects people")
            sensor = self._sensor("using")
            self._expect_keyword("as", "after the sensor: the distance is bound to a name")
            binding = self._name("a binding name after 'as'")
            self._bound_kinds.setdefault(binding.text, kind.text)
            handler, end = self._end("the measure statement")
            return ast.MeasurePerson(robot, ast.Name(kind.text, kind.span), sensor, binding,
                                     start.span.to(end.span), handler)
        kind = self._kind()
        self._expect_word("of", "after the kind")
        obj = self._name("an object name after 'of'")
        if not self._at_keyword("using"):
            self._error("E209", f"measure must name its sensor: expected 'using <sensor>', found {self._found()}")
        self._advance()
        sensor = self._sensor("using")
        self._expect_keyword("as", "after the sensor: a measurement is bound to a name")
        binding = self._name("a binding name after 'as'")
        self._bound_kinds.setdefault(binding.text, kind.text)
        handler, end = self._end("the measure statement")
        return ast.Measure(robot, kind, obj, sensor, binding, start.span.to(end.span), handler)

    def _do(self, start: Token) -> ast.Do:
        """`do r ACTION TARGET;` or `... to VALUE;`, with a failure handler as any step (1.8, decision 0040 A1, A5)."""
        robot = self._name("a robot name after 'do'")
        action = self._name("an action name after the robot")
        target = self._name("an object or location name after the action name")
        value = None
        if self._at_keyword("to"):
            self._advance()
            if self._at(TokenKind.NUMBER):
                value = self._quantity()
            elif self._at(TokenKind.STRING):
                value = self._string("a value")
            else:
                self._error("E201", "expected a quantity such as '175 degC' or a string after 'to', "
                                    f"found {self._found()}")
        number = self._skill_version("after 'version'") if self._teaching and self._at_keyword("version") else None
        limit = self._limit_clause()  # RoboLang 2.10: after the value (2.13: and the version), before the handler
        handler, end = self._end("the do statement")
        return ast.Do(robot, action, target, value, start.span.to(end.span), handler, limit, number)

    def _wait(self, start: Token) -> ast.WaitFor | ast.WaitUntil:
        if self._at_keyword("for"):
            self._advance()
            duration = self._duration("after 'wait for'")
            end = self._plain_end("wait for", "the wait statement")
            return ast.WaitFor(duration, start.span.to(end.span))
        if self._at_keyword("until"):
            self._advance()
            condition = self._condition("a condition after 'wait until'")
            if not self._at_keyword("timeout"):
                self._error(
                    "E209",
                    f"wait until needs an explicit timeout: expected 'timeout <duration>', found {self._found()}",
                )
            self._advance()
            timeout = self._duration("after 'timeout'")
            handler, end = self._end("the wait statement")
            return ast.WaitUntil(condition, timeout, start.span.to(end.span), handler)
        self._error("E201", f"expected 'for' or 'until' after 'wait', found {self._found()}")

    def _communicate(self, start: Token) -> ast.Communicate:
        robot = self._name("a robot name after 'communicate'")
        self._expect_keyword("to", "after the robot name")
        channel = self._string("a channel name in quotes after 'to'")
        self._expect_keyword("with", "after the channel")
        if self._values and self._at(TokenKind.IDENT):
            message = self._name("a binding name")  # the typed value of a `measure` (decision 0036 V8)
        else:
            what = "a message in quotes or a binding name" if self._values else "a message in quotes"
            message = self._string(f"{what} after 'with'")
        end = self._plain_end("communicate", "the communicate statement")
        return ast.Communicate(robot, channel, message, start.span.to(end.span))

    def _duration(self, where: str) -> ast.Duration:
        number = self._expect(TokenKind.NUMBER, f"a duration {where}")
        allowed = DURATION_UNITS_V2_7 if self._dates else DURATION_UNITS
        units = _listed(allowed)
        if self._at(TokenKind.IDENT) and self._tok.text in allowed:
            unit = self._advance()
            return ast.Duration(Decimal(number.text), ast.DurationUnit(unit.text), number.span.to(unit.span))
        if self._at(TokenKind.IDENT) or self._at(TokenKind.SPEED_UNIT):
            self._error("E206", f"unknown duration unit '{self._tok.text}'; expected one of {units}")
        end = number.span
        self._error(
            "E206",
            f"duration '{number.text}' has no unit; expected one of {units}",
            Span(end.end_line, end.end_column, end.end_line, end.end_column),
        )


def parse_recovering(source: str, filename: str = "<string>") -> Parsed:
    """
    Parse with error recovery: every syntax error is returned in `errors`, in source order, and
    the tasks that parsed cleanly are in `program`. A lexical error, or an error in the version
    marker, is fatal and raises RoboLangError.
    """
    return _Parser(Lexer(source, filename), filename).parse_program()


def parse(source: str, filename: str = "<string>") -> ParseResult:
    """Parse RoboLang v1.1 to v1.9 source. Raises RoboLangError with every lexical or syntax error found."""
    parsed = parse_recovering(source, filename)
    if parsed.errors:
        raise RoboLangError(parsed.errors, warnings=parsed.warnings)
    return ParseResult(parsed.program, parsed.warnings)


def parse_file(path: str | Path) -> ParseResult:
    path = Path(path)
    return parse(path.read_text(encoding="utf-8"), str(path))
