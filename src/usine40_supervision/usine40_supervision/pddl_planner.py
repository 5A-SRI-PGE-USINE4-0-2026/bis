"""Pure-Python PlanSys2 / POPF PDDL planner with deterministic domain-validated fallback.

This module has ZERO ROS 2 dependencies so it can be unit-tested standalone and
also executed from the ROS 2 production orchestrator and NL planner gateway.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from typing import Dict, Iterable, List, Optional, Set, Tuple


DEFAULT_POPF_PATHS = (
    '/opt/ros/jazzy/lib/popf/popf',
    '/opt/ros/jazzy/lib/plansys2_popf_plan_solver/popf',
    '/opt/ros/humble/lib/popf/popf',
    '/opt/ros/humble/lib/plansys2_popf_plan_solver/popf',
    '/usr/bin/popf',
)

EXPECTED_DOMAIN_NAME = 'usine40-collaborative-cell'

STATIC_OBJECTS_BLOCK = """
    zone_stock zone_poste_a_in zone_poste_a_out zone_poste_b_in
    zone_right_slot1 zone_right_slot3 zone_poste_b_fixture zone_poste_b_out zone_expedition - zone
    station_poste_a station_poste_b station_staubli - station
    tiago1 yaskawa_hc10dt_1 yaskawa_hc10_1 staubli1 montrac_b - robot
    zed2_poste_a zed2_poste_b - camera
""".strip('\n')

STATIC_INIT_PREDICATES = (
    '(cell_safe)',
    '(is_stock_zone zone_stock)',
    '(is_poste_a_in zone_poste_a_in)',
    '(is_poste_a_out zone_poste_a_out)',
    '(is_poste_b_in zone_poste_b_in)',
    '(is_right_slot1 zone_right_slot1)',
    '(is_right_slot3 zone_right_slot3)',
    '(is_poste_b_fixture zone_poste_b_fixture)',
    '(is_poste_b_out zone_poste_b_out)',
    '(is_expedition_zone zone_expedition)',
    '(station_poste_a station_poste_a)',
    '(station_poste_b station_poste_b)',
    '(station_staubli station_staubli)',
    '(robot_is_tiago tiago1)',
    '(robot_is_montrac_b montrac_b)',
    '(robot_at_station yaskawa_hc10dt_1 station_poste_a)',
    '(robot_at_station yaskawa_hc10_1 station_poste_b)',
    '(robot_at_station staubli1 station_staubli)',
    '(robot_idle tiago1)',
    '(robot_idle yaskawa_hc10dt_1)',
    '(robot_idle yaskawa_hc10_1)',
    '(robot_idle staubli1)',
    '(robot_idle montrac_b)',
    '(camera_for_zone zed2_poste_a zone_poste_a_in)',
    '(camera_for_zone zed2_poste_a zone_poste_a_out)',
    '(camera_for_zone zed2_poste_b zone_poste_b_fixture)',
)


@dataclass
class PddlActionSchema:
    """Parsed schema of a PDDL durative or instantaneous action."""

    name: str
    parameters: List[Tuple[str, str]]
    duration: float
    preconditions: List[Tuple[str, ...]]
    add_effects: List[Tuple[str, ...]]
    del_effects: List[Tuple[str, ...]]


@dataclass
class ParsedPddlDomain:
    """Parsed representation of a PDDL domain file."""

    name: str
    types: List[str]
    predicates: Set[str]
    actions: Dict[str, PddlActionSchema]


@dataclass
class PlanStep:
    """Single grounded step inside a PlanSys2 / POPF plan."""

    index: int
    start_time: float
    duration: float
    action_name: str
    arguments: List[str]
    raw_action: str

    def to_dict(self) -> Dict[str, object]:
        return asdict(self)


@dataclass
class PlanningResult:
    """Complete output of symbolic PDDL planning."""

    success: bool
    plan_type: str
    part_id: str
    pddl_part_id: str
    planner_backend: str
    domain_name: str
    steps: List[PlanStep] = field(default_factory=list)
    problem_pddl: str = ''
    message: str = ''
    total_estimated_duration_sec: float = 0.0

    @property
    def action_names(self) -> List[str]:
        return [step.action_name for step in self.steps]

    @property
    def raw_actions(self) -> List[str]:
        return [step.raw_action for step in self.steps]

    def to_dict(self) -> Dict[str, object]:
        return {
            'success': self.success,
            'plan_type': self.plan_type,
            'part_id': self.part_id,
            'pddl_part_id': self.pddl_part_id,
            'planner_backend': self.planner_backend,
            'domain_name': self.domain_name,
            'total_estimated_duration_sec': round(self.total_estimated_duration_sec, 3),
            'message': self.message,
            'steps': [s.to_dict() for s in self.steps],
            'actions': self.raw_actions,
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False)


def sanitize_pddl_identifier(raw: str) -> str:
    """Convert an arbitrary part/batch identifier into a valid PDDL object name."""
    cleaned = re.sub(r'[^a-zA-Z0-9_-]+', '_', (raw or '').strip()).lower().strip('_-')
    if not cleaned:
        return 'part_001'
    if not cleaned[0].isalpha():
        cleaned = f'p_{cleaned}'
    return cleaned


def resolve_default_domain_path(explicit_path: str = '') -> Path:
    """Locate `domain_usine40.pddl` without hardcoding any user home directory."""
    if explicit_path:
        candidate = Path(explicit_path)
        if candidate.is_file():
            return candidate

    # 1. Source-tree / symlink-install relative path
    package_root = Path(__file__).resolve().parent.parent
    local_candidate = package_root / 'pddl' / 'domain_usine40.pddl'
    if local_candidate.is_file():
        return local_candidate

    # 2. Installed ROS 2 share directory via ament_index_python (optional)
    try:
        from ament_index_python.packages import get_package_share_directory

        share_candidate = (
            Path(get_package_share_directory('usine40_supervision'))
            / 'pddl'
            / 'domain_usine40.pddl'
        )
        if share_candidate.is_file():
            return share_candidate
    except Exception:
        pass

    return local_candidate


def _strip_pddl_comments(text: str) -> str:
    return '\n'.join(line.split(';', 1)[0] for line in text.splitlines())


def _tokenize_sexpr(text: str) -> List[str]:
    stripped = _strip_pddl_comments(text)
    spaced = stripped.replace('(', ' ( ').replace(')', ' ) ')
    return spaced.split()


def _parse_sexpr(tokens: List[str]) -> list:
    if not tokens:
        raise ValueError('Empty PDDL content')
    stack: List[list] = [[]]
    for tok in tokens:
        if tok == '(':
            new_list: list = []
            stack[-1].append(new_list)
            stack.append(new_list)
        elif tok == ')':
            if len(stack) == 1:
                raise ValueError('Unbalanced closing parenthesis in PDDL')
            stack.pop()
        else:
            stack[-1].append(tok)
    if len(stack) != 1:
        raise ValueError('Unbalanced opening parenthesis in PDDL')
    if len(stack[0]) != 1 or not isinstance(stack[0][0], list):
        raise ValueError('PDDL file must contain a single top-level S-expression')
    return stack[0][0]


def _parse_typed_list(items: list) -> List[Tuple[str, str]]:
    result: List[Tuple[str, str]] = []
    pending: List[str] = []
    idx = 0
    while idx < len(items):
        tok = items[idx]
        if tok == '-':
            if idx + 1 >= len(items):
                raise ValueError('Missing type after "-" in PDDL typed list')
            type_name = str(items[idx + 1])
            for symbol in pending:
                result.append((symbol, type_name))
            pending = []
            idx += 2
        else:
            pending.append(str(tok))
            idx += 1
    for symbol in pending:
        result.append((symbol, 'object'))
    return result


def _extract_condition_atoms(expr: list) -> List[Tuple[str, ...]]:
    """Extract positive condition predicate tuples from a PDDL condition S-expr."""
    atoms: List[Tuple[str, ...]] = []
    if not expr:
        return atoms
    head = str(expr[0]).lower()
    if head == 'and':
        for sub in expr[1:]:
            if isinstance(sub, list):
                atoms.extend(_extract_condition_atoms(sub))
    elif head in ('at', 'over') and len(expr) >= 3 and isinstance(expr[2], list):
        atoms.extend(_extract_condition_atoms(expr[2]))
    elif head == 'not':
        # Negative preconditions are intentionally avoided for POPF compatibility.
        return atoms
    else:
        atoms.append(tuple(str(x).lower() for x in expr))
    return atoms


def _extract_effect_atoms(
    expr: list,
) -> Tuple[List[Tuple[str, ...]], List[Tuple[str, ...]]]:
    """Extract (add_effects, del_effects) predicate tuples from a PDDL effect S-expr."""
    adds: List[Tuple[str, ...]] = []
    dels: List[Tuple[str, ...]] = []
    if not expr:
        return adds, dels
    head = str(expr[0]).lower()
    if head == 'and':
        for sub in expr[1:]:
            if isinstance(sub, list):
                sub_add, sub_del = _extract_effect_atoms(sub)
                adds.extend(sub_add)
                dels.extend(sub_del)
    elif head == 'at' and len(expr) >= 3 and isinstance(expr[2], list):
        sub_add, sub_del = _extract_effect_atoms(expr[2])
        adds.extend(sub_add)
        dels.extend(sub_del)
    elif head == 'not' and len(expr) >= 2 and isinstance(expr[1], list):
        dels.append(tuple(str(x).lower() for x in expr[1]))
    else:
        adds.append(tuple(str(x).lower() for x in expr))
    return adds, dels


def parse_pddl_domain(domain_text: str) -> ParsedPddlDomain:
    """Parse and validate a PDDL 2.1 domain string."""
    tree = _parse_sexpr(_tokenize_sexpr(domain_text))
    if len(tree) < 2 or str(tree[0]).lower() != 'define':
        raise ValueError('PDDL domain must start with (define ...)')

    domain_header = tree[1]
    if not isinstance(domain_header, list) or len(domain_header) != 2 or str(domain_header[0]).lower() != 'domain':
        raise ValueError('PDDL domain missing (domain <name>) declaration')
    domain_name = str(domain_header[1]).lower()

    types_list: List[str] = []
    predicates: Set[str] = set()
    actions: Dict[str, PddlActionSchema] = {}

    for section in tree[2:]:
        if not isinstance(section, list) or not section:
            continue
        keyword = str(section[0]).lower()
        if keyword == ':types':
            types_list = [str(tok).lower() for tok in section[1:] if str(tok) != '-']
        elif keyword == ':predicates':
            for pred in section[1:]:
                if isinstance(pred, list) and pred:
                    predicates.add(str(pred[0]).lower())
        elif keyword in (':durative-action', ':action'):
            action_name = str(section[1]).lower()
            params: List[Tuple[str, str]] = []
            duration = 1.0
            preconditions: List[Tuple[str, ...]] = []
            add_effects: List[Tuple[str, ...]] = []
            del_effects: List[Tuple[str, ...]] = []

            idx = 2
            while idx < len(section) - 1:
                field_key = str(section[idx]).lower()
                field_val = section[idx + 1]
                if field_key == ':parameters' and isinstance(field_val, list):
                    params = [(k.lower(), v.lower()) for k, v in _parse_typed_list(field_val)]
                elif field_key == ':duration' and isinstance(field_val, list):
                    if len(field_val) >= 3:
                        try:
                            duration = float(field_val[2])
                        except (TypeError, ValueError):
                            duration = 1.0
                elif field_key in (':condition', ':precondition') and isinstance(field_val, list):
                    preconditions = _extract_condition_atoms(field_val)
                elif field_key == ':effect' and isinstance(field_val, list):
                    add_effects, del_effects = _extract_effect_atoms(field_val)
                idx += 2

            actions[action_name] = PddlActionSchema(
                name=action_name,
                parameters=params,
                duration=duration,
                preconditions=preconditions,
                add_effects=add_effects,
                del_effects=del_effects,
            )

    return ParsedPddlDomain(
        name=domain_name,
        types=types_list,
        predicates=predicates,
        actions=actions,
    )


def parse_pddl_problem_state(problem_text: str) -> Tuple[Set[Tuple[str, ...]], List[Tuple[str, ...]]]:
    """Extract (:init ...) predicate set and (:goal ...) predicate list from a problem string."""
    tree = _parse_sexpr(_tokenize_sexpr(problem_text))
    init_atoms: Set[Tuple[str, ...]] = set()
    goal_atoms: List[Tuple[str, ...]] = []

    for section in tree[2:]:
        if not isinstance(section, list) or not section:
            continue
        key = str(section[0]).lower()
        if key == ':init':
            for pred in section[1:]:
                if isinstance(pred, list) and pred:
                    init_atoms.add(tuple(str(tok).lower() for tok in pred))
        elif key == ':goal' and len(section) >= 2 and isinstance(section[1], list):
            goal_atoms = _extract_condition_atoms(section[1])
    return init_atoms, goal_atoms


def generate_nominal_problem(part_id: str, enable_qc: bool = True) -> str:
    """Generate a POPF-valid PDDL problem for nominal Stock -> Expedition production."""
    pid = sanitize_pddl_identifier(part_id)
    extra_init: List[str] = [
        f'(part_at {pid} zone_stock)',
        f'(part_raw {pid})',
    ]
    if enable_qc:
        goal_predicates = [
            f'(part_delivered {pid})',
            f'(qc_passed {pid})',
        ]
    else:
        extra_init.extend(
            [
                f'(pre_op1_verified {pid})',
                f'(post_op1_verified {pid})',
                f'(ready_for_unload {pid})',
            ]
        )
        goal_predicates = [f'(part_delivered {pid})']

    init_lines = '\n    '.join((*STATIC_INIT_PREDICATES, *extra_init))
    goal_lines = '\n      '.join(goal_predicates)

    return (
        f'(define (problem nominal_{pid})\n'
        f'  (:domain {EXPECTED_DOMAIN_NAME})\n'
        f'  (:objects\n'
        f'    {pid} - part\n'
        f'{STATIC_OBJECTS_BLOCK}\n'
        f'  )\n'
        f'  (:init\n'
        f'    {init_lines}\n'
        f'  )\n'
        f'  (:goal\n'
        f'    (and\n'
        f'      {goal_lines}\n'
        f'    )\n'
        f'  )\n'
        f')\n'
    )


def generate_rework_problem(part_id: str) -> str:
    """Generate a POPF-valid PDDL problem for dynamic Staubli TX2 rework replanning."""
    pid = sanitize_pddl_identifier(part_id)
    extra_init = (
        f'(part_at {pid} zone_poste_b_fixture)',
        f'(part_defective {pid})',
    )
    init_lines = '\n    '.join((*STATIC_INIT_PREDICATES, *extra_init))
    goal_lines = '\n      '.join(
        (
            f'(part_delivered {pid})',
            f'(post_rework_qc_passed {pid})',
        )
    )

    return (
        f'(define (problem rework_{pid})\n'
        f'  (:domain {EXPECTED_DOMAIN_NAME})\n'
        f'  (:objects\n'
        f'    {pid} - part\n'
        f'{STATIC_OBJECTS_BLOCK}\n'
        f'  )\n'
        f'  (:init\n'
        f'    {init_lines}\n'
        f'  )\n'
        f'  (:goal\n'
        f'    (and\n'
        f'      {goal_lines}\n'
        f'    )\n'
        f'  )\n'
        f')\n'
    )


def find_popf_binary(preferred_path: str = '') -> Optional[str]:
    """Locate an executable `popf` binary from PlanSys2 if installed."""
    candidates: List[str] = []
    if preferred_path:
        candidates.append(preferred_path)
    which_popf = shutil.which('popf')
    if which_popf:
        candidates.append(which_popf)
    candidates.extend(DEFAULT_POPF_PATHS)

    for candidate in candidates:
        if candidate and os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None


_POPF_LINE_RE = re.compile(
    r'^\s*([0-9]+(?:\.[0-9]+)?)\s*:\s*\(([^)]+)\)\s*(?:\[\s*([0-9]+(?:\.[0-9]+)?)\s*\])?'
)


def parse_popf_output(stdout: str) -> List[PlanStep]:
    """Parse POPF stdout lines into ordered `PlanStep` objects."""
    steps: List[PlanStep] = []
    for line in stdout.splitlines():
        match = _POPF_LINE_RE.match(line)
        if not match:
            continue
        start_time = float(match.group(1))
        tokens = match.group(2).strip().split()
        if not tokens:
            continue
        duration = float(match.group(3)) if match.group(3) is not None else 1.0
        action_name = tokens[0].lower()
        args = [tok.lower() for tok in tokens[1:]]
        raw = f'({action_name} {" ".join(args)})' if args else f'({action_name})'
        steps.append(
            PlanStep(
                index=len(steps),
                start_time=start_time,
                duration=duration,
                action_name=action_name,
                arguments=args,
                raw_action=raw,
            )
        )
    return steps


class Usine40PddlPlanner:
    """Symbolic PlanSys2/POPF planner with domain-validated deterministic fallback."""

    def __init__(
        self,
        domain_path: str = '',
        popf_binary_path: str = '',
        popf_timeout_sec: float = 8.0,
    ) -> None:
        self.domain_path = resolve_default_domain_path(domain_path)
        self.popf_binary_path = popf_binary_path
        self.popf_timeout_sec = max(1.0, float(popf_timeout_sec))
        self._domain_text = self.domain_path.read_text(encoding='utf-8')
        self.parsed_domain = parse_pddl_domain(self._domain_text)

    @property
    def domain_name(self) -> str:
        return self.parsed_domain.name

    def _run_popf(self, problem_pddl: str) -> Tuple[Optional[List[PlanStep]], str]:
        popf_bin = find_popf_binary(self.popf_binary_path)
        if not popf_bin:
            return None, 'popf binary not found on PATH or standard ROS 2 directories'

        with tempfile.NamedTemporaryFile(
            mode='w', suffix='.pddl', prefix='usine40_prob_', delete=False, encoding='utf-8'
        ) as tmp_file:
            tmp_file.write(problem_pddl)
            tmp_problem_path = tmp_file.name

        try:
            proc = subprocess.run(
                [popf_bin, str(self.domain_path), tmp_problem_path],
                capture_output=True,
                text=True,
                timeout=self.popf_timeout_sec,
                check=False,
            )
            steps = parse_popf_output(proc.stdout)
            if proc.returncode == 0 and steps:
                # Validate every step exists in the parsed domain
                unknown = [s.action_name for s in steps if s.action_name not in self.parsed_domain.actions]
                if not unknown:
                    return steps, f'Solved via {popf_bin}'
                return None, f'popf returned unknown domain actions: {unknown}'
            return None, f'popf returned exit code {proc.returncode}: {proc.stderr.strip()[:200]}'
        except subprocess.TimeoutExpired:
            return None, f'popf timed out after {self.popf_timeout_sec:.1f}s'
        except OSError as exc:
            return None, f'popf execution error: {exc}'
        finally:
            try:
                os.unlink(tmp_problem_path)
            except OSError:
                pass

    def _validate_and_ground_sequence(
        self,
        problem_pddl: str,
        grounded_actions: Iterable[Tuple[str, List[str]]],
    ) -> List[PlanStep]:
        """Validate a grounded action sequence directly against `domain_usine40.pddl`."""
        state, goal_atoms = parse_pddl_problem_state(problem_pddl)
        steps: List[PlanStep] = []
        current_time = 0.0

        for action_name, args in grounded_actions:
            schema = self.parsed_domain.actions.get(action_name)
            if schema is None:
                raise ValueError(f'Action "{action_name}" is not declared in {self.domain_path}')
            if len(args) != len(schema.parameters):
                raise ValueError(
                    f'Action "{action_name}" expects {len(schema.parameters)} args, got {len(args)}'
                )
            binding = {param_name: arg_val for (param_name, _), arg_val in zip(schema.parameters, args)}

            def _ground(atom: Tuple[str, ...]) -> Tuple[str, ...]:
                return tuple(binding.get(tok, tok) for tok in atom)

            for pre in schema.preconditions:
                grounded_pre = _ground(pre)
                if grounded_pre not in state:
                    raise ValueError(
                        f'Precondition {grounded_pre} failed for action {action_name}({", ".join(args)})'
                    )

            for deleted in schema.del_effects:
                state.discard(_ground(deleted))
            for added in schema.add_effects:
                state.add(_ground(added))

            raw = f'({action_name} {" ".join(args)})'
            steps.append(
                PlanStep(
                    index=len(steps),
                    start_time=round(current_time, 3),
                    duration=schema.duration,
                    action_name=action_name,
                    arguments=list(args),
                    raw_action=raw,
                )
            )
            current_time += schema.duration + 0.001

        missing_goals = [g for g in goal_atoms if g not in state]
        if missing_goals:
            raise ValueError(f'Validated plan did not achieve PDDL goals: {missing_goals}')

        return steps

    def _build_nominal_candidate(self, pid: str, enable_qc: bool) -> List[Tuple[str, List[str]]]:
        seq: List[Tuple[str, List[str]]] = [
            ('tiago_deliver_poste_a', [pid, 'tiago1', 'zone_stock', 'zone_poste_a_in']),
        ]
        if enable_qc:
            seq.append(('zed_inspect_pre_op1', [pid, 'zed2_poste_a', 'zone_poste_a_in']))
        seq.append(
            (
                'yaskawa_poste_a_op1',
                [pid, 'yaskawa_hc10dt_1', 'station_poste_a', 'zone_poste_a_in', 'zone_poste_a_out'],
            )
        )
        if enable_qc:
            seq.append(('zed_inspect_post_op1', [pid, 'zed2_poste_a', 'zone_poste_a_out']))
        seq.extend(
            [
                ('tiago_transfer_a_to_b', [pid, 'tiago1', 'zone_poste_a_out', 'zone_poste_b_in']),
                (
                    'yaskawa_poste_b_op2',
                    [pid, 'yaskawa_hc10_1', 'station_poste_b', 'zone_poste_b_in', 'zone_poste_b_fixture'],
                ),
            ]
        )
        if enable_qc:
            seq.append(('zed_qc_poste_b', [pid, 'zed2_poste_b', 'zone_poste_b_fixture']))
        seq.extend(
            [
                (
                    'yaskawa_poste_b_unload',
                    [pid, 'yaskawa_hc10_1', 'station_poste_b', 'zone_poste_b_fixture', 'zone_poste_b_out'],
                ),
                ('tiago_deliver_expedition', [pid, 'tiago1', 'zone_poste_b_out', 'zone_expedition']),
            ]
        )
        return seq

    def _build_rework_candidate(self, pid: str) -> List[Tuple[str, List[str]]]:
        return [
            (
                'stage_for_rework',
                [pid, 'yaskawa_hc10_1', 'station_poste_b', 'zone_poste_b_fixture', 'zone_right_slot1'],
            ),
            ('montrac_convey_b_to_staubli', [pid, 'montrac_b', 'zone_right_slot1', 'zone_right_slot3']),
            ('staubli_rework', [pid, 'staubli1', 'station_staubli', 'zone_right_slot3']),
            ('montrac_convey_staubli_to_b', [pid, 'montrac_b', 'zone_right_slot3', 'zone_right_slot1']),
            (
                'yaskawa_poste_b_recheck',
                [pid, 'yaskawa_hc10_1', 'station_poste_b', 'zone_right_slot1', 'zone_poste_b_fixture'],
            ),
            ('zed_qc_post_rework', [pid, 'zed2_poste_b', 'zone_poste_b_fixture']),
            (
                'yaskawa_poste_b_unload',
                [pid, 'yaskawa_hc10_1', 'station_poste_b', 'zone_poste_b_fixture', 'zone_poste_b_out'],
            ),
            ('tiago_deliver_expedition', [pid, 'tiago1', 'zone_poste_b_out', 'zone_expedition']),
        ]

    def _solve(
        self,
        plan_type: str,
        part_id: str,
        problem_pddl: str,
        fallback_candidate: List[Tuple[str, List[str]]],
    ) -> PlanningResult:
        pid = sanitize_pddl_identifier(part_id)
        popf_steps, popf_note = self._run_popf(problem_pddl)
        if popf_steps:
            total_dur = max(s.start_time + s.duration for s in popf_steps)
            return PlanningResult(
                success=True,
                plan_type=plan_type,
                part_id=part_id,
                pddl_part_id=pid,
                planner_backend='plansys2_popf',
                domain_name=self.domain_name,
                steps=popf_steps,
                problem_pddl=problem_pddl,
                message=popf_note,
                total_estimated_duration_sec=total_dur,
            )

        validated_steps = self._validate_and_ground_sequence(problem_pddl, fallback_candidate)
        total_dur = max((s.start_time + s.duration for s in validated_steps), default=0.0)
        return PlanningResult(
            success=True,
            plan_type=plan_type,
            part_id=part_id,
            pddl_part_id=pid,
            planner_backend='deterministic_pddl_fallback',
            domain_name=self.domain_name,
            steps=validated_steps,
            problem_pddl=problem_pddl,
            message=f'Validated against {self.domain_path.name} ({popf_note})',
            total_estimated_duration_sec=total_dur,
        )

    def plan_nominal(self, part_id: str, enable_qc: bool = True) -> PlanningResult:
        """Compute nominal production PDDL plan from Stock to Expedition."""
        pid = sanitize_pddl_identifier(part_id)
        problem = generate_nominal_problem(part_id, enable_qc=enable_qc)
        candidate = self._build_nominal_candidate(pid, enable_qc=enable_qc)
        return self._solve('nominal', part_id, problem, candidate)

    def plan_rework(self, part_id: str) -> PlanningResult:
        """Compute dynamic Staubli TX2 rework PDDL plan after Poste B NOK verdict."""
        pid = sanitize_pddl_identifier(part_id)
        problem = generate_rework_problem(part_id)
        candidate = self._build_rework_candidate(pid)
        return self._solve('rework', part_id, problem, candidate)


def main(argv: Optional[List[str]] = None) -> int:
    """CLI entrypoint (`plansys2_planner_cli`) to inspect generated PDDL plans."""
    parser = argparse.ArgumentParser(description='Usine 4.0 PlanSys2 / POPF symbolic planner CLI')
    parser.add_argument('--mode', choices=('nominal', 'rework'), default='nominal')
    parser.add_argument('--part-id', default='PART_001')
    parser.add_argument('--no-qc', action='store_true')
    parser.add_argument('--domain', default='')
    parser.add_argument('--popf', default='')
    args = parser.parse_args(argv)

    planner = Usine40PddlPlanner(domain_path=args.domain, popf_binary_path=args.popf)
    if args.mode == 'nominal':
        result = planner.plan_nominal(args.part_id, enable_qc=not args.no_qc)
    else:
        result = planner.plan_rework(args.part_id)
    print(json.dumps(result.to_dict(), indent=2, ensure_ascii=False))
    return 0 if result.success else 1


if __name__ == '__main__':
    raise SystemExit(main())
