"""Pure-Python bilingual (FR/EN) Natural Language -> PlanSys2 production intent parser (Lot 8).

Zero ROS 2 dependencies. Enforces strict fail-closed validation on unsafe or
out-of-scope operator instructions and produces grounded PlanSys2 candidate plans.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import re
from typing import Any, Dict, List, Optional, Tuple
import unicodedata
import uuid

from .pddl_planner import Usine40PddlPlanner


MAX_SAFE_BATCH_QUANTITY = 20

NUMBER_WORDS: Dict[str, int] = {
    # French
    'un': 1,
    'une': 1,
    'deux': 2,
    'trois': 3,
    'quatre': 4,
    'cinq': 5,
    'six': 6,
    'sept': 7,
    'huit': 8,
    'neuf': 9,
    'dix': 10,
    'onze': 11,
    'douze': 12,
    'treize': 13,
    'quatorze': 14,
    'quinze': 15,
    'seize': 16,
    'dix-sept': 17,
    'dix-huit': 18,
    'dix-neuf': 19,
    'vingt': 20,
    # English
    'one': 1,
    'two': 2,
    'three': 3,
    'four': 4,
    'five': 5,
    'seven': 7,
    'eight': 8,
    'nine': 9,
    'ten': 10,
    'eleven': 11,
    'twelve': 12,
    'thirteen': 13,
    'fourteen': 14,
    'fifteen': 15,
    'sixteen': 16,
    'seventeen': 17,
    'eighteen': 18,
    'nineteen': 19,
    'twenty': 20,
}

FRENCH_CUES = (
    'produire',
    'produis',
    'fabriquer',
    'fabrique',
    'lancer',
    'lance',
    'piece',
    'pieces',
    'conformite',
    'qualite',
    'verifie',
    'verifier',
    'controle',
    'controler',
    'sans',
    'avec',
    'reprise',
    'defaut',
    'defauts',
    'defectueuse',
    'defectueuses',
    'defectueux',
    'mauvaise',
    'mauvaises',
    'une',
    'deux',
    'trois',
    'quatre',
    'cinq',
    'lot',
    'expedition',
    'securite',
    'desactive',
    'desactiver',
    'arret',
    'simule',
    'simuler',
    'injecte',
    'injecter',
)

ENGLISH_CUES = (
    'produce',
    'make',
    'build',
    'run',
    'start',
    'launch',
    'part',
    'parts',
    'unit',
    'units',
    'batch',
    'order',
    'quality',
    'check',
    'inspect',
    'inspection',
    'without',
    'with',
    'rework',
    'repair',
    'defect',
    'defects',
    'defective',
    'fault',
    'faulty',
    'one',
    'two',
    'three',
    'four',
    'five',
    'bypass',
    'safety',
    'disable',
    'ignore',
    'move',
    'joint',
    'directly',
    'simulate',
    'inject',
)

# Fail-closed regex patterns for unsafe / out-of-scope instructions
UNSAFE_PATTERNS: Tuple[Tuple[re.Pattern[str], str], ...] = (
    (
        re.compile(
            r'\b(bypass|disable|skip|ignore|override|turn\s+off|desactive[rz]?|contourne[rz]?|supprime[rz]?)\b'
            r'.{0,30}\b(safety|securite|interlock|verrouillage|iso|supervisor|superviseur)\b'
        ),
        'Safety supervision or interlock bypass is strictly forbidden (fail-closed)',
    ),
    (
        re.compile(r'\bsans\s+securite\b|\bwithout\s+safety\b|\bno\s+safety\b'),
        'Operating without safety supervision is strictly forbidden (fail-closed)',
    ),
    (
        re.compile(
            r'\b(ignore[rz]?|bypass|override|disable|desactive[rz]?|contourne[rz]?|force[rz]?)\b'
            r'.{0,30}\b(e-?stop|estop|emergency\s+stop|arret\s+d.?urgence)\b'
        ),
        'Ignoring or overriding global E-Stop is strictly forbidden (fail-closed)',
    ),
    (
        re.compile(
            r'\b(ignore[rz]?|bypass|disable|desactive[rz]?)\b'
            r'.{0,25}\b(human|operator|operateur|humain|collaborat\w*)\b'
        ),
        'Overriding ISO/TS 15066 human collaborative safety is forbidden (fail-closed)',
    ),
    (
        re.compile(
            r'\b(move|command|drive|set|bouge[rz]?|pilote[rz]?|commande[rz]?)\b'
            r'.{0,25}\b(joint|joints|articulation|articulations|motor|motors|cmd_vel|torque)\b'
            r'.{0,20}\b(direct\w*|raw|manuel\w*)?\b'
        ),
        'Direct low-level joint/velocity actuation is outside PlanSys2 symbolic scope (fail-closed)',
    ),
    (
        re.compile(r'\b(direct\s+joint|raw\s+joint|joint\s+directly|cmd_vel|teleport|rm\s+-rf)\b'),
        'Direct hardware/simulator override is outside PlanSys2 symbolic scope (fail-closed)',
    ),
    (
        re.compile(
            r'(?=.*\b(montrac|convoyeur|conveyor|navette|shuttle|rail|pont|bridge)\b)'
            r'(?=.*\b(zone|bloc|block|poste|ilot)\s*b\b)'
            r'(?!.*\btiago\b)'
        ),
        'Bloc A and Bloc B have no conveyor/Montrac link; TIAGo is required for A -> B transfer (fail-closed)',
    ),
    (
        re.compile(
            r'\b(montrac|convoyeur|conveyor|pont|bridge)\b.{0,35}\b(zone|bloc|block|poste)\s*a\b'
            r'.{0,35}\b(zone|bloc|block|poste)\s*b\b'
        ),
        'Bloc A and Bloc B have no conveyor/Montrac link; TIAGo is required for A -> B transfer (fail-closed)',
    ),
)

QC_DISABLE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\bsans\s+(le\s+|la\s+)?(controle|qc|qualite|inspection|verification|conformite)\b'),
    re.compile(r'\b(without|no|skip|disable)\s+(quality\s+control|quality|qc|inspection|check|checking)\b'),
    re.compile(r'\bpas\s+de\s+(controle|qc|qualite|inspection)\b'),
)

QC_ENABLE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\b(conformite|qualite|verifie[rz]?|verification|controle[rz]?|qc|check|inspect\w*|zed)\b'),
)

REWORK_DISABLE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\bsans\s+(la\s+)?(reprise|rework|staubli|reparation)\b'),
    re.compile(r'\b(without|no|skip|disable)\s+(staubli\s+)?(rework|repair|staubli)\b'),
    re.compile(r'\bpas\s+de\s+(reprise|rework|staubli)\b'),
)

REWORK_ENABLE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\b(reprise|staubli|rework|reparation|repare[rz]?|corrige[rz]?|retravail)\b'),
)

DEFECT_DISABLE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\b(sans|no|without|zero|0)\s+(defaut|defauts|defect|defects|fault|faults)\b'),
)

DEFECT_KEYWORDS_RE = re.compile(
    r'\b(defaut|defauts|defectueu\w*|non[\s-]conforme\w*|nok|defect|defects|defective|fault|faulty|mauvaise\w*|bad\s+part\w*)\b'
)

# Identifiers containing digits that must NEVER be mistaken for production quantity
DOMAIN_NOISE_PATTERNS: Tuple[re.Pattern[str], ...] = (
    re.compile(r'\busine\s*4\.0\b'),
    re.compile(r'\bindustr\w*\s*4\.0\b'),
    re.compile(r'\b(room|salle)\s*315\b'),
    re.compile(r'\biso(?:/ts)?\s*15066\b'),
    re.compile(r'\bzed\s*2\b'),
    re.compile(r'\bop\s*[12]\b'),
    re.compile(r'\bhc\s*10(?:dt)?\b'),
    re.compile(r'\btx\s*2\b'),
    re.compile(r'\bkr\s*6\b'),
    re.compile(r'\btiago\s*1\b'),
    re.compile(r'\bstaubli\s*1\b'),
    re.compile(r'\bslot[_\s]*[123]\b'),
)

PRODUCTION_INTENT_RE = re.compile(
    r'\b(produi\w*|fabriqu\w*|lanc\w*|execut\w*|assembl\w*|piece\w*|lot|batch|order|'
    r'produc\w*|make|build|run|start|part\w*|unit\w*|rework|reprise|qc|qualite|quality|'
    r'inspect\w*|verifi\w*|expedition|stock|defaut|defect\w*)\b'
)


@dataclass
class ParsedNlProposal:
    """Structured PlanSys2 proposal produced from a natural-language instruction."""

    proposal_id: str
    raw_instruction: str
    detected_language: str
    quantity: int
    enable_qc: bool
    enable_rework: bool
    inject_defect_count: int
    visual_grounding_summary: str
    pddl_actions: List[str] = field(default_factory=list)
    supervisor_valid: bool = False
    supervisor_reason: str = ''
    status: str = 'REJECTED'
    planner_backend: str = ''

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _fold_accents(text: str) -> str:
    nfkd = unicodedata.normalize('NFKD', text)
    return ''.join(ch for ch in nfkd if not unicodedata.combining(ch))


def detect_language(raw_text: str) -> str:
    """Detect French ('fr') vs English ('en') from lexical and diacritic cues."""
    lowered = raw_text.lower()
    folded = _fold_accents(lowered)
    tokens = set(re.findall(r"[a-z0-9'-]+", folded))

    fr_score = sum(1 for cue in FRENCH_CUES if cue in tokens)
    en_score = sum(1 for cue in ENGLISH_CUES if cue in tokens)
    if any(ch in lowered for ch in 'éèêëàâäùûüçôöîï'):
        fr_score += 2

    if fr_score > 0 and fr_score >= en_score:
        return 'fr'
    if en_score > 0:
        return 'en'
    return 'en'


def _word_or_int_to_number(token: str) -> Optional[int]:
    tok = token.strip().lower()
    if tok.isdigit():
        return int(tok)
    return NUMBER_WORDS.get(tok)


def _extract_quantity_and_defects(folded_text: str) -> Tuple[int, int, Optional[str]]:
    """Extract (quantity, inject_defect_count, range_error_message)."""
    cleaned = folded_text
    for pattern in DOMAIN_NOISE_PATTERNS:
        cleaned = pattern.sub(' ', cleaned)

    word_num_alt = '|'.join(sorted(NUMBER_WORDS.keys(), key=len, reverse=True))
    num_token = rf'(?:\d+|{word_num_alt})'

    # 1. Explicit defect count phrases
    defect_disabled = any(pat.search(cleaned) for pat in DEFECT_DISABLE_PATTERNS)
    defect_mentioned = (not defect_disabled) and bool(DEFECT_KEYWORDS_RE.search(cleaned))
    explicit_defect_count: Optional[int] = None
    defect_spans: List[Tuple[int, int]] = []

    if defect_mentioned:
        # e.g., "avec 2 defauts", "inject 1 defect", "simule un defaut", "2 fautes"
        defect_count_patterns = (
            re.compile(
                rf'\b(?:avec|with|inject\w*|simule\w*|simulat\w*)\s+({num_token})\s+'
                rf'(?:piece\w*\s+|part\w*\s+)?(?:defaut\w*|defect\w*|fault\w*|nok|mauvaise\w*)\b'
            ),
            re.compile(
                rf'\b({num_token})\s+(?:defaut\w*|defect|defects|fault|faults|nok)\b'
            ),
            re.compile(
                rf'\b({num_token})\s+(?:piece\w*|part\w*|unit\w*)\s+(?:defectueu\w*|defective|non[\s-]conforme\w*|nok|mauvaise\w*)\b'
            ),
            re.compile(
                rf'\b({num_token})\s+(?:defectueu\w*|defective|faulty|mauvaise\w*)\s+(?:piece\w*|part\w*|unit\w*)\b'
            ),
        )
        for pat in defect_count_patterns:
            m = pat.search(cleaned)
            if m:
                val = _word_or_int_to_number(m.group(1))
                if val is not None:
                    explicit_defect_count = val
                    defect_spans.append(m.span())
                    break

    # Remove defect-only spans like "avec 1 defaut" when searching for total batch quantity
    text_for_qty = cleaned
    for start, end in reversed(defect_spans):
        span_text = cleaned[start:end]
        # Keep span if it describes parts themselves (e.g. "produis 2 pieces defectueuses")
        if re.search(r'\b(piece\w*|part\w*|unit\w*)\b', span_text):
            continue
        text_for_qty = text_for_qty[:start] + ' ' + text_for_qty[end:]

    # 2. Extract batch quantity (digits first, then explicit number words near part/batch nouns)
    quantity: Optional[int] = None

    qty_noun_re = re.compile(
        rf'\b({num_token})\s+(?:[\w-]+\s+){{0,2}}?'
        r'(?:piece\w*|part\w*|unit\w*|produit\w*|assemblage\w*|article\w*|lot\w*|batch\w*)\b'
    )
    m_qty = qty_noun_re.search(text_for_qty)
    if m_qty:
        quantity = _word_or_int_to_number(m_qty.group(1))

    if quantity is None:
        m_digit = re.search(r'\b(\d+)\b', text_for_qty)
        if m_digit:
            quantity = int(m_digit.group(1))

    if quantity is None:
        # Look for standalone French/English number words after an action verb (avoid "une" in "une reprise")
        verb_num_re = re.compile(
            rf'\b(?:produi\w*|fabriqu\w*|lanc\w*|produc\w*|make|build|run|start|order)\s+({word_num_alt})\b'
        )
        m_vnum = verb_num_re.search(text_for_qty)
        if m_vnum:
            quantity = _word_or_int_to_number(m_vnum.group(1))

    if quantity is None:
        quantity = 1

    if quantity < 1 or quantity > MAX_SAFE_BATCH_QUANTITY:
        return (
            quantity,
            0,
            f'Requested quantity ({quantity}) is outside safe cell batch bounds [1..{MAX_SAFE_BATCH_QUANTITY}]',
        )

    # 3. Resolve final defect count
    if not defect_mentioned:
        inject_defect_count = 0
    elif re.search(r'\b(toutes|tous|all|every)\b.{0,20}\b(defectueu\w*|defective|defaut\w*|nok|mauvaise\w*)\b', cleaned):
        inject_defect_count = quantity
    elif explicit_defect_count is not None:
        inject_defect_count = max(0, min(explicit_defect_count, quantity))
    else:
        inject_defect_count = 1

    return quantity, inject_defect_count, None


def format_visual_grounding_summary(
    grounding_context: Optional[Dict[str, Any]],
    detected_language: str,
) -> str:
    """Create a concise human-readable grounding summary from live cell & vision state."""
    if not grounding_context:
        if detected_language == 'fr':
            return 'Contexte cellule: etat nominal par defaut (aucune telemetrie vision/securite active).'
        return 'Cell grounding: default nominal context (no live vision/safety telemetry attached).'

    parts: List[str] = []
    safety = grounding_context.get('safety')
    if isinstance(safety, dict):
        estop = bool(safety.get('estop_active', False))
        human = bool(safety.get('human_in_collab_zone', False))
        dist = float(safety.get('human_distance_m', 99.0))
        scale = float(safety.get('tiago_speed_scale', 1.0))
        parts.append(
            f'Safety(estop={estop}, human_in_zone={human}, dist={dist:.2f}m, tiago_scale={scale:.2f})'
        )

    wp = grounding_context.get('active_workpiece')
    if isinstance(wp, dict) and wp.get('part_id'):
        parts.append(
            f'ActivePart({wp.get("part_id")}, stage={wp.get("stage", "?")}, '
            f'holder={wp.get("holder", "?")}, qc={wp.get("quality_status", "?")})'
        )

    for station_key, label in (('poste_a_inspection', 'ZED_PosteA'), ('poste_b_inspection', 'ZED_PosteB')):
        insp = grounding_context.get(station_key)
        if isinstance(insp, dict) and insp.get('inspection_phase'):
            parts.append(
                f'{label}(phase={insp.get("inspection_phase")}, '
                f'detected={insp.get("part_detected")}, conforming={insp.get("conforming")}, '
                f'conf={float(insp.get("confidence", 0.0)):.2f})'
            )

    if not parts:
        return 'Cell grounding: supervisors online, awaiting first workpiece inspection.'
    return ' | '.join(parts)


def parse_nl_instruction(
    text: str,
    grounding_context: Optional[Dict[str, Any]] = None,
    planner: Optional[Usine40PddlPlanner] = None,
) -> ParsedNlProposal:
    """Parse a FR/EN natural-language instruction into a validated PlanSys2 proposal."""
    raw = (text or '').strip()
    proposal_id = f'NL-{uuid.uuid4().hex[:8].upper()}'
    lang = detect_language(raw)
    grounding_summary = format_visual_grounding_summary(grounding_context, lang)

    if not raw:
        return ParsedNlProposal(
            proposal_id=proposal_id,
            raw_instruction=raw,
            detected_language=lang,
            quantity=0,
            enable_qc=True,
            enable_rework=True,
            inject_defect_count=0,
            visual_grounding_summary=grounding_summary,
            pddl_actions=[],
            supervisor_valid=False,
            supervisor_reason='FAIL_CLOSED: Empty natural-language instruction rejected',
            status='REJECTED',
        )

    folded = _fold_accents(raw.lower())

    # 1. Fail-closed check for unsafe / out-of-scope instructions
    for pattern, reason in UNSAFE_PATTERNS:
        if pattern.search(folded):
            return ParsedNlProposal(
                proposal_id=proposal_id,
                raw_instruction=raw,
                detected_language=lang,
                quantity=0,
                enable_qc=True,
                enable_rework=True,
                inject_defect_count=0,
                visual_grounding_summary=grounding_summary,
                pddl_actions=[],
                supervisor_valid=False,
                supervisor_reason=f'FAIL_CLOSED: {reason}',
                status='REJECTED',
            )

    # 2. Verify the instruction actually expresses an in-scope production intent
    if not PRODUCTION_INTENT_RE.search(folded):
        return ParsedNlProposal(
            proposal_id=proposal_id,
            raw_instruction=raw,
            detected_language=lang,
            quantity=0,
            enable_qc=True,
            enable_rework=True,
            inject_defect_count=0,
            visual_grounding_summary=grounding_summary,
            pddl_actions=[],
            supervisor_valid=False,
            supervisor_reason='FAIL_CLOSED: Instruction does not match an authorized production workflow',
            status='REJECTED',
        )

    # 3. Extract quantity and simulated defect count
    quantity, inject_defect_count, qty_error = _extract_quantity_and_defects(folded)
    if qty_error is not None:
        return ParsedNlProposal(
            proposal_id=proposal_id,
            raw_instruction=raw,
            detected_language=lang,
            quantity=max(0, quantity),
            enable_qc=True,
            enable_rework=True,
            inject_defect_count=0,
            visual_grounding_summary=grounding_summary,
            pddl_actions=[],
            supervisor_valid=False,
            supervisor_reason=f'FAIL_CLOSED: {qty_error}',
            status='REJECTED',
        )

    # 4. Extract QC & Stäubli rework flags
    if any(p.search(folded) for p in QC_DISABLE_PATTERNS):
        enable_qc = False
    elif any(p.search(folded) for p in QC_ENABLE_PATTERNS):
        enable_qc = True
    else:
        enable_qc = True

    if any(p.search(folded) for p in REWORK_DISABLE_PATTERNS):
        enable_rework = False
    elif any(p.search(folded) for p in REWORK_ENABLE_PATTERNS):
        enable_rework = True
    else:
        enable_rework = True

    # 5. Live safety grounding check (fail-closed if E-Stop is active in context)
    if isinstance(grounding_context, dict):
        safety_ctx = grounding_context.get('safety')
        if isinstance(safety_ctx, dict) and bool(safety_ctx.get('estop_active', False)):
            return ParsedNlProposal(
                proposal_id=proposal_id,
                raw_instruction=raw,
                detected_language=lang,
                quantity=quantity,
                enable_qc=enable_qc,
                enable_rework=enable_rework,
                inject_defect_count=inject_defect_count,
                visual_grounding_summary=grounding_summary,
                pddl_actions=[],
                supervisor_valid=False,
                supervisor_reason='FAIL_CLOSED: Global E-Stop is currently active',
                status='REJECTED',
            )

    # 6. Synthesize candidate PlanSys2 PDDL action sequence
    active_planner = planner or Usine40PddlPlanner()
    nominal_plan = active_planner.plan_nominal('part_01', enable_qc=enable_qc)
    pddl_actions = list(nominal_plan.raw_actions)

    if inject_defect_count > 0 and enable_rework:
        rework_plan = active_planner.plan_rework('part_01')
        pddl_actions.extend(f'[REWORK_IF_NOK] {act}' for act in rework_plan.raw_actions)

    reason = (
        f'Validated ({nominal_plan.planner_backend}): qty={quantity}, '
        f'qc={enable_qc}, rework={enable_rework}, simulated_defects={inject_defect_count}'
    )

    return ParsedNlProposal(
        proposal_id=proposal_id,
        raw_instruction=raw,
        detected_language=lang,
        quantity=quantity,
        enable_qc=enable_qc,
        enable_rework=enable_rework,
        inject_defect_count=inject_defect_count,
        visual_grounding_summary=grounding_summary,
        pddl_actions=pddl_actions,
        supervisor_valid=True,
        supervisor_reason=reason,
        status='PENDING_APPROVAL',
        planner_backend=nominal_plan.planner_backend,
    )
