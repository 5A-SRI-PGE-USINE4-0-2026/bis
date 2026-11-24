import React, { useState } from 'react';
import { CheckCircle2, Play, Sparkles, XCircle } from 'lucide-react';
import type { CellSnapshot } from '../types/cell';

interface SupervisorViewProps {
  snapshot: CellSnapshot;
  canCommand: boolean;
  onParseNl: (instruction: string) => void;
  onApproveNl: (proposalId: string, approve: boolean) => void;
}

const NL_PRESETS = [
  'Assemble 2 pièces et transfère du Bloc A au Bloc B avec TIAGo, contrôle qualité ZED 2 et reprise Stäubli',
  'Produce 2 parts with TIAGo transfer, visual quality control and Staubli rework',
  'Envoie la pièce du Bloc A au Bloc B par le convoyeur Montrac sans TIAGo',
];

export const SupervisorView: React.FC<SupervisorViewProps> = ({
  snapshot,
  canCommand,
  onParseNl,
  onApproveNl,
}) => {
  const { preconditions, vlaCandidate, kpis } = snapshot;
  const [nlDraft, setNlDraft] = useState<string>(NL_PRESETS[0]);

  const handleSubmitNl = (e: React.FormEvent) => {
    e.preventDefault();
    const cleaned = nlDraft.trim();
    if (!cleaned) return;
    onParseNl(cleaned);
  };

  const oeeVal = kpis.oeeTrsPct ?? Math.round(((kpis.uptimePct ?? 99) / 100) * (kpis.conformityRatePct ?? 100));

  return (
    <div className="page-container">
      <section className="kpi-strip four-cols" aria-label="Indicateurs clés Industrie 4.0">
        <div className="kpi-cell">
          <span className="kpi-name">Pièces / Cycles complétés</span>
          <span className="kpi-number num">
            {kpis.completedCycles} / {kpis.targetBatchCycles}
          </span>
        </div>
        <div className="kpi-cell">
          <span className="kpi-name">OEE / TRS</span>
          <span className="kpi-number num">{oeeVal.toFixed(1)} %</span>
        </div>
        <div className="kpi-cell">
          <span className="kpi-name">Conformité QC ZED 2</span>
          <span className="kpi-number num">{(kpis.conformityRatePct ?? 0).toFixed(1)} %</span>
        </div>
        <div className="kpi-cell">
          <span className="kpi-name">Cycle moyen · Reprises TX2</span>
          <span className="kpi-number num">
            {(kpis.averageCycleTimeS ?? 0).toFixed(1)} s · {kpis.partsReworked ?? 0}
          </span>
        </div>
      </section>

      <div className="two-col-grid">
        <section className="panel-block">
          <div className="panel-header">
            <h2 className="section-title">Préconditions L1 &amp; Topologie Sans Convoyeur A↔B</h2>
            <span className="step-meta">
              {preconditions.filter((p) => p.passed).length} / {preconditions.length} OK
            </span>
          </div>
          <div className="panel-body">
            <div className="precondition-list">
              {preconditions.map((check) => (
                <div
                  key={check.id}
                  className={`precondition-item ${check.passed ? '' : 'failed'}`}
                >
                  <div>
                    <div style={{ fontWeight: 600, fontSize: '13px' }}>{check.label}</div>
                    <div className="mono" style={{ fontSize: '11.5px', color: 'var(--ink-muted)' }}>
                      {check.predicate}
                    </div>
                    <div style={{ fontSize: '11.5px', color: 'var(--ink-secondary)', marginTop: 2 }}>
                      {check.detail}
                    </div>
                  </div>
                  <span className={`state-badge ${check.passed ? 'ok' : 'fault'}`}>
                    {check.passed ? (
                      <CheckCircle2 size={13} aria-hidden="true" />
                    ) : (
                      <XCircle size={13} aria-hidden="true" />
                    )}
                    {check.passed ? 'OK' : 'Bloqué'}
                  </span>
                </div>
              ))}
            </div>
          </div>
        </section>

        <section className="panel-block">
          <div className="panel-header">
            <h2 className="section-title">Lot 8 / J3 — Langage Naturel → PlanSys2 (PDDL)</h2>
            <span className={`state-badge ${vlaCandidate.verdict === 'validated' ? 'ok' : 'fault'}`}>
              {vlaCandidate.verdict === 'validated' ? 'Autorisé' : 'Rejeté'}
            </span>
          </div>
          <div className="panel-body">
            <form className="nl-form" onSubmit={handleSubmitNl}>
              <textarea
                rows={2}
                data-testid="input-nl-prompt"
                className="nl-textarea"
                value={nlDraft}
                onChange={(e) => setNlDraft(e.target.value)}
                placeholder="Saisir une consigne opérateur FR/EN (ex: Assemble 2 pièces avec transfert TIAGo A→B)..."
              />
              <div className="scenario-quick-row">
                <button
                  type="button"
                  data-testid="btn-nl-preset-fr"
                  className="scenario-chip"
                  onClick={() => setNlDraft(NL_PRESETS[0])}
                >
                  FR : 2 pcs + TIAGo A→B + TX2
                </button>
                <button
                  type="button"
                  data-testid="btn-nl-preset-en"
                  className="scenario-chip"
                  onClick={() => setNlDraft(NL_PRESETS[1])}
                >
                  EN : 2 parts + QC
                </button>
                <button
                  type="button"
                  data-testid="btn-nl-preset-reject"
                  className="scenario-chip"
                  onClick={() => setNlDraft(NL_PRESETS[2])}
                >
                  Test rejet : Convoyeur A→B
                </button>
              </div>
              <div className="ctrl-actions-row">
                <button
                  type="submit"
                  data-testid="btn-nl-submit"
                  className="action-btn primary"
                  disabled={!canCommand}
                >
                  <Sparkles size={13} aria-hidden="true" />
                  Générer &amp; Valider Plan PDDL
                </button>
                {vlaCandidate.verdict === 'validated' && vlaCandidate.steps.length > 0 && (
                  <button
                    type="button"
                    data-testid="btn-nl-approve"
                    className="action-btn"
                    disabled={!canCommand}
                    onClick={() => onApproveNl(vlaCandidate.proposalId ?? '', true)}
                  >
                    <Play size={13} aria-hidden="true" />
                    Approuver &amp; Exécuter
                  </button>
                )}
              </div>
            </form>

            <div className="vla-box" style={{ marginTop: 12 }}>
              <blockquote className="vla-quote">{vlaCandidate.naturalLanguageRequest}</blockquote>

              {vlaCandidate.steps.length > 0 && (
                <ol className="pddl-list mono">
                  {vlaCandidate.steps.map((st, idx) => (
                    <li key={idx}>{st}</li>
                  ))}
                </ol>
              )}

              <div className={`verdict-panel ${vlaCandidate.verdict}`}>
                <p className="verdict-title">
                  {vlaCandidate.verdict === 'validated' ? 'Validé par L1' : 'Rejeté par L1 (fail-closed)'}
                </p>
                <span>{vlaCandidate.verdictReason}</span>
              </div>
            </div>
          </div>
        </section>
      </div>
    </div>
  );
};
