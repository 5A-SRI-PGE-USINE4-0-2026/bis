import React, { useState } from 'react';
import { Camera, Pause, Play, RotateCcw, Send } from 'lucide-react';
import type { CellSnapshot } from '../types/cell';

interface OrchestratorRailProps {
  snapshot: CellSnapshot;
  canCommand: boolean;
  onStartOrder: (params: {
    quantity: number;
    enable_qc: boolean;
    enable_rework: boolean;
    inject_defect_on_index: number;
    scenario?: string;
  }) => void;
  onTogglePause: () => void;
  onReset: () => void;
}

function orchestratorBadge(
  state: CellSnapshot['orchestratorState'],
  paused: boolean
): {
  cls: string;
  label: string;
} {
  if (paused) {
    return { cls: 'warning', label: 'En pause' };
  }
  switch (state) {
    case 'RUNNING':
      return { cls: 'active', label: 'En cours' };
    case 'VALIDATING':
      return { cls: 'warning', label: 'Validation' };
    case 'FAULT_LOCKED':
      return { cls: 'fault', label: 'Verrouillé' };
    case 'IDLE':
    default:
      return { cls: 'standby', label: 'Attente' };
  }
}

export const OrchestratorRail: React.FC<OrchestratorRailProps> = ({
  snapshot,
  canCommand,
  onStartOrder,
  onTogglePause,
  onReset,
}) => {
  const [quantity, setQuantity] = useState<number>(2);
  const [defectIdx, setDefectIdx] = useState<number>(2);
  const [enableQc, setEnableQc] = useState<boolean>(true);
  const [enableRework, setEnableRework] = useState<boolean>(true);
  const [showLiveCams, setShowLiveCams] = useState<boolean>(false);

  const isPaused = Boolean(snapshot.liveSim?.paused);
  const orch = orchestratorBadge(snapshot.orchestratorState, isPaused);
  const hmiBase = (snapshot.liveSim?.hmiHttpUrl || snapshot.hmiHttpUrl || 'http://localhost:8080').replace(
    /\/$/,
    ''
  );
  const qcA = snapshot.liveSim?.qcPosteA;
  const qcB = snapshot.liveSim?.qcPosteB;

  return (
    <aside className="orchestrator-rail" aria-label="Pilotage et séquence orchestrée">
      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Pilotage Production (A → TIAGo → B)</h2>
          <span className={`state-badge ${canCommand ? 'ok' : 'standby'}`}>
            {canCommand ? 'Bidirectionnel' : 'Hors ligne'}
          </span>
        </div>

        <div className="control-grid">
          <label className="field-group">
            <span className="field-label">Quantité</span>
            <input
              type="number"
              data-testid="input-order-qty"
              min={1}
              max={20}
              className="text-input mono"
              value={quantity}
              onChange={(e) => setQuantity(Math.max(1, Math.min(20, Number(e.target.value) || 1)))}
            />
          </label>
          <label className="field-group">
            <span className="field-label">Défaut simulé</span>
            <select
              data-testid="select-order-defect"
              className="text-input"
              value={defectIdx}
              onChange={(e) => setDefectIdx(Number(e.target.value))}
            >
              <option value={0}>Aucun défaut</option>
              <option value={1}>Pièce #1 NOK</option>
              <option value={2}>Pièce #2 NOK</option>
              <option value={3}>Pièce #3 NOK</option>
            </select>
          </label>
        </div>

        <div className="chk-row">
          <label className="chk-item">
            <input
              type="checkbox"
              data-testid="chk-order-qc"
              checked={enableQc}
              onChange={(e) => setEnableQc(e.target.checked)}
            />
            <span>QC ZED 2</span>
          </label>
          <label className="chk-item">
            <input
              type="checkbox"
              data-testid="chk-order-rework"
              checked={enableRework}
              onChange={(e) => setEnableRework(e.target.checked)}
            />
            <span>Reprise Stäubli TX2</span>
          </label>
        </div>

        <div className="ctrl-actions-row">
          <button
            type="button"
            data-testid="btn-launch-order"
            className="action-btn primary"
            disabled={!canCommand}
            onClick={() =>
              onStartOrder({
                quantity,
                enable_qc: enableQc,
                enable_rework: enableRework,
                inject_defect_on_index: defectIdx,
              })
            }
          >
            <Send size={13} aria-hidden="true" />
            Lancer Ordre
          </button>
          <button
            type="button"
            data-testid="btn-pause-order"
            className="action-btn"
            disabled={!canCommand}
            onClick={onTogglePause}
          >
            {isPaused ? <Play size={13} aria-hidden="true" /> : <Pause size={13} aria-hidden="true" />}
            {isPaused ? 'Reprendre' : 'Pause'}
          </button>
          <button
            type="button"
            data-testid="btn-reset-cell"
            className="action-btn"
            disabled={!canCommand}
            onClick={onReset}
            title="Acquitter les défauts et réinitialiser la cellule"
          >
            <RotateCcw size={13} aria-hidden="true" />
            Reset
          </button>
        </div>

        <div className="scenario-quick-row">
          <span className="field-label">Cycles rapides :</span>
          <button
            type="button"
            className="scenario-chip"
            disabled={!canCommand}
            onClick={() =>
              onStartOrder({
                quantity: 1,
                enable_qc: true,
                enable_rework: true,
                inject_defect_on_index: 0,
                scenario: 'j2',
              })
            }
          >
            J2 (TIAGo A→B)
          </button>
          <button
            type="button"
            className="scenario-chip"
            disabled={!canCommand}
            onClick={() =>
              onStartOrder({
                quantity: 1,
                enable_qc: false,
                enable_rework: false,
                inject_defect_on_index: 0,
                scenario: 'j1',
              })
            }
          >
            J1 (Local A)
          </button>
          <button
            type="button"
            className="scenario-chip"
            disabled={!canCommand}
            onClick={() =>
              onStartOrder({
                quantity: 1,
                enable_qc: false,
                enable_rework: false,
                inject_defect_on_index: 0,
                scenario: 'j1_alt',
              })
            }
          >
            J1-Alt
          </button>
        </div>
      </div>

      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Contrôle Qualité ZED 2</h2>
          <button
            type="button"
            data-testid="btn-toggle-mjpeg"
            className="scenario-chip"
            onClick={() => setShowLiveCams((v) => !v)}
          >
            <Camera size={12} aria-hidden="true" style={{ marginRight: 4, verticalAlign: 'middle' }} />
            {showLiveCams ? 'Masquer flux' : 'Flux MJPEG'}
          </button>
        </div>

        <div className="qc-mini-grid">
          <div className="qc-card">
            <div className="qc-card-top">
              <span>Poste A</span>
              <span
                className={`state-badge ${
                  qcA?.part_detected
                    ? qcA.conforming
                      ? 'ok'
                      : 'fault'
                    : 'standby'
                }`}
              >
                {qcA?.part_detected ? (qcA.conforming ? 'OK' : 'NOK') : ' Prêt '}
              </span>
            </div>
            {showLiveCams && (
              <img
                className="qc-thumb"
                src={`${hmiBase}/api/camera/poste_a.mjpg`}
                onError={(e) => {
                  const img = e.currentTarget;
                  if (!img.src.endsWith('.jpg')) img.src = `${hmiBase}/api/camera/poste_a.jpg`;
                }}
                alt="ZED 2 Poste A"
              />
            )}
            <div className="step-meta">
              {qcA?.summary || snapshot.cameraA.detectedObjects[0] || 'Observation Bloc A'}
            </div>
          </div>

          <div className="qc-card">
            <div className="qc-card-top">
              <span>Poste B (QC)</span>
              <span
                className={`state-badge ${
                  qcB?.part_detected
                    ? qcB.conforming
                      ? 'ok'
                      : 'fault'
                    : 'standby'
                }`}
              >
                {qcB?.part_detected ? (qcB.conforming ? 'OK' : 'NOK') : ' Prêt '}
              </span>
            </div>
            {showLiveCams && (
              <img
                className="qc-thumb"
                src={`${hmiBase}/api/camera/poste_b.mjpg`}
                onError={(e) => {
                  const img = e.currentTarget;
                  if (!img.src.endsWith('.jpg')) img.src = `${hmiBase}/api/camera/poste_b.jpg`;
                }}
                alt="ZED 2 Poste B"
              />
            )}
            <div className="step-meta">
              {qcB?.summary || snapshot.cameraB.detectedObjects[0] || 'Observation Bloc B'}
            </div>
          </div>
        </div>
      </div>

      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Séquence {snapshot.activeScenarioCode}</h2>
          <span className={`state-badge ${orch.cls}`}>
            <span className="status-dot" aria-hidden="true" />
            {orch.label}
          </span>
        </div>

        <ol className="step-list">
          {snapshot.steps.map((step) => (
            <li key={step.index} className={`step-row ${step.status}`}>
              <span className="step-index num" aria-hidden="true">
                {step.index}
              </span>
              <div className="step-title">{step.label}</div>
              <div className="step-meta">
                {typeof step.durationS === 'number' ? (
                  <span className="mono">{step.durationS.toFixed(1)} s</span>
                ) : (
                  step.owner
                )}
              </div>
            </li>
          ))}
        </ol>
      </div>

      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Événements</h2>
          <span className="step-meta mono">Cycle #{snapshot.cycleNumber}</span>
        </div>
        <ul className="event-list">
          {snapshot.events.slice(0, 4).map((ev) => (
            <li key={ev.id} className={`event-item ${ev.level}`}>
              <span className="event-time mono">{ev.timestamp}</span>
              <span className="event-msg">{ev.message}</span>
            </li>
          ))}
        </ul>
      </div>
    </aside>
  );
};
