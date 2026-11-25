import React, { useEffect, useId, useRef, useState } from 'react';
import {
  AlertTriangle,
  Camera,
  CheckCircle2,
  Maximize2,
  Pause,
  Play,
  RotateCcw,
  Send,
  X,
  XCircle,
} from 'lucide-react';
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

type ModalCameraId = 'poste_a' | 'poste_b';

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

function stepStatusIcon(status: CellSnapshot['steps'][number]['status'], index: number): string {
  switch (status) {
    case 'done':
      return '✓';
    case 'active':
      return '▶';
    case 'fault':
    case 'rejected':
      return '!';
    case 'pending':
    default:
      return String(index);
  }
}

function eventLevelPrefix(level: CellSnapshot['events'][number]['level']): string {
  switch (level) {
    case 'ok':
      return '✓';
    case 'warning':
      return '▲';
    case 'fault':
      return '✕';
    case 'info':
    default:
      return 'ℹ';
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
  const [modalCam, setModalCam] = useState<ModalCameraId | null>(null);

  const dialogRef = useRef<HTMLDialogElement | null>(null);
  const qtyId = useId();
  const defectId = useId();
  const qcChkId = useId();
  const reworkChkId = useId();
  const batchProgressId = useId();
  const modalTitleId = useId();

  // Mandatory light-dismiss fallback where HTMLDialogElement.prototype.closedBy is unsupported
  useEffect(() => {
    const dialog = dialogRef.current;
    if (!dialog || 'closedBy' in HTMLDialogElement.prototype) {
      return;
    }

    const handleBackdropClick = (event: MouseEvent) => {
      if (event.target !== dialog) return;
      const rect = dialog.getBoundingClientRect();
      const isInsideContent =
        rect.top <= event.clientY &&
        event.clientY <= rect.top + rect.height &&
        rect.left <= event.clientX &&
        event.clientX <= rect.left + rect.width;
      if (!isInsideContent) {
        dialog.close();
      }
    };

    dialog.addEventListener('click', handleBackdropClick);
    return () => {
      dialog.removeEventListener('click', handleBackdropClick);
    };
  }, []);

  const openCameraModal = (cam: ModalCameraId) => {
    setModalCam(cam);
    const dlg = dialogRef.current;
    if (dlg && !dlg.open) {
      dlg.showModal();
    }
  };

  const isPaused = Boolean(snapshot.liveSim?.paused);
  const orch = orchestratorBadge(snapshot.orchestratorState, isPaused);
  const hmiBase = (snapshot.liveSim?.hmiHttpUrl || snapshot.hmiHttpUrl || 'http://localhost:8080').replace(
    /\/$/,
    ''
  );
  const qcA = snapshot.liveSim?.qcPosteA;
  const qcB = snapshot.liveSim?.qcPosteB;

  const completedCycles = Math.max(0, snapshot.kpis.completedCycles);
  const targetCycles = Math.max(1, snapshot.kpis.targetBatchCycles);

  const activeModalQc = modalCam === 'poste_a' ? qcA : qcB;
  const activeModalLabel =
    modalCam === 'poste_a' ? 'Caméra ZED 2 — Poste A (Assemblage Op1)' : 'Caméra ZED 2 — Poste B (Contrôle Qualité Final)';
  const activeModalUrl = modalCam ? `${hmiBase}/api/camera/${modalCam}.mjpg` : '';
  const activeModalFallbackUrl = modalCam ? `${hmiBase}/api/camera/${modalCam}.jpg` : '';

  return (
    <aside className="orchestrator-rail" aria-label="Pilotage et séquence orchestrée">
      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Pilotage Production (A → TIAGo → B)</h2>
          <span className={`state-badge ${canCommand ? 'ok' : 'standby'}`}>
            {canCommand ? <CheckCircle2 size={12} aria-hidden="true" /> : <AlertTriangle size={12} aria-hidden="true" />}
            <span>{canCommand ? 'Bidirectionnel' : 'Hors ligne'}</span>
          </span>
        </div>

        <div className="batch-progress-row">
          <div className="batch-progress-hdr">
            <label htmlFor={batchProgressId} className="field-label">
              Progression lot
            </label>
            <span className="mono step-meta">
              {completedCycles} / {targetCycles} pièces
            </span>
          </div>
          <progress
            id={batchProgressId}
            className="batch-progress"
            max={targetCycles}
            value={Math.min(completedCycles, targetCycles)}
          >
            {Math.round((Math.min(completedCycles, targetCycles) / targetCycles) * 100)} %
          </progress>
        </div>

        <div className="control-grid">
          <div className="field-group">
            <label className="field-label" htmlFor={qtyId}>
              Quantité
            </label>
            <input
              id={qtyId}
              type="number"
              data-testid="input-order-qty"
              min={1}
              max={20}
              required
              className="text-input mono"
              value={quantity}
              onChange={(e) => setQuantity(Math.max(1, Math.min(20, Number(e.target.value) || 1)))}
            />
          </div>
          <div className="field-group">
            <label className="field-label" htmlFor={defectId}>
              Défaut simulé
            </label>
            <select
              id={defectId}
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
          </div>
        </div>

        <div className="chk-row">
          <label className="chk-item" htmlFor={qcChkId}>
            <input
              id={qcChkId}
              type="checkbox"
              data-testid="chk-order-qc"
              className="visually-hidden-fallback"
              checked={enableQc}
              onChange={(e) => setEnableQc(e.target.checked)}
            />
            <span>QC ZED 2</span>
          </label>
          <label className="chk-item" htmlFor={reworkChkId}>
            <input
              id={reworkChkId}
              type="checkbox"
              data-testid="chk-order-rework"
              className="visually-hidden-fallback"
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
            <span>Lancer Ordre</span>
          </button>
          <button
            type="button"
            data-testid="btn-pause-order"
            className="action-btn"
            disabled={!canCommand}
            onClick={onTogglePause}
          >
            {isPaused ? <Play size={13} aria-hidden="true" /> : <Pause size={13} aria-hidden="true" />}
            <span>{isPaused ? 'Reprendre' : 'Pause'}</span>
          </button>
          <button
            type="button"
            data-testid="btn-reset-cell"
            className="action-btn"
            disabled={!canCommand}
            onClick={onReset}
          >
            <RotateCcw size={13} aria-hidden="true" />
            <span>Reset</span>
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
            aria-pressed={showLiveCams}
            onClick={() => setShowLiveCams((v) => !v)}
          >
            <Camera size={12} aria-hidden="true" />
            <span>{showLiveCams ? 'Masquer flux' : 'Flux MJPEG'}</span>
          </button>
        </div>

        <div className="qc-mini-grid">
          <div className="qc-card">
            <div className="qc-card-top">
              <span>Poste A</span>
              <span
                className={`state-badge ${
                  qcA?.part_detected ? (qcA.conforming ? 'ok' : 'fault') : 'standby'
                }`}
              >
                {qcA?.part_detected ? (
                  qcA.conforming ? (
                    <>
                      <CheckCircle2 size={11} aria-hidden="true" /> OK
                    </>
                  ) : (
                    <>
                      <XCircle size={11} aria-hidden="true" /> NOK
                    </>
                  )
                ) : (
                  'Prêt'
                )}
              </span>
            </div>
            {showLiveCams && (
              <img
                className="qc-thumb"
                width={320}
                height={180}
                src={`${hmiBase}/api/camera/poste_a.mjpg`}
                onError={(e) => {
                  const img = e.currentTarget;
                  if (!img.src.endsWith('.jpg')) img.src = `${hmiBase}/api/camera/poste_a.jpg`;
                }}
                alt="Flux annoté ZED 2 Poste A"
              />
            )}
            <div className="step-meta">
              {qcA?.summary || snapshot.cameraA.detectedObjects[0] || 'Observation Bloc A'}
            </div>
            <button
              type="button"
              data-testid="btn-zoom-cam-a"
              className="scenario-chip qc-zoom-btn"
              aria-label="Agrandir caméra ZED 2 Poste A"
              onClick={() => openCameraModal('poste_a')}
            >
              <Maximize2 size={11} aria-hidden="true" />
              <span>Agrandir</span>
            </button>
          </div>

          <div className="qc-card">
            <div className="qc-card-top">
              <span>Poste B (QC)</span>
              <span
                className={`state-badge ${
                  qcB?.part_detected ? (qcB.conforming ? 'ok' : 'fault') : 'standby'
                }`}
              >
                {qcB?.part_detected ? (
                  qcB.conforming ? (
                    <>
                      <CheckCircle2 size={11} aria-hidden="true" /> OK
                    </>
                  ) : (
                    <>
                      <XCircle size={11} aria-hidden="true" /> NOK
                    </>
                  )
                ) : (
                  'Prêt'
                )}
              </span>
            </div>
            {showLiveCams && (
              <img
                className="qc-thumb"
                width={320}
                height={180}
                src={`${hmiBase}/api/camera/poste_b.mjpg`}
                onError={(e) => {
                  const img = e.currentTarget;
                  if (!img.src.endsWith('.jpg')) img.src = `${hmiBase}/api/camera/poste_b.jpg`;
                }}
                alt="Flux annoté ZED 2 Poste B Contrôle Qualité"
              />
            )}
            <div className="step-meta">
              {qcB?.summary || snapshot.cameraB.detectedObjects[0] || 'Observation Bloc B'}
            </div>
            <button
              type="button"
              data-testid="btn-zoom-cam-b"
              className="scenario-chip qc-zoom-btn"
              aria-label="Agrandir caméra ZED 2 Poste B"
              onClick={() => openCameraModal('poste_b')}
            >
              <Maximize2 size={11} aria-hidden="true" />
              <span>Agrandir</span>
            </button>
          </div>
        </div>
      </div>

      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Séquence {snapshot.activeScenarioCode}</h2>
          <span className={`state-badge ${orch.cls}`}>
            <span className="status-dot" aria-hidden="true" />
            <span>{orch.label}</span>
          </span>
        </div>

        <ol className="step-list" role="list">
          {snapshot.steps.map((step) => (
            <li key={step.index} className={`step-row ${step.status}`}>
              <span className="step-index num" aria-hidden="true">
                {stepStatusIcon(step.status, step.index)}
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
        <ul className="event-list" role="list">
          {snapshot.events.slice(0, 4).map((ev) => (
            <li key={ev.id} className={`event-item ${ev.level}`}>
              <span className="event-time mono">
                {eventLevelPrefix(ev.level)} {ev.timestamp}
              </span>
              <span className="event-msg">{ev.message}</span>
            </li>
          ))}
        </ul>
      </div>

      {/* Native top-layer modal <dialog closedby="any"> (no redundant role="dialog" or aria-modal) */}
      <dialog
        ref={dialogRef}
        closedby="any"
        aria-labelledby={modalTitleId}
        className="cam-lightbox"
        data-testid="dialog-zed2-cam"
        onClose={() => {
          if (dialogRef.current) {
            dialogRef.current.returnValue = '';
          }
          setModalCam(null);
        }}
      >
        <div className="cam-lightbox-header">
          <h1 id={modalTitleId} className="cam-lightbox-title">
            {activeModalLabel}
          </h1>
          <form method="dialog">
            <button
              type="submit"
              data-testid="btn-close-cam-dialog"
              className="action-btn"
              autoFocus
            >
              <X size={14} aria-hidden="true" />
              <span>Fermer</span>
            </button>
          </form>
        </div>

        {modalCam && (
          <div className="cam-lightbox-body">
            <img
              className="cam-modal-feed"
              width={640}
              height={360}
              src={activeModalUrl}
              onError={(e) => {
                const img = e.currentTarget;
                if (activeModalFallbackUrl && !img.src.endsWith('.jpg')) {
                  img.src = activeModalFallbackUrl;
                }
              }}
              alt={activeModalLabel}
            />
            <div className="cam-lightbox-meta">
              <span
                className={`state-badge ${
                  activeModalQc?.part_detected
                    ? activeModalQc.conforming
                      ? 'ok'
                      : 'fault'
                    : 'standby'
                }`}
              >
                {activeModalQc?.part_detected
                  ? activeModalQc.conforming
                    ? '✓ Conforme (OK)'
                    : '✕ Défaut détecté (NOK)'
                  : 'En attente inspection'}
              </span>
              <span className="mono step-meta">
                Confiance : {Math.round((activeModalQc?.confidence ?? 0) * 100)} % · Angle :{' '}
                {(activeModalQc?.orientation_deg ?? 0).toFixed(1)}°
              </span>
              <span className="step-meta">
                {activeModalQc?.summary ||
                  (modalCam === 'poste_a'
                    ? snapshot.cameraA.detectedObjects.join(' · ')
                    : snapshot.cameraB.detectedObjects.join(' · '))}
              </span>
            </div>
          </div>
        )}
      </dialog>
    </aside>
  );
};
