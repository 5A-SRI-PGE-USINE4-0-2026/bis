import React, { useEffect, useId, useRef, useState } from 'react';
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
    return { cls: 'warning', label: 'PAUSE' };
  }
  switch (state) {
    case 'RUNNING':
      return { cls: 'active', label: 'EN COURS' };
    case 'VALIDATING':
      return { cls: 'warning', label: 'VALIDATION' };
    case 'FAULT_LOCKED':
      return { cls: 'fault', label: 'VERROU DÉFAUT' };
    case 'IDLE':
    default:
      return { cls: 'standby', label: 'ATTENTE' };
  }
}

function stepNumberCode(status: CellSnapshot['steps'][number]['status'], index: number): string {
  const padded = String(index).padStart(2, '0');
  switch (status) {
    case 'done':
      return `✓${padded}`;
    case 'active':
      return `▶${padded}`;
    case 'fault':
    case 'rejected':
      return `!${padded}`;
    case 'pending':
    default:
      return padded;
  }
}

function normalizeOwnerCode(owner: string, label: string): string {
  const src = `${owner} ${label}`.toLowerCase();
  if (src.includes('tiago')) return 'TIAGO';
  if (src.includes('staubli') || src.includes('stäubli') || src.includes('tx2')) return 'TX2';
  if (src.includes('kuka') || src.includes('kr6')) return 'KR6';
  if (src.includes('zed') || src.includes('cam') || src.includes('vision') || src.includes('qc')) return 'ZED2';
  if (src.includes('montrac a') || src.includes('rail a') || src.includes('navette l')) return 'MTR_A';
  if (src.includes('montrac b') || src.includes('rail b') || src.includes('navette r')) return 'MTR_B';
  if (src.includes('montrac')) return 'MTR';
  if (src.includes('hc10dt') || src.includes('poste a') || src.includes('yaskawa a')) return 'HC10DT';
  if (src.includes('hc10') || src.includes('poste b') || src.includes('yaskawa b')) return 'HC10';
  return owner.slice(0, 7).toUpperCase() || 'SUP_L1';
}

function normalizeStationTag(raw: string): string {
  const low = raw.toLowerCase();
  if (low.includes('zed') && low.includes('a')) return 'ZED2_A';
  if (low.includes('zed') && low.includes('b')) return 'ZED2_B';
  if (low.includes('perception') || low.includes('vision') || low.includes('qc')) return 'ZED2_QC';
  if (low.includes('tiago')) return 'TIAGO';
  if (low.includes('staubli') || low.includes('stäubli') || low.includes('tx2')) return 'TX2_B';
  if (low.includes('kuka') || low.includes('kr6')) return 'KR6_A';
  if (low.includes('montrac_a') || low.includes('left')) return 'MTR_A';
  if (low.includes('montrac_b') || low.includes('right')) return 'MTR_B';
  if (low.includes('montrac')) return 'MONTRAC';
  if (low.includes('poste_a') || low.includes('hc10dt') || low.includes('yaskawa_a')) return 'POSTE_A';
  if (low.includes('poste_b') || low.includes('hc10') || low.includes('yaskawa_b')) return 'POSTE_B';
  if (low.includes('safe') || low.includes('estop') || low.includes('iso') || low.includes('urgence')) return 'SÉCU';
  if (low.includes('vla') || low.includes('pddl') || low.includes('nl')) return 'PDDL_L8';
  return 'SUP_L1';
}

/**
 * Transforme tout message brut (y compris les trames JSON {"event_id":...})
 * en ligne tabulaire industrielle propre : { station, detail, time }.
 */
export function parseStructuredEvent(ev: CellSnapshot['events'][number]): {
  time: string;
  station: string;
  detail: string;
} {
  let time = ev.timestamp || '--:--:--';
  const rawMsg = (ev.message ?? '').trim();

  // Détection d'un objet JSON complet ou préfixé
  const braceStart = rawMsg.indexOf('{');
  const braceEnd = rawMsg.lastIndexOf('}');
  if (braceStart !== -1 && braceEnd > braceStart) {
    const candidate = rawMsg.slice(braceStart, braceEnd + 1);
    try {
      const parsed = JSON.parse(candidate) as Record<string, unknown>;
      const rawStation = String(
        parsed.station ?? parsed.station_id ?? parsed.source ?? parsed.node ?? parsed.actor ?? ''
      );
      const station = normalizeStationTag(rawStation || rawMsg);

      if (typeof parsed.timestamp === 'string' && parsed.timestamp.includes('T')) {
        const hhmmss = parsed.timestamp.split('T')[1]?.slice(0, 8);
        if (hhmmss) time = hhmmss;
      }

      const parts: string[] = [];
      const partId = parsed.part_id ?? parsed.workpiece_id;
      if (partId) parts.push(`[${String(partId)}]`);

      const mainText =
        parsed.summary ??
        parsed.detail ??
        parsed.message ??
        parsed.action ??
        parsed.event_type ??
        parsed.event ??
        parsed.stage;
      if (mainText) {
        parts.push(String(mainText).replace(/_/g, ' '));
      }

      if (typeof parsed.conforming === 'boolean') {
        parts.push(parsed.conforming ? 'QC=OK' : 'QC=NOK');
      } else if (parsed.quality_status) {
        parts.push(`QC=${String(parsed.quality_status)}`);
      }

      if (typeof parsed.orientation_deg === 'number' || typeof parsed.theta_deg === 'number') {
        const deg = Number(parsed.orientation_deg ?? parsed.theta_deg);
        parts.push(`θ=${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°`);
      }
      if (typeof parsed.height_mm === 'number' || typeof parsed.z_mm === 'number') {
        const zmm = Number(parsed.height_mm ?? parsed.z_mm);
        parts.push(`z=${zmm.toFixed(0)}mm`);
      }
      if (typeof parsed.confidence === 'number') {
        parts.push(`conf=${Math.round(parsed.confidence * 100)}%`);
      }

      const detail = parts.join(' · ') || 'Événement traçabilité enregistré';
      return { time, station, detail };
    } catch {
      // Poursuite en analyse texte standard si accolade non-JSON
    }
  }

  // Extraction d'un préfixe [Station] éventuel
  const bracketMatch = rawMsg.match(/^\[([^\]]+)\]\s*(.*)$/);
  if (bracketMatch) {
    return {
      time,
      station: normalizeStationTag(bracketMatch[1]),
      detail: bracketMatch[2] || rawMsg,
    };
  }

  return {
    time,
    station: normalizeStationTag(rawMsg),
    detail: rawMsg,
  };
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

  // Repli light-dismiss obligatoire si HTMLDialogElement.prototype.closedBy est absent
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
    modalCam === 'poste_a'
      ? 'CAM-A1 · ZED 2 POSTE A (ASSEMBLAGE OP1)'
      : 'CAM-B1 · ZED 2 POSTE B (CONTRÔLE QUALITÉ FINAL)';
  const activeModalUrl = modalCam ? `${hmiBase}/api/camera/${modalCam}.mjpg` : '';
  const activeModalFallbackUrl = modalCam ? `${hmiBase}/api/camera/${modalCam}.jpg` : '';

  return (
    <aside className="orchestrator-rail" aria-label="Conduite cellule et traçabilité">
      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Conduite Ordre (A → TIAGo → B)</h2>
          <span className={`scada-tag ${canCommand ? 'ok' : 'standby'}`}>
            <span className="scada-led" aria-hidden="true" />
            <span>{canCommand ? 'CMD ACTIVE' : 'LECTURE SEULE'}</span>
          </span>
        </div>

        <div className="batch-progress-row">
          <div className="batch-progress-hdr">
            <label htmlFor={batchProgressId} className="field-label">
              Avancement lot
            </label>
            <span className="mono step-meta">
              {completedCycles} / {targetCycles} PCS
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
              Taille lot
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
              Injection défaut
            </label>
            <select
              id={defectId}
              data-testid="select-order-defect"
              className="text-input mono"
              value={defectIdx}
              onChange={(e) => setDefectIdx(Number(e.target.value))}
            >
              <option value={0}>AUCUN</option>
              <option value={1}>PIÈCE #1 NOK</option>
              <option value={2}>PIÈCE #2 NOK</option>
              <option value={3}>PIÈCE #3 NOK</option>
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
            <span>Inspection ZED 2</span>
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
            <span>▶ LANCER ORDRE</span>
          </button>
          <button
            type="button"
            data-testid="btn-pause-order"
            className="action-btn"
            disabled={!canCommand}
            onClick={onTogglePause}
          >
            <span>{isPaused ? '▶ REPRENDRE' : '❚❚ PAUSE'}</span>
          </button>
          <button
            type="button"
            data-testid="btn-reset-cell"
            className="action-btn"
            disabled={!canCommand}
            onClick={onReset}
          >
            <span>↺ INIT</span>
          </button>
        </div>

        <div className="scenario-quick-row">
          <span className="field-label">PRÉRÉGLAGES :</span>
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
            J2 TIAGO A→B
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
            J1 BLOC A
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
            J1-ALT
          </button>
        </div>
      </div>

      <div className="rail-section">
        <div className="rail-heading-row">
          <h2 className="section-title">Inspection Vision ZED 2</h2>
          <button
            type="button"
            data-testid="btn-toggle-mjpeg"
            className="scenario-chip"
            aria-pressed={showLiveCams}
            onClick={() => setShowLiveCams((v) => !v)}
          >
            <span>{showLiveCams ? 'MASQUER FLUX' : 'FLUX MJPEG'}</span>
          </button>
        </div>

        <div className="qc-mini-grid">
          <div className="qc-card">
            <div className="qc-card-top">
              <span>CAM-A1 · POSTE A</span>
              <span
                className={`scada-tag ${
                  qcA?.part_detected ? (qcA.conforming ? 'ok' : 'fault') : 'standby'
                }`}
              >
                <span className="scada-led" aria-hidden="true" />
                <span>{qcA?.part_detected ? (qcA.conforming ? 'OK' : 'NOK') : 'PRÊT'}</span>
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
            <div className="step-meta mono">
              {qcA?.part_detected
                ? `θ=${(qcA.orientation_deg ?? 0).toFixed(1)}° · conf=${Math.round((qcA.confidence ?? 0) * 100)}%`
                : snapshot.cameraA.detectedObjects[0] || ' Post-Op1 en attente'}
            </div>
            <button
              type="button"
              data-testid="btn-zoom-cam-a"
              className="scenario-chip qc-zoom-btn"
              aria-label="Agrandir caméra ZED 2 Poste A"
              onClick={() => openCameraModal('poste_a')}
            >
              <span>[ + ] VUE CAM-A1</span>
            </button>
          </div>

          <div className="qc-card">
            <div className="qc-card-top">
              <span>CAM-B1 · QC FINAL</span>
              <span
                className={`scada-tag ${
                  qcB?.part_detected ? (qcB.conforming ? 'ok' : 'fault') : 'standby'
                }`}
              >
                <span className="scada-led" aria-hidden="true" />
                <span>{qcB?.part_detected ? (qcB.conforming ? 'OK' : 'NOK') : 'PRÊT'}</span>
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
            <div className="step-meta mono">
              {qcB?.part_detected
                ? `θ=${(qcB.orientation_deg ?? 0).toFixed(1)}° · conf=${Math.round((qcB.confidence ?? 0) * 100)}%`
                : snapshot.cameraB.detectedObjects[0] || 'QC final en attente'}
            </div>
            <button
              type="button"
              data-testid="btn-zoom-cam-b"
              className="scenario-chip qc-zoom-btn"
              aria-label="Agrandir caméra ZED 2 Poste B"
              onClick={() => openCameraModal('poste_b')}
            >
              <span>[ + ] VUE CAM-B1</span>
            </button>
          </div>
        </div>
      </div>

      <div className="rail-section no-pad">
        <div className="rail-heading-row">
          <h2 className="section-title">Séquence {snapshot.activeScenarioCode}</h2>
          <span className={`scada-tag ${orch.cls}`}>
            <span className="scada-led" aria-hidden="true" />
            <span>{orch.label}</span>
          </span>
        </div>

        <div className="seq-scroll">
          <table className="seq-table" aria-label="Séquence d'opérations PlanSys2">
            <thead>
              <tr>
                <th scope="col">N°</th>
                <th scope="col">Unité</th>
                <th scope="col">Opération</th>
                <th scope="col">T</th>
              </tr>
            </thead>
            <tbody>
              {snapshot.steps.map((step) => (
                <tr key={step.index} className={`seq-row ${step.status}`}>
                  <td className="seq-num">{stepNumberCode(step.status, step.index)}</td>
                  <td className="seq-unit">{normalizeOwnerCode(step.owner, step.label)}</td>
                  <td className="seq-op">{step.label}</td>
                  <td className="seq-dur">
                    {typeof step.durationS === 'number' ? `${step.durationS.toFixed(1)}s` : '—'}
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>

      <div className="rail-section no-pad">
        <div className="rail-heading-row">
          <h2 className="section-title">Journal Traçabilité</h2>
          <span className="step-meta mono">CYCLE #{snapshot.cycleNumber}</span>
        </div>
        <div className="log-scroll">
          <table className="log-table" aria-label="Journal structuré des événements cellule">
            <thead>
              <tr>
                <th scope="col">Heure</th>
                <th scope="col">Poste</th>
                <th scope="col">Événement / Mesure</th>
              </tr>
            </thead>
            <tbody>
              {snapshot.events.slice(0, 8).map((ev) => {
                const row = parseStructuredEvent(ev);
                return (
                  <tr key={ev.id} className={`log-row ${ev.level}`}>
                    <td className="log-time">{row.time}</td>
                    <td className="log-station">{row.station}</td>
                    <td className="log-msg">{row.detail}</td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </div>

      {/* Fenêtre modale native <dialog closedby="any"> (sans role="dialog" ni aria-modal redondants) */}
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
              <span>[ ESC ] FERMER</span>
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
                className={`scada-tag ${
                  activeModalQc?.part_detected
                    ? activeModalQc.conforming
                      ? 'ok'
                      : 'fault'
                    : 'standby'
                }`}
              >
                <span className="scada-led" aria-hidden="true" />
                <span>
                  {activeModalQc?.part_detected
                    ? activeModalQc.conforming
                      ? 'CONFORME (OK)'
                      : 'DÉFAUT DÉTECTÉ (NOK)'
                    : 'ATTENTE ACQUISITION'}
                </span>
              </span>
              <span className="mono step-meta">
                CONF={Math.round((activeModalQc?.confidence ?? 0) * 100)}% · θ=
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
