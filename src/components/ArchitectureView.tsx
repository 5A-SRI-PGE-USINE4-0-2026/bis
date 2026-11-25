import React, { useId, useState } from 'react';
import type {
  CellSnapshot,
  ConnectionState,
  RosConfig,
  TelemetrySourceMode,
} from '../types/cell';

interface ArchitectureViewProps {
  headingRef?: React.RefObject<HTMLHeadingElement>;
  snapshot: CellSnapshot;
  config: RosConfig;
  sourceMode: TelemetrySourceMode;
  connectionState: ConnectionState;
  connectionDetail: string;
  onSaveRosbridgeUrl: (url: string) => void;
  onChangeSourceMode: (mode: TelemetrySourceMode) => void;
}

export const ArchitectureView: React.FC<ArchitectureViewProps> = ({
  headingRef,
  snapshot,
  config,
  sourceMode,
  connectionState,
  connectionDetail,
  onSaveRosbridgeUrl,
  onChangeSourceMode,
}) => {
  const [urlDraft, setUrlDraft] = useState(config.rosbridgeUrl);
  const urlInputId = useId();

  const handleSubmit = (event: React.FormEvent) => {
    event.preventDefault();
    const cleaned = urlDraft.trim();
    if (!cleaned) return;
    onSaveRosbridgeUrl(cleaned);
    onChangeSourceMode('rosbridge');
  };

  return (
    <div className="page-container">
      <section className="panel-block">
        <div className="panel-header">
          <h2 ref={headingRef} tabIndex={-1} className="section-title">
            Passerelle WebSocket ROS 2 (`mfja_orchestrator` · Protocole rosbridge v2)
          </h2>
          <span className={`scada-tag ${snapshot.gzSimFlag ? 'active' : 'ready'}`}>
            <span className="scada-led" aria-hidden="true" />
            <span>
              GZ_SIM={snapshot.gzSimFlag ? 'TRUE' : 'FALSE'} · LIVE={snapshot.simConnected ? 'TRUE' : 'FALSE'}
            </span>
          </span>
        </div>
        <div className="panel-body">
          <form className="config-form" onSubmit={handleSubmit}>
            <div className="field-group">
              <label className="field-label" htmlFor={urlInputId}>
                Endpoint WebSocket (`ws://host:9090`)
              </label>
              <input
                id={urlInputId}
                type="url"
                required
                className="text-input mono"
                value={urlDraft}
                onChange={(e) => setUrlDraft(e.target.value)}
                placeholder="ws://localhost:9090"
              />
            </div>
            <button type="submit" className="action-btn primary">
              CONNECTER
            </button>
            <button
              type="button"
              className="action-btn"
              onClick={() => onChangeSourceMode('demo')}
            >
              MODE DÉMO
            </button>
          </form>
          <p className="metric-label config-status-note">
            {sourceMode === 'demo'
              ? 'RELECTURE LOCALE ACTIVE (AUCUNE ÉMISSION ROS 2).'
              : `${connectionDetail.toUpperCase()} (${connectionState.toUpperCase()}) · TRANSFERT A↔B EXCLUSIF : PAL TIAGo.`}
          </p>
        </div>
      </section>

      <section className="panel-block">
        <div className="panel-header">
          <h2 className="section-title">Table d&apos;état du Bus ROS 2 Jazzy</h2>
          <span className="step-meta mono">TOPICS DE COMMANDE &amp; RETOUR D&apos;ÉTAT</span>
        </div>
        <div
          tabIndex={0}
          role="region"
          aria-labelledby="ros-topics-caption"
          className="data-table-wrap"
        >
          <table className="data-table">
            <caption id="ros-topics-caption" className="table-caption">
              Topics de commande et télémétrie ROS 2 de la cellule Salle 315 MFJA
            </caption>
            <thead>
              <tr>
                <th scope="col">Topic ROS 2</th>
                <th scope="col">Type Message</th>
                <th scope="col">Nœud Producteur / Contrôleur</th>
                <th scope="col">Cadence (Hz)</th>
                <th scope="col">État</th>
              </tr>
            </thead>
            <tbody>
              {snapshot.rosTopics.map((item) => (
                <tr key={item.topic}>
                  <th scope="row" className="mono">
                    {item.topic}
                  </th>
                  <td className="mono">{item.messageType}</td>
                  <td className="mono">{item.nodeOwner}</td>
                  <td className="mono">{(item.hz ?? 0).toFixed(1)}</td>
                  <td>
                    <span className={`scada-tag ${item.active ? 'ok' : 'standby'}`}>
                      <span className="scada-led" aria-hidden="true" />
                      <span>{item.active ? 'ACTIF' : 'VEILLE'}</span>
                    </span>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </section>
    </div>
  );
};
