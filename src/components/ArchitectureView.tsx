import React, { useId, useState } from 'react';
import { CheckCircle2, PauseCircle } from 'lucide-react';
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
            Pont WebSocket Bidirectionnel ROS 2 (mfja_orchestrator)
          </h2>
          <span className={`state-badge ${snapshot.gzSimFlag ? 'active' : 'ready'} mono`}>
            gz_sim:={snapshot.gzSimFlag ? 'true' : 'false'} · sim_live:={snapshot.simConnected ? 'true' : 'false'}
          </span>
        </div>
        <div className="panel-body">
          <form className="config-form" onSubmit={handleSubmit}>
            <div className="field-group">
              <label className="field-label" htmlFor={urlInputId}>
                Serveur WebSocket rosbridge v2 (`mfja_orchestrator` :9090)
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
              Connecter
            </button>
            <button
              type="button"
              className="action-btn"
              onClick={() => onChangeSourceMode('demo')}
            >
              Mode démo
            </button>
          </form>
          <p className="metric-label config-status-note">
            {sourceMode === 'demo'
              ? 'Relecture locale active.'
              : `${connectionDetail} (${connectionState}) · Liaison inter-blocs exclusive : PAL TIAGo.`}
          </p>
        </div>
      </section>

      <section className="panel-block">
        <div className="panel-header">
          <h2 className="section-title">Interfaces ROS 2 &amp; Simulation connectées</h2>
          <span className="step-meta">Télémétrie boucle fermée + services `/usine40/*`</span>
        </div>
        <div
          tabIndex={0}
          role="region"
          aria-labelledby="ros-topics-caption"
          className="data-table-wrap"
        >
          <table className="data-table">
            <caption id="ros-topics-caption" className="table-caption">
              Topics de commande et retour d&apos;état ROS 2 Jazzy de la cellule Salle 315
            </caption>
            <thead>
              <tr>
                <th scope="col">Topic</th>
                <th scope="col">Type ROS 2</th>
                <th scope="col">Producteur / Contrôleur</th>
                <th scope="col">Hz</th>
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
                  <td>{item.nodeOwner}</td>
                  <td className="mono">{(item.hz ?? 0).toFixed(1)}</td>
                  <td>
                    <span className={`state-badge ${item.active ? 'ok' : 'standby'}`}>
                      {item.active ? (
                        <CheckCircle2 size={12} aria-hidden="true" />
                      ) : (
                        <PauseCircle size={12} aria-hidden="true" />
                      )}
                      <span>{item.active ? 'Actif' : 'Inactif'}</span>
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
