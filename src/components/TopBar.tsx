import React from 'react';
import { Activity, Cpu, OctagonAlert, ShieldCheck, UserCheck, Zap } from 'lucide-react';
import type { ConnectionState, TelemetrySourceMode } from '../types/cell';

export type ActiveTab = 'cell' | 'supervisor' | 'ros';

interface TopBarProps {
  activeTab: ActiveTab;
  onSelectTab: (tab: ActiveTab) => void;
  sourceMode: TelemetrySourceMode;
  connectionState: ConnectionState;
  simConnected: boolean;
  estopActive: boolean;
  humanInZone: boolean;
  onToggleEstop: () => void;
  onToggleHuman: () => void;
  timestamp: string;
}

export const TopBar: React.FC<TopBarProps> = ({
  activeTab,
  onSelectTab,
  sourceMode,
  connectionState,
  simConnected,
  estopActive,
  humanInZone,
  onToggleEstop,
  onToggleHuman,
  timestamp,
}) => {
  const sourcePillClass =
    sourceMode === 'demo'
      ? 'source-pill demo'
      : connectionState === 'connected'
        ? 'source-pill live'
        : 'source-pill error';

  const sourceLabel =
    sourceMode === 'demo'
      ? 'Démo locale'
      : connectionState === 'connected'
        ? simConnected
          ? 'Simulation ROS 2 Live'
          : 'Orchestrateur connecté'
        : connectionState === 'connecting'
          ? 'Connexion...'
          : 'Orchestrateur hors ligne';

  const canCommand = sourceMode === 'rosbridge' && connectionState === 'connected';

  return (
    <header className="top-bar">
      <div className="brand-block">
        <h1 className="brand-title">Salle 315 MFJA · Usine 4.0</h1>
        <span className="readonly-tag" title="Liaison exclusive Bloc A ↔ Bloc B assurée par TIAGo">
          <Zap size={13} aria-hidden="true" />
          Lien A↔B : TIAGo exclusif
        </span>
      </div>

      <nav className="top-nav" aria-label="Navigation">
        <button
          type="button"
          data-testid="tab-cell"
          className="nav-tab"
          aria-current={activeTab === 'cell' ? 'page' : undefined}
          onClick={() => onSelectTab('cell')}
        >
          <Activity size={15} aria-hidden="true" />
          Cellule
        </button>
        <button
          type="button"
          data-testid="tab-supervisor"
          className="nav-tab"
          aria-current={activeTab === 'supervisor' ? 'page' : undefined}
          onClick={() => onSelectTab('supervisor')}
        >
          <ShieldCheck size={15} aria-hidden="true" />
          Superviseur &amp; L8
        </button>
        <button
          type="button"
          data-testid="tab-ros"
          className="nav-tab"
          aria-current={activeTab === 'ros' ? 'page' : undefined}
          onClick={() => onSelectTab('ros')}
        >
          <Cpu size={15} aria-hidden="true" />
          ROS 2
        </button>
      </nav>

      <div className="top-status-cluster">
        <button
          type="button"
          data-testid="btn-human-toggle"
          className={`top-ctrl-btn ${humanInZone ? 'warning' : ''}`}
          disabled={!canCommand}
          onClick={onToggleHuman}
          title="Simuler présence opérateur collaboratif ISO/TS 15066"
        >
          <UserCheck size={13} aria-hidden="true" />
          Opérateur : {humanInZone ? 'EN ZONE' : 'ABSENT'}
        </button>

        <button
          type="button"
          data-testid="btn-estop-toggle"
          className={`top-ctrl-btn estop ${estopActive ? 'latched' : ''}`}
          disabled={!canCommand}
          onClick={onToggleEstop}
          title="Commande bidirectionnelle d'arrêt d'urgence (/usine40/safety/estop)"
        >
          <OctagonAlert size={13} aria-hidden="true" />
          {estopActive ? 'DÉVERROUILLER E-STOP' : "ARRÊT D'URGENCE"}
        </button>

        <span className={sourcePillClass}>
          <span className="status-dot" aria-hidden="true" />
          {sourceLabel}
        </span>
        <span className="clock-readout mono">{timestamp}</span>
      </div>
    </header>
  );
};
