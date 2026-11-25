import React, { useRef } from 'react';
import type {
  CellSnapshot,
  ConnectionState,
  TelemetrySourceMode,
} from '../types/cell';

export type ActiveTab = 'cell' | 'supervisor' | 'ros';
export type UiTheme = 'dark' | 'light';

interface TopBarProps {
  activeTab: ActiveTab;
  onSelectTab: (tab: ActiveTab, fromKeyboard?: boolean) => void;
  theme: UiTheme;
  onToggleTheme: () => void;
  sourceMode: TelemetrySourceMode;
  connectionState: ConnectionState;
  simConnected: boolean;
  orchestratorState: CellSnapshot['orchestratorState'];
  completedCycles: number;
  targetCycles: number;
  averageCycleTimeS: number;
  estopActive: boolean;
  humanInZone: boolean;
  onToggleEstop: () => void;
  onToggleHuman: () => void;
  timestamp: string;
}

const TAB_ITEMS: ReadonlyArray<{
  id: ActiveTab;
  code: string;
  btnId: string;
  testId: string;
  label: string;
}> = [
  { id: 'cell', code: '01', btnId: 'tab-btn-cell', testId: 'tab-cell', label: 'Cellule' },
  {
    id: 'supervisor',
    code: '02',
    btnId: 'tab-btn-supervisor',
    testId: 'tab-supervisor',
    label: 'Superviseur L1/L8',
  },
  { id: 'ros', code: '03', btnId: 'tab-btn-ros', testId: 'tab-ros', label: 'Bus ROS 2' },
];

export const TopBar: React.FC<TopBarProps> = ({
  activeTab,
  onSelectTab,
  theme,
  onToggleTheme,
  sourceMode,
  connectionState,
  simConnected,
  orchestratorState,
  completedCycles,
  targetCycles,
  averageCycleTimeS,
  estopActive,
  humanInZone,
  onToggleEstop,
  onToggleHuman,
  timestamp,
}) => {
  const tabRefs = useRef<Array<HTMLButtonElement | null>>([]);

  const sourceTagClass =
    sourceMode === 'demo'
      ? 'scada-tag active'
      : connectionState === 'connected'
        ? 'scada-tag ok'
        : 'scada-tag fault';

  const sourceCode =
    sourceMode === 'demo'
      ? 'DÉMO LOCALE'
      : connectionState === 'connected'
        ? simConnected
          ? 'LIVE ROS 2 · 20Hz'
          : 'ORCH :9090'
        : connectionState === 'connecting'
          ? 'CONNEXION...'
          : 'HORS LIGNE';

  const cellStateLabel = estopActive
    ? 'VERROU AU'
    : orchestratorState === 'RUNNING'
      ? 'EN COURS'
      : orchestratorState === 'VALIDATING'
        ? 'VALIDATION'
        : orchestratorState === 'FAULT_LOCKED'
          ? 'DÉFAUT'
          : 'NOMINAL';

  const cellStateTone =
    estopActive || orchestratorState === 'FAULT_LOCKED'
      ? 'var(--signal-fault)'
      : orchestratorState === 'RUNNING'
        ? 'var(--accent-control)'
        : orchestratorState === 'VALIDATING'
          ? 'var(--signal-shuttle)'
          : 'var(--signal-ok)';

  const canCommand = sourceMode === 'rosbridge' && connectionState === 'connected';

  const handleTabKeyDown = (event: React.KeyboardEvent<HTMLDivElement>) => {
    const currentIdx = TAB_ITEMS.findIndex((t) => t.id === activeTab);
    if (currentIdx < 0) return;

    let nextIdx = -1;
    if (event.key === 'ArrowRight') {
      nextIdx = (currentIdx + 1) % TAB_ITEMS.length;
    } else if (event.key === 'ArrowLeft') {
      nextIdx = (currentIdx - 1 + TAB_ITEMS.length) % TAB_ITEMS.length;
    } else if (event.key === 'Home') {
      nextIdx = 0;
    } else if (event.key === 'End') {
      nextIdx = TAB_ITEMS.length - 1;
    }

    if (nextIdx >= 0) {
      event.preventDefault();
      const targetBtn = tabRefs.current[nextIdx];
      targetBtn?.focus();
      targetBtn?.scrollIntoView({ block: 'nearest', inline: 'nearest' });
      if (TAB_ITEMS[nextIdx].id !== activeTab) {
        onSelectTab(TAB_ITEMS[nextIdx].id, true);
      }
    }
  };

  return (
    <header className="top-bar">
      <div className="brand-block">
        <span className="brand-code">MFJA·315</span>
        <h1 className="brand-title">Cellule Usine 4.0</h1>
        <span className="brand-sub">LIEN A↔B : PAL TIAGo</span>
      </div>

      <div
        className="top-nav"
        role="tablist"
        aria-label="Vues de supervision Salle 315"
        onKeyDown={handleTabKeyDown}
      >
        {TAB_ITEMS.map((item, idx) => {
          const isSelected = activeTab === item.id;
          return (
            <button
              key={item.id}
              ref={(el) => {
                tabRefs.current[idx] = el;
              }}
              id={item.btnId}
              type="button"
              role="tab"
              data-testid={item.testId}
              className="nav-tab"
              aria-selected={isSelected}
              tabIndex={isSelected ? 0 : -1}
              onClick={(e) => {
                e.currentTarget.scrollIntoView({ block: 'nearest', inline: 'nearest' });
                onSelectTab(item.id, false);
              }}
            >
              <span className="tab-idx" aria-hidden="true">
                {item.code}
              </span>
              <span>{item.label}</span>
            </button>
          );
        })}
      </div>

      <div className="top-telemetry-strip" aria-label="Synthèse d'état cellule">
        <div className="top-readout-cell">
          <span className="top-readout-lbl">ÉTAT</span>
          <span className="top-readout-val" style={{ color: cellStateTone }}>
            <span className="scada-led" aria-hidden="true" />
            {cellStateLabel}
          </span>
        </div>
        <div className="top-readout-cell">
          <span className="top-readout-lbl">LOT</span>
          <span className="top-readout-val">
            {completedCycles}/{Math.max(1, targetCycles)} PCS
          </span>
        </div>
        <div className="top-readout-cell">
          <span className="top-readout-lbl">CADENCE</span>
          <span className="top-readout-val">{(averageCycleTimeS || 0).toFixed(1)} s/pc</span>
        </div>
        <div className="top-readout-cell">
          <span className="top-readout-lbl">HORLOGE</span>
          <span className="top-readout-val">{timestamp}</span>
        </div>
      </div>

      <div className="top-status-cluster">
        <span className={sourceTagClass}>
          <span className="scada-led" aria-hidden="true" />
          <span>{sourceCode}</span>
        </span>

        <button
          type="button"
          data-testid="btn-theme-toggle"
          className="top-ctrl-btn"
          aria-pressed={theme === 'light'}
          onClick={onToggleTheme}
          title="Basculer entre thème Graphite sombre et papier d'ingénierie clair ISA-101"
        >
          <span>{theme === 'dark' ? 'CLAIR ISA-101' : 'GRAPHITE'}</span>
        </button>

        <button
          type="button"
          data-testid="btn-human-toggle"
          className={`top-ctrl-btn ${humanInZone ? 'warning' : ''}`}
          disabled={!canCommand}
          aria-pressed={humanInZone}
          onClick={onToggleHuman}
        >
          <span>OPÉRATEUR : {humanInZone ? 'EN ZONE' : 'HORS ZONE'}</span>
        </button>

        <button
          type="button"
          data-testid="btn-estop-toggle"
          className={`top-ctrl-btn estop ${estopActive ? 'latched' : ''}`}
          disabled={!canCommand}
          aria-pressed={estopActive}
          onClick={onToggleEstop}
        >
          <span>{estopActive ? 'RÉARMER AU' : "ARRÊT D'URGENCE"}</span>
        </button>
      </div>
    </header>
  );
};
