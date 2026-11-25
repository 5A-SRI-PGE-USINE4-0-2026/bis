import React, { useRef } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  Cpu,
  OctagonAlert,
  Radio,
  ShieldCheck,
  UserCheck,
  WifiOff,
  Zap,
  type LucideIcon,
} from 'lucide-react';
import type { ConnectionState, TelemetrySourceMode } from '../types/cell';

export type ActiveTab = 'cell' | 'supervisor' | 'ros';

interface TopBarProps {
  activeTab: ActiveTab;
  onSelectTab: (tab: ActiveTab, fromKeyboard?: boolean) => void;
  sourceMode: TelemetrySourceMode;
  connectionState: ConnectionState;
  simConnected: boolean;
  estopActive: boolean;
  humanInZone: boolean;
  onToggleEstop: () => void;
  onToggleHuman: () => void;
  timestamp: string;
}

const TAB_ITEMS: ReadonlyArray<{
  id: ActiveTab;
  btnId: string;
  testId: string;
  label: string;
  Icon: LucideIcon;
}> = [
  { id: 'cell', btnId: 'tab-btn-cell', testId: 'tab-cell', label: 'Cellule', Icon: Activity },
  {
    id: 'supervisor',
    btnId: 'tab-btn-supervisor',
    testId: 'tab-supervisor',
    label: 'Superviseur & L8',
    Icon: ShieldCheck,
  },
  { id: 'ros', btnId: 'tab-btn-ros', testId: 'tab-ros', label: 'ROS 2', Icon: Cpu },
];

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
  const tabRefs = useRef<Array<HTMLButtonElement | null>>([]);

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
        <h1 className="brand-title">Salle 315 MFJA · Usine 4.0</h1>
        <span className="readonly-tag">
          <Zap size={13} aria-hidden="true" />
          Lien A↔B : PAL TIAGo exclusif
        </span>
      </div>

      <div
        className="top-nav"
        role="tablist"
        aria-label="Vues de supervision Salle 315"
        onKeyDown={handleTabKeyDown}
      >
        {TAB_ITEMS.map((item, idx) => {
          const isSelected = activeTab === item.id;
          const IconComp = item.Icon;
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
              <IconComp size={15} aria-hidden="true" />
              <span>{item.label}</span>
            </button>
          );
        })}
      </div>

      <div className="top-status-cluster">
        <button
          type="button"
          data-testid="btn-human-toggle"
          className={`top-ctrl-btn ${humanInZone ? 'warning' : ''}`}
          disabled={!canCommand}
          aria-pressed={humanInZone}
          onClick={onToggleHuman}
        >
          {humanInZone ? <AlertTriangle size={13} aria-hidden="true" /> : <UserCheck size={13} aria-hidden="true" />}
          <span>Opérateur : {humanInZone ? 'EN ZONE' : 'ABSENT'}</span>
        </button>

        <button
          type="button"
          data-testid="btn-estop-toggle"
          className={`top-ctrl-btn estop ${estopActive ? 'latched' : ''}`}
          disabled={!canCommand}
          aria-pressed={estopActive}
          onClick={onToggleEstop}
        >
          <OctagonAlert size={13} aria-hidden="true" />
          <span>{estopActive ? 'DÉVERROUILLER E-STOP' : "ARRÊT D'URGENCE"}</span>
        </button>

        <span className={sourcePillClass}>
          {sourceMode === 'demo' ? (
            <Radio size={13} aria-hidden="true" />
          ) : connectionState === 'connected' ? (
            <CheckCircle2 size={13} aria-hidden="true" />
          ) : (
            <WifiOff size={13} aria-hidden="true" />
          )}
          <span>{sourceLabel}</span>
        </span>
        <span className="clock-readout mono">{timestamp}</span>
      </div>
    </header>
  );
};
