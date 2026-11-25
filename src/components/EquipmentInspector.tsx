import React from 'react';
import { Activity, AlertTriangle, CheckCircle2, PauseCircle, XCircle } from 'lucide-react';
import type { CellSnapshot, EquipmentId, EquipmentStatus } from '../types/cell';

interface EquipmentInspectorProps {
  snapshot: CellSnapshot;
  selectedId: EquipmentId;
}

function statusLabel(status: EquipmentStatus): string {
  switch (status) {
    case 'active':
      return 'Actif';
    case 'ready':
      return 'Prêt';
    case 'warning':
      return 'Attention';
    case 'fault':
      return 'Défaut';
    case 'standby':
      return 'Veille';
    case 'out_of_scope':
      return 'Hors J1';
  }
}

function StatusIcon({ status }: { status: EquipmentStatus }) {
  switch (status) {
    case 'active':
      return <Activity size={13} aria-hidden="true" />;
    case 'ready':
      return <CheckCircle2 size={13} aria-hidden="true" />;
    case 'warning':
      return <AlertTriangle size={13} aria-hidden="true" />;
    case 'fault':
      return <XCircle size={13} aria-hidden="true" />;
    case 'standby':
    case 'out_of_scope':
    default:
      return <PauseCircle size={13} aria-hidden="true" />;
  }
}

export const EquipmentInspector: React.FC<EquipmentInspectorProps> = ({
  snapshot,
  selectedId,
}) => {
  const info = (() => {
    if (selectedId === 'yaskawa_a' || selectedId === 'yaskawa_b') {
      const arm = selectedId === 'yaskawa_a' ? snapshot.yaskawaA : snapshot.yaskawaB;
      return {
        title: arm.name,
        status: arm.status,
        metrics: [
          {
            label: 'Pince',
            value: arm.gripperState === 'holding' ? 'Fermée (pièce)' : 'Ouverte',
          },
          {
            label: 'Action',
            value: arm.actionLabel,
          },
          {
            label: 'Topics ROS 2',
            value: arm.commandTopic ? `${arm.commandTopic} · ${arm.rosTopic}` : arm.rosTopic,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'montrac_a' || selectedId === 'montrac_b') {
      const rail = selectedId === 'montrac_a' ? snapshot.montracA : snapshot.montracB;
      const station =
        rail.station === 'blue'
          ? 'Bleu (slot_1)'
          : rail.station === 'green'
            ? 'Vert (slot_3)'
            : 'Transit';
      return {
        title: `${rail.name} (${rail.shuttleId})`,
        status: rail.status,
        metrics: [
          { label: 'Station', value: `${station}, ${rail.speedMmS} mm/s` },
          { label: 'Pièce', value: rail.partPresent ? 'Présente' : 'Libre' },
          {
            label: 'Chien de garde',
            value: rail.watchdogOk ? `OK (${rail.watchdogAgeMs} ms)` : `Défaut (${rail.watchdogAgeMs} ms)`,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'tiago') {
      const t = snapshot.tiago;
      const cmdVel = t.cmdVel ?? snapshot.liveSim?.tiagoCmdVel;
      const torsoM = t.torsoLiftM ?? snapshot.liveSim?.tiagoTorsoLiftM ?? 0.34;
      const velText = cmdVel
        ? `/tiago1/cmd_vel (${cmdVel.linearX.toFixed(2)} m/s, ${cmdVel.angularZ.toFixed(2)} rad/s)`
        : '/tiago1/cmd_vel (Twist)';
      return {
        title: t.name,
        status: t.status,
        metrics: [
          {
            label: 'Modèle',
            value: t.model ?? 'PAL Robotics TIAGo (7-DOF + Parallel Gripper)',
          },
          { label: 'État', value: t.actionLabel },
          { label: 'Base ROS 2', value: velText, mono: true },
          {
            label: 'Bras 7-DOF',
            value: `/tiago1/joint_trajectory · /tiago1/joint_states (z=${torsoM.toFixed(2)}m)`,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'camera_a' || selectedId === 'camera_b') {
      const cam = selectedId === 'camera_a' ? snapshot.cameraA : snapshot.cameraB;
      return {
        title: cam.name,
        status: cam.status,
        metrics: [
          { label: 'Flux', value: `${cam.fps} ips`, mono: true },
          { label: 'Observation', value: cam.detectedObjects[0] ?? 'Aucune' },
          { label: 'Topic', value: cam.rosTopic, mono: true },
        ],
      };
    }

    const standby = selectedId === 'kuka_a' ? snapshot.kukaA : snapshot.staubliB;
    return {
      title: standby.name,
      status: standby.status,
      metrics: [
        { label: 'Périmètre', value: standby.note },
        { label: 'Topics ROS 2', value: standby.rosTopic, mono: true },
      ],
    };
  })();

  return (
    <div className="inspector-container">
      <section className="inspector-strip" aria-label="Équipement sélectionné">
        <div className="inspector-identity">
          <h3 className="inspector-title">{info.title}</h3>
          <span className={`state-badge ${info.status}`}>
            <StatusIcon status={info.status} />
            <span>{statusLabel(info.status)}</span>
          </span>
        </div>

        <div className="inspector-metrics">
          {info.metrics.map((m) => (
            <div className="metric-cell" key={m.label}>
              <span className="metric-label">{m.label}</span>
              <span className={`metric-value ${m.mono ? 'mono' : ''}`}>{m.value}</span>
            </div>
          ))}
        </div>
      </section>
    </div>
  );
};
