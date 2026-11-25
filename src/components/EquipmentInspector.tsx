import React from 'react';
import type { CellSnapshot, EquipmentId, EquipmentStatus } from '../types/cell';

interface EquipmentInspectorProps {
  snapshot: CellSnapshot;
  selectedId: EquipmentId;
}

function statusCode(status: EquipmentStatus): string {
  switch (status) {
    case 'active':
      return 'EN COURS';
    case 'ready':
      return 'PRÊT';
    case 'warning':
      return 'ALERTE';
    case 'fault':
      return 'DÉFAUT';
    case 'standby':
      return 'VEILLE';
    case 'out_of_scope':
      return 'HORS CYCLE';
  }
}

function formatJointsCompact(jointsDeg: number[]): string {
  if (!Array.isArray(jointsDeg) || jointsDeg.length === 0) return '0.0° · 0.0° · 0.0°';
  return jointsDeg
    .slice(0, 6)
    .map((v, idx) => `J${idx + 1}:${v >= 0 ? '+' : ''}${v.toFixed(0)}°`)
    .join(' ');
}

export const EquipmentInspector: React.FC<EquipmentInspectorProps> = ({
  snapshot,
  selectedId,
}) => {
  const info = (() => {
    if (selectedId === 'yaskawa_a' || selectedId === 'yaskawa_b') {
      const isA = selectedId === 'yaskawa_a';
      const arm = isA ? snapshot.yaskawaA : snapshot.yaskawaB;
      return {
        code: isA ? 'UNITE ROB-A1' : 'UNITE ROB-B1',
        title: arm.name,
        status: arm.status,
        metrics: [
          {
            label: 'ACTION COURANTE',
            value: arm.actionLabel,
          },
          {
            label: 'AXES ARTICULAIRES (J1..J6)',
            value: formatJointsCompact(arm.jointsDeg),
            mono: true,
          },
          {
            label: 'PRÉHENSEUR',
            value: arm.gripperState === 'holding' ? 'FERMÉ (PIÈCE EN PRISE)' : 'OUVERT',
            mono: true,
          },
          {
            label: 'INTERFACE ROS 2',
            value: arm.commandTopic ? `${arm.commandTopic} · ${arm.rosTopic}` : arm.rosTopic,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'montrac_a' || selectedId === 'montrac_b') {
      const isA = selectedId === 'montrac_a';
      const rail = isA ? snapshot.montracA : snapshot.montracB;
      const shPose = isA ? snapshot.liveSim?.shuttles?.left : snapshot.liveSim?.shuttles?.right;
      const slotLabel =
        rail.station === 'blue'
          ? isA
            ? 'DZI1L · Station Bleue (-10.32, -3.86)'
            : 'DZI1R · Station Bleue (-14.95, -3.86)'
          : rail.station === 'green'
            ? isA
              ? 'DZI3L · KUKA (-10.61, -5.54)'
              : 'DZI3R · Stäubli (-15.24, -5.54)'
            : 'EN TRANSIT SUR BOUCLE';
      const xyStr = shPose ? `X=${shPose.x.toFixed(2)}m Y=${shPose.y.toFixed(2)}m` : `${rail.speedMmS} mm/s`;
      return {
        code: isA ? 'UNITE MTR-A (GAUCHE)' : 'UNITE MTR-B (DROIT)',
        title: `${rail.name} · Navette ${rail.shuttleId}`,
        status: rail.status,
        metrics: [
          { label: 'EMPLACEMENT ACTIF', value: slotLabel, mono: true },
          { label: 'CINÉMATIQUE NAVETTE', value: `${xyStr} · ${rail.speedMmS} mm/s`, mono: true },
          { label: 'BERCEAU PIÈCE', value: rail.partPresent ? 'OCCUPÉ' : 'LIBRE', mono: true },
          {
            label: 'WATCHDOG PLC',
            value: rail.watchdogOk ? `OK (${rail.watchdogAgeMs} ms)` : `DEFAUT (${rail.watchdogAgeMs} ms)`,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'tiago') {
      const t = snapshot.tiago;
      const cmdVel = t.cmdVel ?? snapshot.liveSim?.tiagoCmdVel;
      const torsoM = t.torsoLiftM ?? snapshot.liveSim?.tiagoTorsoLiftM ?? 0.34;
      const wp = snapshot.liveSim?.tiagoWorldPose;
      const poseText = wp
        ? `X=${wp.x.toFixed(2)}m Y=${wp.y.toFixed(2)}m θ=${Math.round((wp.yaw * 180) / Math.PI)}°`
        : `Couloir=${Math.round(t.corridorProgress * 100)}%`;
      const velText = cmdVel
        ? `vx=${cmdVel.linearX.toFixed(2)} m/s · ωz=${cmdVel.angularZ.toFixed(2)} rad/s`
        : 'vx=0.00 m/s · ωz=0.00 rad/s';
      return {
        code: 'UNITE AMR-01 (INTER-BLOCS)',
        title: t.name,
        status: t.status,
        metrics: [
          { label: 'MISSION COURANTE', value: t.actionLabel },
          { label: 'POSE MONDE SALLE 315', value: poseText, mono: true },
          { label: 'COMMANDE BASE (/tiago1/cmd_vel)', value: velText, mono: true },
          {
            label: 'BRAS 7-DOF & COLONNE',
            value: `torso=${torsoM.toFixed(2)}m · pince=${t.carryingPart ? 'PRISE' : 'LIBRE'}`,
            mono: true,
          },
        ],
      };
    }

    if (selectedId === 'camera_a' || selectedId === 'camera_b') {
      const isA = selectedId === 'camera_a';
      const cam = isA ? snapshot.cameraA : snapshot.cameraB;
      return {
        code: isA ? 'CAPTEUR CAM-A1' : 'CAPTEUR CAM-B1 (QC)',
        title: cam.name,
        status: cam.status,
        metrics: [
          { label: 'FRÉQUENCE ACQUISITION', value: `${cam.fps} Hz`, mono: true },
          { label: 'DIAGNOSTIC VISION', value: cam.detectedObjects[0] ?? 'RAS' },
          { label: 'TOPIC ROS 2', value: cam.rosTopic, mono: true },
        ],
      };
    }

    const isKuka = selectedId === 'kuka_a';
    const unit = isKuka ? snapshot.kukaA : snapshot.staubliB;
    const tx2Joints = !isKuka && snapshot.liveSim?.staubliJointsDeg ? formatJointsCompact(snapshot.liveSim.staubliJointsDeg) : null;
    return {
      code: isKuka ? 'UNITE ROB-A2 (SUD)' : 'UNITE ROB-B2 (REPRISE)',
      title: unit.name,
      status: unit.status,
      metrics: [
        { label: 'RÔLE CELLULE', value: unit.note },
        ...(tx2Joints ? [{ label: 'AXES TX2-60L', value: tx2Joints, mono: true }] : []),
        { label: 'TOPIC ROS 2', value: unit.rosTopic, mono: true },
      ],
    };
  })();

  return (
    <div className="inspector-container">
      <section className="inspector-strip" aria-label="Télémétrie équipement sélectionné">
        <div className="inspector-identity">
          <div className="inspector-id-top">
            <span className="inspector-code">{info.code}</span>
            <span className={`scada-tag ${info.status}`}>
              <span className="scada-led" aria-hidden="true" />
              <span>{statusCode(info.status)}</span>
            </span>
          </div>
          <h3 className="inspector-title">{info.title}</h3>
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
