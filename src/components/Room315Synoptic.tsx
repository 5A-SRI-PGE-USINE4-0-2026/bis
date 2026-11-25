import React, { useState } from 'react';
import type {
  CellSnapshot,
  EquipmentId,
  EquipmentStatus,
  ShuttleWorldPose,
} from '../types/cell';

interface Room315SynopticProps {
  snapshot: CellSnapshot;
  selectedId: EquipmentId;
  onSelectEquipment: (id: EquipmentId) => void;
}

interface SimWorkpieceItem {
  part_id?: string;
  stage?: string;
  holder?: string;
  quality_status?: string;
  simulated_defect?: boolean;
  pose?: { x?: number; y?: number; z?: number; yaw?: number };
}

/**
 * Exact 1:1 isotropic metric projection matching the 3D Gazebo Harmonic camera perspective
 * (camera in North looking South -Y):
 *   - East (wx = -7.45 m)  -> LEFT   (sx = 52 px)
 *   - West (wx = -17.98 m) -> RIGHT  (sx = 841.8 px)
 *   - South back windows wall (wy = -6.75 m) -> TOP    (sy = 26 px)
 *   - North foreground corridor (wy = +0.15 m) -> BOTTOM (sy = 543.5 px)
 */
const WORLD_X_EAST = -7.45;
const WORLD_Y_SOUTH = -6.75;
const PX_PER_M = 75.0;
const OFFSET_X = 52.0;
const OFFSET_Y = 26.0;

export function worldToSvg(wx: number, wy: number): { x: number; y: number } {
  return {
    x: OFFSET_X + (WORLD_X_EAST - wx) * PX_PER_M,
    y: OFFSET_Y + (wy - WORLD_Y_SOUTH) * PX_PER_M,
  };
}

export function worldYawToSvgDeg(yawRad: number): number {
  return (Math.atan2(Math.sin(yawRad), -Math.cos(yawRad)) * 180) / Math.PI;
}

function worldPolyline(coords: Array<[number, number]>): string {
  return coords
    .map(([wx, wy], idx) => {
      const p = worldToSvg(wx, wy);
      return `${idx === 0 ? 'M' : 'L'} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`;
    })
    .join(' ');
}

function statusStroke(status: EquipmentStatus): string {
  switch (status) {
    case 'active':
      return '#5CA2F5';
    case 'ready':
      return '#42C98A';
    case 'warning':
      return '#F2BE38';
    case 'fault':
      return '#F26B6B';
    case 'standby':
    case 'out_of_scope':
    default:
      return '#7E92A8';
  }
}

function statusShortGlyph(status: EquipmentStatus): string {
  switch (status) {
    case 'active':
      return '▶';
    case 'ready':
      return '✓';
    case 'warning':
      return '▲';
    case 'fault':
      return '✕';
    case 'standby':
    case 'out_of_scope':
    default:
      return '•';
  }
}

/** Exact 6-segment 2.425m carter_gauche walls (Bloc A) — open inward toward central bay */
const CARTER_GAUCHE_WORLD: Array<[number, number]> = [
  [-11.71, -6.455],
  [-9.96, -6.455],
  [-9.96, -5.901],
  [-9.341, -5.901],
  [-9.341, -3.555],
  [-9.875, -3.555],
  [-9.875, -2.355],
  [-11.097, -2.355],
];

/** Exact 6-segment 2.425m carter_droit walls (Bloc B) — open inward toward central bay */
const CARTER_DROIT_WORLD: Array<[number, number]> = [
  [-13.783, -6.452],
  [-15.533, -6.452],
  [-15.533, -5.896],
  [-16.15, -5.896],
  [-16.15, -3.551],
  [-15.613, -3.551],
  [-15.613, -2.352],
  [-14.39, -2.352],
];

function fallbackShuttleWorld(side: 'left' | 'right', progress: number, name: string): ShuttleWorldPose {
  const isLeft = side === 'left';
  const cx = isLeft ? -10.465 : -15.095;
  const cy = -4.7;
  const rx = 0.42;
  const straightHalf = 0.52;
  const p = ((progress % 1) + 1) % 1;
  let wx = cx;
  let wy = -3.86;
  let yaw = -Math.PI / 2;

  if (p <= 0.3) {
    const t = p / 0.3;
    wx = cx + rx * 0.35 - t * (rx * 0.7);
    wy = -3.86 - t * 1.68;
    yaw = -Math.PI / 2;
  } else if (p <= 0.5) {
    const t = (p - 0.3) / 0.2;
    const ang = Math.PI - t * Math.PI;
    wx = cx + Math.cos(ang) * rx;
    wy = cy - straightHalf - Math.sin(ang) * 0.32;
    yaw = ang - Math.PI / 2;
  } else if (p <= 0.8) {
    const t = (p - 0.5) / 0.3;
    wx = cx + rx * 0.85;
    wy = -5.54 + t * 1.68;
    yaw = Math.PI / 2;
  } else {
    const t = (p - 0.8) / 0.2;
    const ang = t * Math.PI;
    wx = cx + Math.cos(ang) * rx;
    wy = cy + straightHalf + Math.sin(ang) * 0.32;
    yaw = ang + Math.PI / 2;
  }
  return { name, x: wx, y: wy, z: 0.8393, yaw, speed: 0 };
}

function fallbackTiagoWorld(progress: number): { x: number; y: number; yaw: number } {
  const p = Math.max(0, Math.min(1, progress));
  if (p <= 0.06) return { x: -9.0, y: -1.6, yaw: Math.PI / 2 };
  if (p < 0.16) {
    const t = (p - 0.06) / 0.1;
    return { x: -9.0 + t * (-12.8 - -9.0), y: -1.55, yaw: Math.PI };
  }
  if (p < 0.25) {
    const t = (p - 0.16) / 0.09;
    return { x: -12.8 + t * (-11.66 - -12.8), y: -1.55 + t * (-2.98 - -1.55), yaw: 0 };
  }
  if (p <= 0.5) {
    const t = (p - 0.25) / 0.25;
    return {
      x: -11.66 + t * (-12.8 - -11.66),
      y: -2.98 + t * (-3.05 - -2.98),
      yaw: t < 0.12 ? 0 : Math.PI,
    };
  }
  if (p <= 0.75) {
    const t = (p - 0.5) / 0.25;
    return {
      x: -12.8 + t * (-13.96 - -12.8),
      y: -3.05 + t * (-3.18 - -3.05),
      yaw: Math.PI,
    };
  }
  if (p < 0.85) {
    const t = (p - 0.75) / 0.1;
    return { x: -13.96 + t * (-12.8 - -13.96), y: -3.18 + t * (-1.55 - -3.18), yaw: Math.PI / 2 };
  }
  if (p < 0.94) {
    const t = (p - 0.85) / 0.09;
    return { x: -12.8 + t * (-16.48 - -12.8), y: -1.58, yaw: Math.PI };
  }
  return { x: -16.48, y: -1.6, yaw: Math.PI / 2 };
}

function computeArmTcpWorld(
  baseX: number,
  baseY: number,
  zone: 'A' | 'B',
  arm: CellSnapshot['yaskawaA'],
  activeWp?: SimWorkpieceItem
): { tcpX: number; tcpY: number; elbowX: number; elbowY: number } {
  if (arm.carryingPart && activeWp?.pose && typeof activeWp.pose.x === 'number' && typeof activeWp.pose.y === 'number') {
    const dx = activeWp.pose.x - baseX;
    const dy = activeWp.pose.y - baseY;
    if (Math.hypot(dx, dy) <= 1.25) {
      const tcpX = activeWp.pose.x;
      const tcpY = activeWp.pose.y;
      return {
        tcpX,
        tcpY,
        elbowX: (baseX + tcpX) * 0.5 + (zone === 'A' ? -0.12 : 0.12),
        elbowY: (baseY + tcpY) * 0.5 - 0.1,
      };
    }
  }

  let anchorX = baseX;
  let anchorY = baseY - 0.34;
  switch (arm.poseTarget) {
    case 'table':
      anchorX = zone === 'A' ? -10.12 : -15.48;
      anchorY = -3.0;
      break;
    case 'station_blue':
      anchorX = zone === 'A' ? -10.32 : -14.95;
      anchorY = -3.86;
      break;
    case 'station_green':
      anchorX = zone === 'A' ? -10.52 : -15.12;
      anchorY = -4.38;
      break;
    case 'tiago_handover':
      anchorX = zone === 'A' ? -11.08 : -14.54;
      anchorY = zone === 'A' ? -2.98 : -3.18;
      break;
    case 'home':
    default: {
      const [j1, j2, j3] = arm.jointsDeg;
      const isMoved = Math.abs(j1) > 2 || Math.abs(j2 - -22) > 4 || Math.abs(j3 - 68) > 4;
      if (isMoved) {
        const j1Rad = (j1 * Math.PI) / 180 + (zone === 'A' ? Math.PI : 0);
        const reach = Math.max(0.28, Math.min(0.76, 0.42 + 0.24 * Math.sin(((j2 + j3 * 0.45) * Math.PI) / 180)));
        anchorX = baseX + Math.cos(j1Rad) * reach;
        anchorY = baseY + Math.sin(j1Rad) * reach;
      } else {
        anchorX = baseX + (zone === 'A' ? -0.24 : 0.24);
        anchorY = baseY - 0.26;
      }
      break;
    }
  }

  return {
    tcpX: anchorX,
    tcpY: anchorY,
    elbowX: (baseX + anchorX) * 0.5 + (zone === 'A' ? -0.11 : 0.11),
    elbowY: (baseY + anchorY) * 0.5 - 0.12,
  };
}

/** Accessible keyboard activation for custom SVG <g role="button"> elements (Enter on keydown, Space on keyup) */
function handleSvgKeyDown(event: React.KeyboardEvent, id: EquipmentId, onSelect: (id: EquipmentId) => void) {
  if (event.key === 'Enter') {
    event.preventDefault();
    onSelect(id);
  } else if (event.key === ' ') {
    event.preventDefault();
  }
}

function handleSvgKeyUp(event: React.KeyboardEvent, id: EquipmentId, onSelect: (id: EquipmentId) => void) {
  if (event.key === ' ') {
    event.preventDefault();
    onSelect(id);
  }
}

function workpieceVisualStyle(wp: SimWorkpieceItem): {
  fill: string;
  stroke: string;
  kind: 'raw' | 'op1' | 'ok' | 'nok';
} {
  const q = String(wp.quality_status ?? '').toUpperCase();
  const stage = String(wp.stage ?? '').toUpperCase();
  if (
    Boolean(wp.simulated_defect && !q.includes('CONFORMING')) ||
    q.includes('NON_CONFORM') ||
    q.includes('NOK') ||
    q.includes('DEFECT') ||
    q.includes('SCRAP')
  ) {
    return { fill: '#E55353', stroke: '#FFD6D6', kind: 'nok' };
  }
  if (q === 'CONFORMING' || q === 'OK' || stage.includes('EXPED') || stage.includes('SHIPPED') || stage.includes('REWORKED')) {
    return { fill: '#38B87C', stroke: '#D1FAE5', kind: 'ok' };
  }
  if (stage.includes('OP1') || stage.includes('TRANSIT') || stage.includes('MONTRAC') || stage.includes('POSTE_B')) {
    return { fill: '#22B8CF', stroke: '#CFFAFE', kind: 'op1' };
  }
  return { fill: '#4E93E6', stroke: '#DBEAFE', kind: 'raw' };
}

export const Room315Synoptic: React.FC<Room315SynopticProps> = ({
  snapshot,
  selectedId,
  onSelectEquipment,
}) => {
  const [hoveredId, setHoveredId] = useState<EquipmentId | null>(null);

  const activeWp = snapshot.liveSim?.activeWorkpiece as SimWorkpieceItem | undefined;
  const rawWorkpieces = (snapshot.liveSim?.workpieces ?? []) as SimWorkpieceItem[];
  const allWorkpieces: SimWorkpieceItem[] =
    rawWorkpieces.length > 0
      ? rawWorkpieces
      : activeWp && activeWp.pose
        ? [activeWp]
        : [];

  const shuttleLeft =
    snapshot.liveSim?.shuttles?.left ??
    fallbackShuttleWorld('left', snapshot.montracA.loopProgress, snapshot.montracA.shuttleId);
  const shuttleRight =
    snapshot.liveSim?.shuttles?.right ??
    fallbackShuttleWorld('right', snapshot.montracB.loopProgress, snapshot.montracB.shuttleId);

  const tiagoWorld = (() => {
    const wp = snapshot.liveSim?.tiagoWorldPose;
    if (wp && typeof wp.x === 'number' && typeof wp.y === 'number') {
      return {
        x: wp.x,
        y: wp.y,
        yaw: typeof wp.yaw === 'number' ? wp.yaw : snapshot.tiago.headingRad ?? -Math.PI / 2,
      };
    }
    return fallbackTiagoWorld(snapshot.tiago.corridorProgress);
  })();

  const tiagoSvg = worldToSvg(tiagoWorld.x, tiagoWorld.y);
  const tiagoHeadingDeg = worldYawToSvgDeg(tiagoWorld.yaw);
  const tiagoArmExtended =
    snapshot.tiago.carryingPart ||
    (tiagoWorld.y <= -2.7 && (Math.abs(tiagoWorld.x - -11.66) < 0.35 || Math.abs(tiagoWorld.x - -13.96) < 0.35)) ||
    (tiagoWorld.y >= -1.72 && (Math.abs(tiagoWorld.x - -9.0) < 0.35 || tiagoWorld.x <= -16.2));

  const humanInZone = Boolean(snapshot.liveSim?.humanInCollabZone);
  const speedScale = snapshot.liveSim?.tiagoSpeedScale ?? 1.0;
  const rawHuman = snapshot.liveSim?.humanWorldPose ?? { x: -12.8, y: 2.0, z: 0, yaw: -Math.PI / 2 };
  const humanClampedY = Math.min(-0.3, Math.max(-6.4, rawHuman.y));
  const humanSvg = worldToSvg(rawHuman.x, humanClampedY);

  const armA = computeArmTcpWorld(-10.44, -3.0, 'A', snapshot.yaskawaA, activeWp);
  const armB = computeArmTcpWorld(-15.16, -3.0, 'B', snapshot.yaskawaB, activeWp);

  const staubliJoints = snapshot.liveSim?.staubliJointsDeg ?? [0, 0, 0, 0, 0, 0];
  const wpHolder = String(activeWp?.holder ?? '').toLowerCase();
  const staubliActive =
    snapshot.staubliB.status === 'active' ||
    wpHolder.includes('staubli') ||
    Math.abs(staubliJoints[0]) > 2;
  const staubliBase = worldToSvg(-15.16, -6.0);
  const staubliTcp = worldToSvg(
    staubliActive ? -14.88 : -15.16 + 0.25 * Math.cos(((staubliJoints[0] || 20) * Math.PI) / 180),
    staubliActive ? -5.86 : -5.68
  );

  const inspectTarget = hoveredId ?? selectedId;
  const coordLookup: Record<EquipmentId, { label: string; x: number; y: number; yawDeg?: number }> = {
    tiago: {
      label: 'PAL TIAGo',
      x: tiagoWorld.x,
      y: tiagoWorld.y,
      yawDeg: Math.round((tiagoWorld.yaw * 180) / Math.PI),
    },
    yaskawa_a: { label: 'Yaskawa HC10DT (Poste A)', x: -10.44, y: -3.0 },
    yaskawa_b: { label: 'Yaskawa HC10 (Poste B)', x: -15.16, y: -3.0 },
    montrac_a: { label: `Montrac A (${shuttleLeft.name})`, x: shuttleLeft.x, y: shuttleLeft.y },
    montrac_b: { label: `Montrac B (${shuttleRight.name})`, x: shuttleRight.x, y: shuttleRight.y },
    kuka_a: { label: 'KUKA KR6 R900', x: -10.64, y: -6.0 },
    staubli_b: { label: 'Stäubli TX2-60L', x: -15.16, y: -6.0 },
    camera_a: { label: 'ZED 2 Poste A', x: -9.42, y: -3.0 },
    camera_b: { label: 'ZED 2 Poste B (QC)', x: -16.08, y: -3.0 },
  };
  const activeCoord = coordLookup[inspectTarget];

  const interactiveProps = (id: EquipmentId, label: string) => ({
    role: 'button' as const,
    tabIndex: 0,
    'aria-label': label,
    className: `synoptic-target ${selectedId === id ? 'is-selected' : ''}`,
    onClick: () => onSelectEquipment(id),
    onKeyDown: (e: React.KeyboardEvent) => handleSvgKeyDown(e, id, onSelectEquipment),
    onKeyUp: (e: React.KeyboardEvent) => handleSvgKeyUp(e, id, onSelectEquipment),
    onPointerEnter: () => setHoveredId(id),
    onPointerLeave: () => setHoveredId((prev) => (prev === id ? null : prev)),
    style: { cursor: 'pointer' },
  });

  const renderVerticalMontrac = (
    side: 'left' | 'right',
    id: 'montrac_a' | 'montrac_b',
    rail: CellSnapshot['montracA'],
    shuttlePose: ShuttleWorldPose
  ) => {
    const isLeft = side === 'left';
    const loopCenter = worldToSvg(isLeft ? -10.465 : -15.095, -4.7);
    const slot1 = worldToSvg(isLeft ? -10.32 : -14.95, -3.86);
    const slot3 = worldToSvg(isLeft ? -10.61 : -15.24, -5.54);
    const shSvg = worldToSvg(shuttlePose.x, shuttlePose.y);
    const shRot = worldYawToSvgDeg(shuttlePose.yaw);
    const isSelected = selectedId === id;
    const stroke = statusStroke(rail.status);
    const loopW = 72;
    const loopH = 158;

    return (
      <g {...interactiveProps(id, `${rail.name} (${shuttlePose.name})`)}>
        {isSelected && (
          <rect
            x={loopCenter.x - loopW / 2 - 14}
            y={loopCenter.y - loopH / 2 - 12}
            width={loopW + 28}
            height={loopH + 24}
            rx={10}
            fill="rgba(92, 162, 245, 0.1)"
            stroke="#5CA2F5"
            strokeWidth={1.8}
            strokeDasharray="5 3"
          />
        )}

        {/* Boucle stade verticale Nord-Sud (1:1 avec Gazebo) */}
        <rect
          x={loopCenter.x - loopW / 2}
          y={loopCenter.y - loopH / 2}
          width={loopW}
          height={loopH}
          rx={loopW / 2}
          fill="none"
          stroke="#253548"
          strokeWidth={13}
        />
        <rect
          x={loopCenter.x - loopW / 2}
          y={loopCenter.y - loopH / 2}
          width={loopW}
          height={loopH}
          rx={loopW / 2}
          fill="none"
          stroke={rail.status === 'fault' ? '#F26B6B' : '#738CA6'}
          strokeWidth={2.6}
          strokeDasharray="6 4"
        />
        {/* Traverse médiane */}
        <line
          x1={loopCenter.x}
          y1={loopCenter.y - loopH / 2 + 24}
          x2={loopCenter.x}
          y2={loopCenter.y + loopH / 2 - 24}
          stroke="#354A63"
          strokeWidth={4}
        />

        {/* Stations slot_3 (Sud, vers KUKA/Stäubli) et slot_1 (Nord, vers Yaskawa) */}
        <circle cx={slot3.x} cy={slot3.y} r={5.5} fill="#EBB52A" stroke="#0E141B" strokeWidth={1.3} />
        <text
          x={slot3.x + (isLeft ? -10 : 10)}
          y={slot3.y + 3}
          textAnchor={isLeft ? 'end' : 'start'}
          fontSize={8.5}
          fontFamily="var(--font-mono)"
          fill="#CBD5E1"
        >
          {isLeft ? 'L:slot_3' : 'R:slot_3'}
        </text>

        <circle cx={slot1.x} cy={slot1.y} r={5.5} fill="#4E93E6" stroke="#0E141B" strokeWidth={1.3} />
        <text
          x={slot1.x + (isLeft ? 10 : -10)}
          y={slot1.y + 3}
          textAnchor={isLeft ? 'start' : 'end'}
          fontSize={8.5}
          fontFamily="var(--font-mono)"
          fill="#93C5FD"
        >
          {isLeft ? 'L:slot_1' : 'R:slot_1'}
        </text>

        {/* Navette Montrac avec berceau 4 parois (carrier pocket) */}
        <g transform={`translate(${shSvg.x.toFixed(1)}, ${shSvg.y.toFixed(1)}) rotate(${shRot.toFixed(1)})`}>
          <rect
            x={-13}
            y={-9.5}
            width={26}
            height={19}
            rx={3.5}
            fill={rail.status === 'fault' ? '#E55353' : '#EBB52A'}
            stroke="#0B1016"
            strokeWidth={1.5}
          />
          {/* Berceau 4 parois anti-glissement */}
          <rect
            x={-7.5}
            y={-6.5}
            width={15}
            height={13}
            rx={1.5}
            fill="#141E2B"
            stroke="#FEF08A"
            strokeWidth={1.3}
          />
        </g>
        <text
          x={shSvg.x}
          y={shSvg.y - 13}
          textAnchor="middle"
          fontSize={9.5}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill="#F8FAFC"
        >
          {shuttlePose.name}
        </text>

        <text
          x={loopCenter.x}
          y={loopCenter.y + 3}
          textAnchor="middle"
          fontSize={8.8}
          fontWeight={600}
          fill={rail.watchdogOk ? '#B8C7D8' : stroke}
        >
          {statusShortGlyph(rail.status)} Montrac {isLeft ? 'A' : 'B'}
        </text>
      </g>
    );
  };

  const renderYaskawaCell = (
    zone: 'A' | 'B',
    arm: CellSnapshot['yaskawaA'],
    kin: { tcpX: number; tcpY: number; elbowX: number; elbowY: number }
  ) => {
    const isA = zone === 'A';
    const baseW = isA ? { x: -10.44, y: -3.0 } : { x: -15.16, y: -3.0 };
    const handoffW = isA ? { x: -11.08, y: -2.98 } : { x: -14.54, y: -3.18 };
    const fixtureW = isA ? { x: -10.12, y: -3.0 } : { x: -15.48, y: -3.0 };
    const tableNW = worldToSvg(isA ? -9.88 : -14.36, -3.58);
    const tableSE = worldToSvg(isA ? -11.28 : -15.72, -2.46);
    const tblX = Math.min(tableNW.x, tableSE.x);
    const tblY = Math.min(tableNW.y, tableSE.y);
    const tblW = Math.abs(tableSE.x - tableNW.x);
    const tblH = Math.abs(tableSE.y - tableNW.y);

    const baseSvg = worldToSvg(baseW.x, baseW.y);
    const elbowSvg = worldToSvg(kin.elbowX, kin.elbowY);
    const tcpSvg = worldToSvg(kin.tcpX, kin.tcpY);
    const handoffSvg = worldToSvg(handoffW.x, handoffW.y);
    const fixtureSvg = worldToSvg(fixtureW.x, fixtureW.y);
    const isSelected = selectedId === arm.id;
    const stroke = statusStroke(arm.status);

    return (
      <g {...interactiveProps(arm.id, arm.name)}>
        {/* Table Yaskawa (incluant l'aile intérieure vers la baie centrale ouverte) */}
        <rect
          x={tblX}
          y={tblY}
          width={tblW}
          height={tblH}
          rx={4}
          fill="#172332"
          stroke={isSelected ? '#5CA2F5' : '#3B5068'}
          strokeWidth={isSelected ? 2.2 : 1.3}
        />

        {/* Empreinte table Op1 / Op2 */}
        <rect
          x={fixtureSvg.x - 11}
          y={fixtureSvg.y - 9}
          width={22}
          height={18}
          rx={2}
          fill="#101823"
          stroke="#526982"
          strokeDasharray="3 2"
        />

        {/* Zone d'échange TIAGo sur l'aile ouverte côté baie centrale */}
        <circle
          cx={handoffSvg.x}
          cy={handoffSvg.y}
          r={9}
          fill="rgba(66, 201, 138, 0.16)"
          stroke="#42C98A"
          strokeWidth={1.6}
          strokeDasharray="3 2"
        />
        <text
          x={handoffSvg.x}
          y={handoffSvg.y - 22}
          textAnchor="middle"
          fontSize={8}
          fontFamily="var(--font-mono)"
          fill="#86EFAC"
        >
          {isA ? 'poste_a_out' : 'poste_b_in'}
        </text>

        {/* Socle & bras articulé 6-DOF Yaskawa */}
        <circle cx={baseSvg.x} cy={baseSvg.y} r={14} fill="#213145" stroke={stroke} strokeWidth={2.4} />
        <circle cx={baseSvg.x} cy={baseSvg.y} r={5.5} fill="#5CA2F5" />

        <line
          x1={baseSvg.x}
          y1={baseSvg.y}
          x2={elbowSvg.x}
          y2={elbowSvg.y}
          stroke="#E2E8F0"
          strokeWidth={7}
          strokeLinecap="round"
        />
        <line
          x1={baseSvg.x}
          y1={baseSvg.y}
          x2={elbowSvg.x}
          y2={elbowSvg.y}
          stroke="#4E93E6"
          strokeWidth={2.2}
          strokeLinecap="round"
        />
        <line
          x1={elbowSvg.x}
          y1={elbowSvg.y}
          x2={tcpSvg.x}
          y2={tcpSvg.y}
          stroke="#E2E8F0"
          strokeWidth={5.5}
          strokeLinecap="round"
        />
        <line
          x1={elbowSvg.x}
          y1={elbowSvg.y}
          x2={tcpSvg.x}
          y2={tcpSvg.y}
          stroke="#4E93E6"
          strokeWidth={1.8}
          strokeLinecap="round"
        />
        <circle cx={elbowSvg.x} cy={elbowSvg.y} r={4.5} fill="#5CA2F5" stroke="#0E141B" strokeWidth={1.3} />
        <circle
          cx={tcpSvg.x}
          cy={tcpSvg.y}
          r={5}
          fill={arm.gripperState === 'holding' ? '#42C98A' : '#B8C7D8'}
          stroke="#0E141B"
          strokeWidth={1.2}
        />

        <text
          x={baseSvg.x}
          y={tblY + tblH - 6}
          textAnchor="middle"
          fontSize={10}
          fontWeight={700}
          fill={isSelected ? '#7CC0FF' : '#EEF3F9'}
        >
          {statusShortGlyph(arm.status)} {isA ? 'Poste A · HC10DT' : 'Poste B · HC10'}
        </text>
      </g>
    );
  };

  const eastWallX = worldToSvg(-7.46, -3.5).x;
  const westWallX = worldToSvg(-17.98, -3.5).x;
  const southWallY = worldToSvg(-12.8, -6.65).y;
  const northFloorY = worldToSvg(-12.8, 0.05).y;

  const kukaPos = worldToSvg(-10.64, -6.0);
  const staubliFixturePos = worldToSvg(-14.85, -5.9);
  const camAPos = worldToSvg(-9.42, -3.0);
  const camBPos = worldToSvg(-16.08, -3.0);
  const stockCenter = worldToSvg(-9.0, -0.8);
  const expedCenter = worldToSvg(-16.6, -0.8);
  const bayNW = worldToSvg(-11.1, -3.65);
  const baySE = worldToSvg(-14.39, -2.35);
  const collabNW = worldToSvg(-9.75, -2.18);
  const collabSE = worldToSvg(-15.85, -0.52);

  const routeSpine = worldPolyline([
    [-9.0, -1.6],
    [-10.45, -1.55],
    [-12.8, -1.55],
    [-15.05, -1.55],
    [-16.6, -1.6],
  ]);
  const routeBayEntry = worldPolyline([
    [-12.8, -1.55],
    [-12.8, -3.05],
  ]);
  const routeBayDocks = worldPolyline([
    [-11.08, -2.98],
    [-11.66, -2.98],
    [-12.8, -3.05],
    [-13.96, -3.18],
    [-14.54, -3.18],
  ]);
  const bayCenterSvg = worldToSvg(-12.8, -3.05);
  const dockASvg = worldToSvg(-11.66, -2.98);
  const dockBSvg = worldToSvg(-13.96, -3.18);

  const xTicks = [-8, -9, -10, -11, -12, -13, -14, -15, -16, -17];
  const yTicks = [-6, -5, -4, -3, -2, -1];

  return (
    <svg
      className="synoptic-svg"
      viewBox="0 0 900 572"
      role="img"
      aria-labelledby="room315-svg-title room315-svg-desc"
    >
      <title id="room315-svg-title">
        Plan métrique 1:1 de la Salle 315 MFJA aligné sur la vue 3D Gazebo Harmonic
      </title>
      <desc id="room315-svg-desc">
        Arrière-plan Sud en haut avec KUKA KR6 à gauche et Stäubli TX2 à droite, boucles verticales Montrac A et B au
        centre-haut, postes Yaskawa HC10DT et HC10 protégés par carter_gauche et carter_droit ouverts sur la baie
        centrale de 3,29 mètres sans convoyeur inter-blocs, et couloir logistique Nord au premier plan en bas avec Stock
        à gauche, zone collaborative ISO 15066 au centre et Expédition à droite.
      </desc>

      <defs>
        <pattern id="room315-grid-1m" width={PX_PER_M} height={PX_PER_M} patternUnits="userSpaceOnUse" x={OFFSET_X} y={OFFSET_Y}>
          <path d={`M ${PX_PER_M} 0 L 0 0 0 ${PX_PER_M}`} fill="none" stroke="#1A2636" strokeWidth="0.9" />
        </pattern>
      </defs>

      {/* Fond global */}
      <rect x={4} y={4} width={892} height={564} rx={6} fill="#0D141E" stroke="#28384C" strokeWidth={1.2} />

      {/* Empreinte métrique exacte de la Salle 315 */}
      <rect
        x={eastWallX}
        y={southWallY}
        width={westWallX - eastWallX}
        height={northFloorY - southWallY}
        rx={4}
        fill="#111A26"
      />
      <rect
        x={eastWallX}
        y={southWallY}
        width={westWallX - eastWallX}
        height={northFloorY - southWallY}
        rx={4}
        fill="url(#room315-grid-1m)"
        stroke={snapshot.safety.status === 'estop_triggered' ? '#F26B6B' : '#354960'}
        strokeWidth={snapshot.safety.status === 'estop_triggered' ? 2.2 : 1.6}
      />

      {/* Mur Sud vitré (arrière-plan de la caméra 3D Gazebo) */}
      {[140, 290, 445, 600, 735].map((wxPx) => (
        <rect
          key={wxPx}
          x={wxPx}
          y={southWallY - 3}
          width={76}
          height={5}
          rx={1.5}
          fill="#38BDF8"
          opacity={0.35}
        />
      ))}
      <text x={453} y={20} textAnchor="middle" fontSize={9} fontFamily="var(--font-mono)" fill="#93A6BB">
        MUR SUD VITRÉ (Y = -6.65 m) · VUE CAMÉRA GAZEBO 3D (EST À GAUCHE → OUEST À DROITE)
      </text>

      {/* Repères métriques 1 m (axes X et Y) */}
      {xTicks.map((xm) => {
        const p = worldToSvg(xm, -6.65);
        return (
          <text
            key={xm}
            x={p.x}
            y={northFloorY + 12}
            textAnchor="middle"
            fontSize={8}
            fontFamily="var(--font-mono)"
            fill="#7E92A8"
          >
            {xm}m
          </text>
        );
      })}
      {yTicks.map((ym) => {
        const p = worldToSvg(-7.46, ym);
        return (
          <text
            key={ym}
            x={eastWallX - 8}
            y={p.y + 3}
            textAnchor="end"
            fontSize={8}
            fontFamily="var(--font-mono)"
            fill="#7E92A8"
          >
            {ym}m
          </text>
        );
      })}

      {/* Zone centrale ouverte 3.29 m entre Bloc A et Bloc B (aucun convoyeur A <-> B) */}
      <rect
        x={bayNW.x}
        y={bayNW.y}
        width={baySE.x - bayNW.x}
        height={baySE.y - bayNW.y}
        rx={4}
        fill="rgba(66, 201, 138, 0.06)"
        stroke="rgba(66, 201, 138, 0.35)"
        strokeDasharray="5 4"
      />
      <text x={453} y={182} textAnchor="middle" fontSize={9.5} fontWeight={700} fontFamily="var(--font-mono)" fill="#93A6BB">
        RAILS LOCAUX SÉPARÉS
      </text>
      <text x={453} y={196} textAnchor="middle" fontSize={9} fontFamily="var(--font-mono)" fill="#93A6BB">
        AUCUN CONVOYEUR A ↔ B
      </text>
      <text x={453} y={266} textAnchor="middle" fontSize={9} fontWeight={700} fontFamily="var(--font-mono)" fill="#42C98A">
        BAIE CENTRALE OUVERTE (3.29 m)
      </text>

      {/* Couloir logistique Nord au premier plan + Zone Collaborative ISO/TS 15066 */}
      <rect
        x={collabNW.x}
        y={collabNW.y}
        width={collabSE.x - collabNW.x}
        height={collabSE.y - collabNW.y}
        rx={5}
        fill={humanInZone ? 'rgba(242, 190, 56, 0.13)' : 'rgba(242, 190, 56, 0.05)'}
        stroke={humanInZone ? '#F2BE38' : 'rgba(242, 190, 56, 0.42)'}
        strokeWidth={humanInZone ? 1.8 : 1.2}
        strokeDasharray="7 4"
      />
      <text
        x={453}
        y={collabSE.y - 8}
        textAnchor="middle"
        fontSize={9}
        fontWeight={700}
        fontFamily="var(--font-mono)"
        fill="#F2BE38"
      >
        COULOIR NORD &amp; ZONE COLLABORATIVE ISO/TS 15066 (NAVIGATION PAL TIAGo /tiago1/cmd_vel)
      </text>

      {/* Carters de sécurité 6 segments 2.425m : carter_gauche (Bloc A) & carter_droit (Bloc B) */}
      <g aria-label="Carters de protection 2.425m ouverts sur la baie centrale">
        <path
          d={worldPolyline(CARTER_GAUCHE_WORLD)}
          fill="rgba(30, 42, 58, 0.26)"
          stroke="#7E92A8"
          strokeWidth={4.2}
          strokeLinejoin="round"
          strokeLinecap="square"
        />
        <path
          d={worldPolyline(CARTER_GAUCHE_WORLD)}
          fill="none"
          stroke="#F2BE38"
          strokeWidth={1.3}
          strokeDasharray="7 5"
        />
        <text x={183} y={168} textAnchor="end" fontSize={8.5} fontWeight={700} fontFamily="var(--font-mono)" fill="#CBD5E1">
          BLOC A · carter_gauche
        </text>
        <text x={183} y={180} textAnchor="end" fontSize={8} fontFamily="var(--font-mono)" fill="#93A6BB">
          (parois 2.42m)
        </text>

        <path
          d={worldPolyline(CARTER_DROIT_WORLD)}
          fill="rgba(30, 42, 58, 0.26)"
          stroke="#7E92A8"
          strokeWidth={4.2}
          strokeLinejoin="round"
          strokeLinecap="square"
        />
        <path
          d={worldPolyline(CARTER_DROIT_WORLD)}
          fill="none"
          stroke="#F2BE38"
          strokeWidth={1.3}
          strokeDasharray="7 5"
        />
        <text x={715} y={168} textAnchor="start" fontSize={8.5} fontWeight={700} fontFamily="var(--font-mono)" fill="#CBD5E1">
          BLOC B · carter_droit
        </text>
        <text x={715} y={180} textAnchor="start" fontSize={8} fontFamily="var(--font-mono)" fill="#93A6BB">
          (parois 2.42m)
        </text>
      </g>

      {/* TOP-LEFT : KUKA KR6 R900 (-10.64, -6.00) */}
      <g {...interactiveProps('kuka_a', 'KUKA KR6 R900 (Bloc A Sud)')}>
        <rect
          x={kukaPos.x - 40}
          y={kukaPos.y - 16}
          width={80}
          height={34}
          rx={4}
          fill="#182230"
          stroke={selectedId === 'kuka_a' ? '#5CA2F5' : '#3C5068'}
          strokeWidth={selectedId === 'kuka_a' ? 2 : 1.2}
        />
        <circle cx={kukaPos.x} cy={kukaPos.y} r={10} fill="#C27832" stroke="#0E141B" strokeWidth={1.4} />
        <line
          x1={kukaPos.x}
          y1={kukaPos.y}
          x2={kukaPos.x - 20}
          y2={kukaPos.y + 12}
          stroke="#E59A52"
          strokeWidth={4.5}
          strokeLinecap="round"
        />
        <text x={kukaPos.x} y={kukaPos.y - 21} textAnchor="middle" fontSize={9.2} fontWeight={700} fill="#B8C7D8">
          • KUKA KR6
        </text>
      </g>

      {/* TOP-RIGHT : Stäubli TX2-60L Reprise (-15.16, -6.00) + fixture (-14.85, -5.90) */}
      <g {...interactiveProps('staubli_b', 'Stäubli TX2-60L (Reprise Qualité Bloc B Sud)')}>
        <rect
          x={staubliBase.x - 46}
          y={staubliBase.y - 16}
          width={92}
          height={34}
          rx={4}
          fill="#201B30"
          stroke={
            snapshot.staubliB.status === 'active'
              ? '#F2BE38'
              : selectedId === 'staubli_b'
                ? '#5CA2F5'
                : '#5B4B8A'
          }
          strokeWidth={selectedId === 'staubli_b' ? 2.2 : 1.4}
        />
        <rect
          x={staubliFixturePos.x - 8}
          y={staubliFixturePos.y - 7}
          width={16}
          height={14}
          rx={2}
          fill="#121824"
          stroke="#A78BFA"
          strokeDasharray="2 2"
        />
        <circle cx={staubliBase.x} cy={staubliBase.y} r={10.5} fill="#D99B26" stroke="#0E141B" strokeWidth={1.4} />
        <line
          x1={staubliBase.x}
          y1={staubliBase.y}
          x2={staubliTcp.x}
          y2={staubliTcp.y}
          stroke="#FDE68A"
          strokeWidth={4.5}
          strokeLinecap="round"
        />
        <circle cx={staubliTcp.x} cy={staubliTcp.y} r={4} fill="#A78BFA" />
        <text x={staubliBase.x} y={staubliBase.y - 21} textAnchor="middle" fontSize={9.2} fontWeight={700} fill="#E2E8F0">
          {statusShortGlyph(snapshot.staubliB.status)} Stäubli TX2 (Reprise)
        </text>
      </g>

      {/* UPPER-MIDDLE : Boucles verticales Montrac A (Gauche) et Montrac B (Droite) */}
      {renderVerticalMontrac('left', 'montrac_a', snapshot.montracA, shuttleLeft)}
      {renderVerticalMontrac('right', 'montrac_b', snapshot.montracB, shuttleRight)}

      {/* LOWER-MIDDLE : Cellules Yaskawa Poste A (-10.44, -3.00) & Poste B (-15.16, -3.00) */}
      {renderYaskawaCell('A', snapshot.yaskawaA, armA)}
      {renderYaskawaCell('B', snapshot.yaskawaB, armB)}

      {/* Caméras stéréo ZED 2 Poste A & Poste B (portiques extérieurs Est / Ouest visant les tables) */}
      <g {...interactiveProps('camera_a', 'Caméra ZED 2 Poste A')}>
        <polygon
          points={`${camAPos.x + 13},${camAPos.y} ${camAPos.x + 56},${camAPos.y - 24} ${camAPos.x + 56},${camAPos.y + 24}`}
          fill="rgba(92, 162, 245, 0.1)"
          stroke={selectedId === 'camera_a' ? '#5CA2F5' : 'rgba(92, 162, 245, 0.35)'}
          strokeDasharray="3 2"
        />
        <rect
          x={camAPos.x - 13}
          y={camAPos.y - 8}
          width={26}
          height={15}
          rx={3}
          fill={selectedId === 'camera_a' ? '#5CA2F5' : '#26384E'}
          stroke="#93C5FD"
          strokeWidth={1}
        />
        <text x={camAPos.x - 16} y={camAPos.y + 3.5} textAnchor="end" fontSize={8.5} fontWeight={600} fill="#B8C7D8">
          ZED 2 A
        </text>
      </g>

      <g {...interactiveProps('camera_b', 'Caméra ZED 2 Poste B Contrôle Qualité')}>
        <polygon
          points={`${camBPos.x - 13},${camBPos.y} ${camBPos.x - 56},${camBPos.y - 24} ${camBPos.x - 56},${camBPos.y + 24}`}
          fill="rgba(66, 201, 138, 0.1)"
          stroke={selectedId === 'camera_b' ? '#5CA2F5' : 'rgba(66, 201, 138, 0.38)'}
          strokeDasharray="3 2"
        />
        <rect
          x={camBPos.x - 13}
          y={camBPos.y - 8}
          width={26}
          height={15}
          rx={3}
          fill={selectedId === 'camera_b' ? '#5CA2F5' : '#1F3A35'}
          stroke="#86EFAC"
          strokeWidth={1}
        />
        <text x={camBPos.x + 16} y={camBPos.y + 3.5} textAnchor="start" fontSize={8.5} fontWeight={600} fill="#B8C7D8">
          ZED 2 B (QC)
        </text>
      </g>

      {/* BOTTOM-LEFT (Premier plan Est) : Table & Zone de STOCK (-9.00, -0.80) */}
      <g aria-label="Zone de Stock matière première (-9.00, -0.80)">
        <rect
          x={stockCenter.x - 36}
          y={stockCenter.y - 28}
          width={72}
          height={52}
          rx={5}
          fill="rgba(14, 116, 144, 0.22)"
          stroke="#38BDF8"
          strokeWidth={1.8}
        />
        <rect
          x={stockCenter.x - 24}
          y={stockCenter.y - 18}
          width={48}
          height={30}
          rx={3}
          fill="#12263A"
          stroke="#7DD3FC"
          strokeWidth={1.1}
        />
        <text x={stockCenter.x} y={stockCenter.y + 36} textAnchor="middle" fontSize={10} fontWeight={700} fill="#93C5FD">
          STOCK (-9.0, -0.8)
        </text>
      </g>

      {/* BOTTOM-RIGHT (Premier plan Ouest) : Table & Zone d'EXPÉDITION (-16.60, -0.80) */}
      <g aria-label="Zone d'Expédition produits finis (-16.60, -0.80)">
        <rect
          x={expedCenter.x - 42}
          y={expedCenter.y - 28}
          width={84}
          height={52}
          rx={5}
          fill="rgba(22, 101, 52, 0.24)"
          stroke="#42C98A"
          strokeWidth={1.8}
        />
        <rect
          x={expedCenter.x - 30}
          y={expedCenter.y - 18}
          width={60}
          height={30}
          rx={3}
          fill="#102920"
          stroke="#86EFAC"
          strokeWidth={1.1}
        />
        <text x={expedCenter.x} y={expedCenter.y + 36} textAnchor="middle" fontSize={10} fontWeight={700} fill="#86EFAC">
          EXPÉDITION (-16.6, -0.8)
        </text>
      </g>

      {/* Graphe de navigation orthogonal sans collision : Couloir Nord <-> bay_center <-> Poste A / Poste B */}
      <g aria-label="Trajectoire PAL TIAGo Couloir Nord et Baie Centrale">
        <path
          d={routeSpine}
          fill="none"
          stroke="rgba(92, 162, 245, 0.52)"
          strokeWidth={1.8}
          strokeDasharray="6 4"
        />
        <path
          d={routeBayEntry}
          fill="none"
          stroke="rgba(66, 201, 138, 0.68)"
          strokeWidth={2}
          strokeDasharray="5 4"
        />
        <path
          d={routeBayDocks}
          fill="none"
          stroke={snapshot.partLocation === 'tiago' ? '#5CA2F5' : '#42C98A'}
          strokeWidth={snapshot.partLocation === 'tiago' ? 2.6 : 2}
          strokeDasharray="6 4"
        />
        <circle cx={dockASvg.x} cy={dockASvg.y} r={3.8} fill="#42C98A" />
        <circle cx={bayCenterSvg.x} cy={bayCenterSvg.y} r={4.2} fill="#0D141E" stroke="#42C98A" strokeWidth={1.6} />
        <circle cx={dockBSvg.x} cy={dockBSvg.y} r={3.8} fill="#42C98A" />
        <text
          x={bayCenterSvg.x}
          y={bayCenterSvg.y - 8}
          textAnchor="middle"
          fontSize={7.8}
          fontFamily="var(--font-mono)"
          fill="#86EFAC"
        >
          bay_center (-12.80, -3.05)
        </text>
      </g>

      {/* Rendu métrique multi-pièces (Stock, En-cours, Reprise, Expédition côte-à-côte) */}
      <g aria-label="Pièces en cours et expédiées">
        {allWorkpieces.map((wp, idx) => {
          const px = Number(wp.pose?.x ?? NaN);
          const py = Number(wp.pose?.y ?? NaN);
          const pz = Number(wp.pose?.z ?? 0.7);
          if (!Number.isFinite(px) || !Number.isFinite(py) || pz < -0.5) return null;
          // Lors du transport dans la pince de TIAGo, la pièce est dessinée directement entre les mâchoires
          const holderLow = String(wp.holder ?? '').toLowerCase();
          if (snapshot.tiago.carryingPart && (holderLow === 'tiago1' || holderLow === 'tiago')) {
            return null;
          }
          const pos = worldToSvg(px, py);
          const rot = worldYawToSvgDeg(Number(wp.pose?.yaw ?? 0));
          const st = workpieceVisualStyle(wp);
          const label = String(wp.part_id ?? `P${idx + 1}`);

          return (
            <g key={`${label}-${idx}`} transform={`translate(${pos.x.toFixed(1)}, ${pos.y.toFixed(1)})`}>
              {st.kind === 'nok' && (
                <circle r={12} fill="none" stroke="#F26B6B" strokeWidth={1.5} strokeDasharray="3 2" />
              )}
              <g transform={`rotate(${rot.toFixed(1)})`}>
                <rect
                  x={-6.5}
                  y={-5}
                  width={13}
                  height={10}
                  rx={1.8}
                  fill={st.fill}
                  stroke={st.stroke}
                  strokeWidth={1.4}
                />
                <line x1={-3.5} y1={0} x2={3.5} y2={0} stroke="#0B1016" strokeWidth={1.3} />
              </g>
              <text
                x={0}
                y={-8.5}
                textAnchor="middle"
                fontSize={8}
                fontWeight={700}
                fontFamily="var(--font-mono)"
                fill="#F8FAFC"
              >
                {st.kind === 'nok' ? `!${label}` : st.kind === 'ok' ? `✓${label}` : label}
              </text>
            </g>
          );
        })}
      </g>

      {/* Opérateur humain + anneaux ISO/TS 15066 (2.2 m ralentissement = 165 px, 1.1 m arrêt = 82.5 px) */}
      <g
        transform={`translate(${humanSvg.x.toFixed(1)}, ${humanSvg.y.toFixed(1)})`}
        aria-label="Opérateur collaboratif ISO 15066"
      >
        {humanInZone && (
          <>
            <circle
              r={2.2 * PX_PER_M}
              fill="rgba(242, 190, 56, 0.06)"
              stroke="#F2BE38"
              strokeWidth={1.3}
              strokeDasharray="5 4"
            />
            <circle
              r={1.1 * PX_PER_M}
              fill="rgba(242, 107, 107, 0.09)"
              stroke="#F26B6B"
              strokeWidth={1.5}
              strokeDasharray="4 3"
            />
          </>
        )}
        <circle
          r={10}
          fill={humanInZone ? '#F2BE38' : '#263547'}
          stroke={humanInZone ? '#FEF08A' : '#93A6BB'}
          strokeWidth={1.8}
        />
        <text
          x={0}
          y={3.5}
          textAnchor="middle"
          fontSize={8.5}
          fontWeight={800}
          fill={humanInZone ? '#0E141B' : '#EEF3F9'}
        >
          OP
        </text>
        <text
          x={14}
          y={4}
          fontSize={8.5}
          fontWeight={600}
          fontFamily="var(--font-mono)"
          fill={humanInZone ? '#FDE68A' : '#B8C7D8'}
        >
          {humanInZone
            ? `Opérateur (${(snapshot.liveSim?.humanDistanceM ?? 1.5).toFixed(2)} m)`
            : 'Opérateur hors zone'}
        </text>
      </g>

      {/* Robot mobile manipulateur PAL Robotics TIAGo (PMB-2 DiffDrive + colonne torso + bras 7-DOF + pince parallèle) */}
      <g
        {...interactiveProps('tiago', 'PAL Robotics TIAGo — Liaison exclusive Bloc A vers Bloc B')}
        transform={`translate(${tiagoSvg.x.toFixed(1)}, ${tiagoSvg.y.toFixed(1)})`}
      >
        {(humanInZone || speedScale < 0.99) && (
          <circle
            cx={0}
            cy={0}
            r={28}
            fill="rgba(242, 190, 56, 0.14)"
            stroke="#F2BE38"
            strokeWidth={1.5}
            strokeDasharray="4 3"
          />
        )}

        <g transform={`rotate(${tiagoHeadingDeg.toFixed(1)})`}>
          {/* Roues différentielles gauche / droite */}
          <rect x={-7} y={-19.5} width={14} height={4} rx={1.5} fill="#0B1016" stroke="#93A6BB" strokeWidth={1} />
          <rect x={-7} y={15.5} width={14} height={4} rx={1.5} fill="#0B1016" stroke="#93A6BB" strokeWidth={1} />

          {/* Châssis circulaire PMB-2 (diamètre 54 cm -> r = 20.2 px à 75 px/m !) */}
          <circle
            cx={0}
            cy={0}
            r={18}
            fill="#182434"
            stroke={statusStroke(snapshot.tiago.status)}
            strokeWidth={selectedId === 'tiago' ? 2.8 : 2.1}
          />
          {/* Coque supérieure ivoire PAL Robotics */}
          <path d="M -13 -9.5 A 15 15 0 0 1 8.5 -11.5 L 8.5 11.5 A 15 15 0 0 1 -13 9.5 Z" fill="#CBD5E1" opacity={0.92} />

          {/* LiDAR frontal Hokuyo + flèche de cap */}
          <path d="M 11 -9.5 A 14 14 0 0 1 11 9.5" fill="none" stroke="#38BDF8" strokeWidth={2.3} strokeLinecap="round" />
          <polygon points="22,0 15,-3.8 15,3.8" fill="#38BDF8" />

          {/* Colonne torso_lift_link + tête stéréo */}
          <rect x={-9.5} y={-6.5} width={10.5} height={13} rx={2.5} fill="#334155" stroke="#0F172A" strokeWidth={1.1} />
          <rect x={-4.5} y={-4.5} width={5.5} height={9} rx={1.5} fill="#5CA2F5" />

          {/* Bras articulé 7-DOF (portée 0.58 m * 75 px/m = 43.5 px !) */}
          <polyline
            points={tiagoArmExtended ? '-1,5.5 14,9.5 34,0' : '-1,5.5 8,8.5 15,2'}
            fill="none"
            stroke="#F8FAFC"
            strokeWidth={4.2}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
          <polyline
            points={tiagoArmExtended ? '-1,5.5 14,9.5 34,0' : '-1,5.5 8,8.5 15,2'}
            fill="none"
            stroke="#EA580C"
            strokeWidth={1.7}
            strokeLinecap="round"
            strokeLinejoin="round"
          />

          {/* Pince parallèle PAL (gripper_left_finger / gripper_right_finger) */}
          {(() => {
            const gx = tiagoArmExtended ? 34 : 15;
            const jawY = snapshot.tiago.carryingPart ? 4.3 : 5.8;
            const heldStyle = activeWp ? workpieceVisualStyle(activeWp) : { fill: '#22B8CF', stroke: '#CFFAFE' };
            return (
              <g>
                <line x1={gx} y1={-jawY} x2={gx} y2={jawY} stroke="#E2E8F0" strokeWidth={2} />
                <line x1={gx} y1={-jawY} x2={gx + 8} y2={-jawY} stroke="#E2E8F0" strokeWidth={1.8} strokeLinecap="round" />
                <line x1={gx} y1={jawY} x2={gx + 8} y2={jawY} stroke="#E2E8F0" strokeWidth={1.8} strokeLinecap="round" />
                {snapshot.tiago.carryingPart && (
                  <rect
                    x={gx + 1.5}
                    y={-4.2}
                    width={9}
                    height={8.4}
                    rx={1.5}
                    fill={heldStyle.fill}
                    stroke={heldStyle.stroke}
                    strokeWidth={1.3}
                  />
                )}
              </g>
            );
          })()}
        </g>

        <rect x={-34} y={22} width={68} height={15} rx={3} fill="rgba(13, 20, 30, 0.88)" stroke="#354960" strokeWidth={0.9} />
        <text x={0} y={32.5} textAnchor="middle" fontSize={9.2} fontWeight={700} fill="#EEF3F9">
          {statusShortGlyph(snapshot.tiago.status)} PAL TIAGo
        </text>
      </g>

      {/* Bandeau inférieur : Légende formes+couleurs & lecture métrique Gazebo en direct */}
      <g transform="translate(52, 558)" fontSize={8.8} fill="#B8C7D8">
        <rect x={0} y={-8} width={9} height={8} rx={1.5} fill="#4E93E6" stroke="#DBEAFE" strokeWidth={1} />
        <text x={13} y={-1}>Brut</text>

        <rect x={48} y={-8} width={9} height={8} rx={1.5} fill="#22B8CF" stroke="#CFFAFE" strokeWidth={1} />
        <text x={61} y={-1}>Op1/Transit</text>

        <rect x={132} y={-8} width={9} height={8} rx={1.5} fill="#38B87C" stroke="#D1FAE5" strokeWidth={1} />
        <text x={145} y={-1}>✓ Conforme</text>

        <rect x={216} y={-8} width={9} height={8} rx={1.5} fill="#E55353" stroke="#FFD6D6" strokeWidth={1} />
        <text x={229} y={-1}>! Défaut NOK</text>

        <line x1={306} y1={-4} x2={324} y2={-4} stroke="#7E92A8" strokeWidth={3.5} />
        <line x1={306} y1={-4} x2={324} y2={-4} stroke="#F2BE38" strokeWidth={1.2} strokeDasharray="4 3" />
        <text x={329} y={-1}>Carters 2.42m</text>

        <text
          x={790}
          y={-1}
          textAnchor="end"
          fontFamily="var(--font-mono)"
          fontSize={8.6}
          fill="#93C5FD"
        >
          {activeCoord.label} : X={activeCoord.x.toFixed(2)}m, Y={activeCoord.y.toFixed(2)}m
          {typeof activeCoord.yawDeg === 'number' ? `, θ=${activeCoord.yawDeg}°` : ''}
        </text>
      </g>
    </svg>
  );
};
