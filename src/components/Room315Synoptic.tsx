import React, { useState } from 'react';
import {
  CARTER_DROIT_WORLD,
  CARTER_GAUCHE_WORLD,
  EXTERIOR_SEGMENT_KEYS,
  INTERIOR_BYPASS_KEYS,
  MONTRAC_CHASSIS_CAD,
  MONTRAC_LEFT_SEGMENTS,
  MONTRAC_LEFT_SLOTS,
  MONTRAC_LEFT_SWITCHES,
  MONTRAC_RIGHT_SEGMENTS,
  MONTRAC_RIGHT_SLOTS,
  MONTRAC_RIGHT_SWITCHES,
  ROBOT_TABLES_CAD,
  sampleMontracShuttlePose,
  type CadBoxFootprint,
  type MontracSlotSpec,
  type MontracSwitchSpec,
  type WorldPt,
} from '../data/room315CadGeometry';
import type {
  CellSnapshot,
  EquipmentId,
  EquipmentStatus,
  ShuttleWorldPose,
} from '../types/cell';
import type { UiTheme } from './TopBar';

interface Room315SynopticProps {
  snapshot: CellSnapshot;
  selectedId: EquipmentId;
  onSelectEquipment: (id: EquipmentId) => void;
  theme?: UiTheme;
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
 * Projection métrique isotrope exacte 1:1 alignée sur la caméra 3D Gazebo Harmonic
 * (caméra au Nord regardant vers le Sud -Y) :
 *   - Est (wx = -7.45 m)  -> GAUCHE (sx = 54 px)
 *   - Ouest (wx = -17.98 m) -> DROITE (sx = 843.8 px)
 *   - Mur Sud vitré (wy = -6.75 m) -> HAUT (sy = 26 px)
 *   - Couloir Nord premier plan (wy = +0.15 m) -> BAS (sy = 543.5 px)
 */
const WORLD_X_EAST = -7.45;
const WORLD_Y_SOUTH = -6.75;
const PX_PER_M = 75.0;
const OFFSET_X = 54.0;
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

function worldPolyline(coords: ReadonlyArray<WorldPt>): string {
  return coords
    .map(([wx, wy], idx) => {
      const p = worldToSvg(wx, wy);
      return `${idx === 0 ? 'M' : 'L'} ${p.x.toFixed(1)} ${p.y.toFixed(1)}`;
    })
    .join(' ');
}

function cadBoxToSvgRect(box: CadBoxFootprint): { x: number; y: number; width: number; height: number } {
  const nw = worldToSvg(box.maxX, box.minY);
  const se = worldToSvg(box.minX, box.maxY);
  return {
    x: Math.min(nw.x, se.x),
    y: Math.min(nw.y, se.y),
    width: Math.abs(se.x - nw.x),
    height: Math.abs(se.y - nw.y),
  };
}

function fallbackTiagoWorld(progress: number): { x: number; y: number; yaw: number } {
  if (progress <= 0.08) return { x: -9.0, y: -1.6, yaw: Math.PI / 2 };
  if (progress <= 0.25) {
    const t = (progress - 0.08) / 0.17;
    return { x: -12.8 + t * 1.14, y: -1.55 - t * 1.43, yaw: 0 };
  }
  if (progress <= 0.5) {
    const t = (progress - 0.25) / 0.25;
    return { x: -11.66 - t * 1.14, y: -2.98 - t * 0.07, yaw: Math.PI };
  }
  if (progress <= 0.75) {
    const t = (progress - 0.5) / 0.25;
    return { x: -12.8 - t * 1.16, y: -3.05 - t * 0.13, yaw: Math.PI };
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
  const holder = (activeWp?.holder ?? '').toLowerCase();
  const holdingThisWp =
    arm.carryingPart ||
    (zone === 'A' && holder.includes('hc10dt')) ||
    (zone === 'B' && holder.includes('hc10_1'));

  if (holdingThisWp && activeWp?.pose?.x !== undefined && activeWp?.pose?.y !== undefined) {
    const tx = Number(activeWp.pose.x);
    const ty = Number(activeWp.pose.y);
    return {
      tcpX: tx,
      tcpY: ty,
      elbowX: (baseX + tx) * 0.5 + (zone === 'A' ? -0.14 : 0.14),
      elbowY: (baseY + ty) * 0.5 - 0.16,
    };
  }

  let anchorX = baseX + (zone === 'A' ? 0.28 : -0.28);
  let anchorY = baseY + 0.12;
  if (arm.poseTarget === 'table') {
    anchorX = zone === 'A' ? -10.18 : -15.42;
    anchorY = -3.0;
  } else if (arm.poseTarget === 'station_blue') {
    anchorX = zone === 'A' ? -10.32 : -14.95;
    anchorY = -3.72;
  } else if (arm.poseTarget === 'station_green') {
    anchorX = zone === 'A' ? -10.8 : -15.43;
    anchorY = -3.72;
  } else if (arm.poseTarget === 'tiago_handover') {
    anchorX = zone === 'A' ? -11.08 : -14.54;
    anchorY = zone === 'A' ? -2.98 : -3.18;
  } else {
    const j1Rad = ((arm.jointsDeg?.[0] ?? 0) * Math.PI) / 180;
    const reach = 0.42;
    const dir = zone === 'A' ? j1Rad + Math.PI / 3 : Math.PI - j1Rad - Math.PI / 3;
    anchorX = baseX + Math.cos(dir) * reach;
    anchorY = baseY + Math.sin(dir) * reach * 0.7;
  }

  return {
    tcpX: anchorX,
    tcpY: anchorY,
    elbowX: (baseX + anchorX) * 0.5 + (zone === 'A' ? -0.11 : 0.11),
    elbowY: (baseY + anchorY) * 0.5 - 0.12,
  };
}

function handleSvgKeyDown(
  event: React.KeyboardEvent,
  id: EquipmentId,
  onSelect: (id: EquipmentId) => void
) {
  if (event.key === 'Enter') {
    event.preventDefault();
    onSelect(id);
  } else if (event.key === ' ') {
    event.preventDefault();
  }
}

function handleSvgKeyUp(
  event: React.KeyboardEvent,
  id: EquipmentId,
  onSelect: (id: EquipmentId) => void
) {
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
    return { fill: '#dc2626', stroke: '#fecaca', kind: 'nok' };
  }
  if (
    q === 'CONFORMING' ||
    q === 'OK' ||
    stage.includes('EXPED') ||
    stage.includes('SHIPPED') ||
    stage.includes('REWORKED')
  ) {
    return { fill: '#16a34a', stroke: '#bbf7d0', kind: 'ok' };
  }
  if (
    stage.includes('OP1') ||
    stage.includes('TRANSIT') ||
    stage.includes('MONTRAC') ||
    stage.includes('POSTE_B')
  ) {
    return { fill: '#0284c7', stroke: '#bae6fd', kind: 'op1' };
  }
  return { fill: '#3b82f6', stroke: '#dbeafe', kind: 'raw' };
}

export const Room315Synoptic: React.FC<Room315SynopticProps> = ({
  snapshot,
  selectedId,
  onSelectEquipment,
  theme = 'dark',
}) => {
  const [hoveredId, setHoveredId] = useState<EquipmentId | null>(null);
  const isLight = theme === 'light';

  // Palette CAO adaptative (Graphite sombre vs Papier d'ingénierie clair ISA-101)
  const pal = isLight
    ? {
        outerBg: '#e4e7ec',
        outerStroke: '#b8c0cc',
        floorBg: '#f7f8fa',
        floorBorder: '#8d96a5',
        gridStroke: '#e1e5ec',
        tickText: '#525866',
        headerText: '#343942',
        chassisFill: 'rgba(148, 163, 184, 0.10)',
        chassisStroke: '#b4bcc8',
        railOuterCasing: '#525866',
        railOuterGroove: '#e2e8f0',
        railBypassCasing: '#78716c',
        railBypassGroove: '#fde68a',
        slotCalloutBg: 'rgba(255, 255, 255, 0.92)',
        slotCalloutStroke: '#9aa3b2',
        slotText: '#16181d',
        tableFill: '#eaedf2',
        tableStroke: '#7c8594',
        fixtureFill: '#dde2ea',
        carterOuter: '#475569',
        carterInner: '#cbd5e1',
        labelPrimary: '#16181d',
        labelSecondary: '#343942',
        labelMuted: '#4b5260',
        selectAccent: '#0f5cc0',
        selectHalo: 'rgba(15, 92, 192, 0.10)',
        bayFill: 'rgba(19, 117, 71, 0.06)',
        bayStroke: 'rgba(19, 117, 71, 0.45)',
        bayText: '#137547',
        collabFill: 'rgba(180, 110, 0, 0.06)',
        collabActiveFill: 'rgba(180, 110, 0, 0.14)',
        collabStroke: 'rgba(180, 110, 0, 0.55)',
        collabText: '#854d0e',
        armLinkOuter: '#334155',
        armLinkInner: '#0f5cc0',
        tiagoTagBg: 'rgba(255, 255, 255, 0.94)',
        legendBg: '#eef0f4',
      }
    : {
        outerBg: '#111214',
        outerStroke: '#2b2e34',
        floorBg: '#16181c',
        floorBorder: '#3c414a',
        gridStroke: '#202329',
        tickText: '#8c939e',
        headerText: '#9ea5b0',
        chassisFill: 'rgba(255, 255, 255, 0.018)',
        chassisStroke: '#2c3038',
        railOuterCasing: '#3a404a',
        railOuterGroove: '#b0b8c4',
        railBypassCasing: '#463f34',
        railBypassGroove: '#d4a74a',
        slotCalloutBg: 'rgba(20, 22, 26, 0.92)',
        slotCalloutStroke: '#49505c',
        slotText: '#e4e6eb',
        tableFill: '#1f2228',
        tableStroke: '#4b525e',
        fixtureFill: '#15171b',
        carterOuter: '#5b6370',
        carterInner: '#aeb6c2',
        labelPrimary: '#e4e6eb',
        labelSecondary: '#c2c8d2',
        labelMuted: '#989fa9',
        selectAccent: '#5294e2',
        selectHalo: 'rgba(82, 148, 226, 0.12)',
        bayFill: 'rgba(47, 179, 109, 0.05)',
        bayStroke: 'rgba(47, 179, 109, 0.38)',
        bayText: '#38c178',
        collabFill: 'rgba(224, 168, 46, 0.04)',
        collabActiveFill: 'rgba(224, 168, 46, 0.12)',
        collabStroke: 'rgba(224, 168, 46, 0.42)',
        collabText: '#e0a82e',
        armLinkOuter: '#dce2ec',
        armLinkInner: '#5294e2',
        tiagoTagBg: 'rgba(20, 22, 26, 0.92)',
        legendBg: '#16181c',
      };

  const statusStroke = (status: EquipmentStatus): string => {
    switch (status) {
      case 'active':
        return pal.selectAccent;
      case 'ready':
        return isLight ? '#137547' : '#2fb36d';
      case 'warning':
        return isLight ? '#945d00' : '#e0a82e';
      case 'fault':
        return isLight ? '#be241e' : '#e5534b';
      case 'standby':
      case 'out_of_scope':
      default:
        return pal.labelMuted;
    }
  };

  const activeWp = snapshot.liveSim?.activeWorkpiece as SimWorkpieceItem | undefined;
  const rawWorkpieces = (snapshot.liveSim?.workpieces ?? []) as SimWorkpieceItem[];
  const allWorkpieces: SimWorkpieceItem[] =
    rawWorkpieces.length > 0
      ? rawWorkpieces
      : activeWp && activeWp.pose
        ? [activeWp]
        : [];

  const shuttleLeft: ShuttleWorldPose =
    snapshot.liveSim?.shuttles?.left ??
    sampleMontracShuttlePose('left', snapshot.montracA.loopProgress, snapshot.montracA.shuttleId);
  const shuttleRight: ShuttleWorldPose =
    snapshot.liveSim?.shuttles?.right ??
    sampleMontracShuttlePose('right', snapshot.montracB.loopProgress, snapshot.montracB.shuttleId);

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
  const humanClampedY = Math.min(-0.28, Math.max(-6.4, rawHuman.y));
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
      label: 'AMR-01 PAL TIAGo',
      x: tiagoWorld.x,
      y: tiagoWorld.y,
      yawDeg: Math.round((tiagoWorld.yaw * 180) / Math.PI),
    },
    yaskawa_a: { label: 'ROB-A1 HC10DT', x: -10.44, y: -3.0 },
    yaskawa_b: { label: 'ROB-B1 HC10', x: -15.16, y: -3.0 },
    montrac_a: { label: `MTR-A (${shuttleLeft.name})`, x: shuttleLeft.x, y: shuttleLeft.y },
    montrac_b: { label: `MTR-B (${shuttleRight.name})`, x: shuttleRight.x, y: shuttleRight.y },
    kuka_a: { label: 'ROB-A2 KUKA KR6', x: -10.64, y: -6.0 },
    staubli_b: { label: 'ROB-B2 Stäubli TX2', x: -15.16, y: -6.0 },
    camera_a: { label: 'CAM-A1 ZED 2', x: -9.42, y: -3.0 },
    camera_b: { label: 'CAM-B1 ZED 2 QC', x: -16.08, y: -3.0 },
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

  const renderSlotMarker = (slot: MontracSlotSpec, shuttlePose: ShuttleWorldPose) => {
    const pos = worldToSvg(slot.wx, slot.wy);
    const isOccupied = Math.hypot(shuttlePose.x - slot.wx, shuttlePose.y - slot.wy) <= 0.16;
    const isSouth = slot.segment === 'A34E';
    const isLeftTag = slot.id === 'slot_4' || slot.id === 'slot_1';
    const anchor = isLeftTag ? 'end' : 'start';
    const labelX = pos.x + (isLeftTag ? -4 : 4);
    const labelY = pos.y + (isSouth ? -10 : -10);

    return (
      <g key={slot.detector}>
        {/* Capteur & butée d'arrêt d'emplacement Montrac */}
        <rect
          x={pos.x - 5.5}
          y={pos.y - 5.5}
          width={11}
          height={11}
          rx={1.5}
          fill={slot.fiducialColor}
          stroke={isOccupied ? '#facc15' : '#0b0d10'}
          strokeWidth={isOccupied ? 2 : 1.2}
        />
        <circle cx={pos.x} cy={pos.y} r={2} fill="#ffffff" />

        {/* Étiquette technique de l'emplacement (DZI1..4 · Bleu/Vert/KUKA/Stäubli) */}
        <text
          x={labelX}
          y={labelY}
          textAnchor={anchor}
          fontSize={8.2}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.slotText}
        >
          {slot.shortLabel}
        </text>
      </g>
    );
  };

  const renderSwitchMarker = (sw: MontracSwitchSpec, side: 'left' | 'right') => {
    const pos = worldToSvg(sw.wx, sw.wy);
    const isYellow = sw.kind === 'active_3pos';
    const sz = isYellow ? 7 : 5.6;
    const offsetX =
      sw.kind === 'static_nose'
        ? side === 'left'
          ? 8
          : -8
        : sw.code === 'A1' || sw.code === 'A4'
          ? side === 'left'
            ? -8
            : 8
          : side === 'left'
            ? 8
            : -8;
    const anchor = offsetX < 0 ? 'end' : 'start';

    return (
      <g key={sw.id}>
        <rect
          x={pos.x - sz / 2}
          y={pos.y - sz / 2}
          width={sz}
          height={sz}
          rx={1}
          fill={isYellow ? '#eab308' : '#475569'}
          stroke="#0f1115"
          strokeWidth={1.1}
        />
        <text
          x={pos.x + offsetX}
          y={pos.y + 3}
          textAnchor={anchor}
          fontSize={7.2}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={isYellow ? (isLight ? '#854d0e' : '#fde047') : pal.labelMuted}
        >
          {sw.code}
        </text>
      </g>
    );
  };

  const renderCadMontracNetwork = (
    side: 'left' | 'right',
    id: 'montrac_a' | 'montrac_b',
    rail: CellSnapshot['montracA'],
    segments: Record<string, WorldPt[]>,
    slots: ReadonlyArray<MontracSlotSpec>,
    switches: ReadonlyArray<MontracSwitchSpec>,
    shuttlePose: ShuttleWorldPose
  ) => {
    const isLeft = side === 'left';
    const chassisRect = cadBoxToSvgRect(MONTRAC_CHASSIS_CAD[side]);
    const shSvg = worldToSvg(shuttlePose.x, shuttlePose.y);
    const shRot = worldYawToSvgDeg(shuttlePose.yaw);
    const isSelected = selectedId === id;
    const centerLabelPos = worldToSvg(isLeft ? -10.5 : -15.08, -4.7);

    return (
      <g {...interactiveProps(id, `${rail.name} (${shuttlePose.name})`)}>
        {/* Châssis aluminium statique cell_static_{gauche,droit}_final */}
        <rect
          x={chassisRect.x}
          y={chassisRect.y}
          width={chassisRect.width}
          height={chassisRect.height}
          rx={2}
          fill={isSelected ? pal.selectHalo : pal.chassisFill}
          stroke={isSelected ? pal.selectAccent : pal.chassisStroke}
          strokeWidth={isSelected ? 1.8 : 1}
          strokeDasharray={isSelected ? undefined : '4 3'}
        />

        {/* Branches horizontales internes de dérivation (A1I, A12I, A2I, A3I, A34I, A4I) */}
        {INTERIOR_BYPASS_KEYS.map((segKey) => {
          const pts = segments[segKey];
          if (!pts) return null;
          const d = worldPolyline(pts);
          return (
            <g key={`in-${segKey}`}>
              <path
                d={d}
                fill="none"
                stroke={pal.railBypassCasing}
                strokeWidth={5.2}
                strokeLinecap="round"
                strokeLinejoin="round"
              />
              <path
                d={d}
                fill="none"
                stroke={pal.railBypassGroove}
                strokeWidth={1.6}
                strokeLinecap="round"
                strokeLinejoin="round"
              />
            </g>
          );
        })}

        {/* Boucle périmétrique extérieure CAO double-rail (A14, A1E, A12E, A2E, A23, A3E, A34E, A4E) */}
        {EXTERIOR_SEGMENT_KEYS.map((segKey) => {
          const pts = segments[segKey];
          if (!pts) return null;
          const d = worldPolyline(pts);
          return (
            <g key={`ex-${segKey}`}>
              <path
                d={d}
                fill="none"
                stroke={rail.status === 'fault' ? '#dc2626' : pal.railOuterCasing}
                strokeWidth={6.8}
                strokeLinecap="round"
                strokeLinejoin="round"
              />
              <path
                d={d}
                fill="none"
                stroke={pal.railOuterGroove}
                strokeWidth={2.1}
                strokeLinecap="round"
                strokeLinejoin="round"
              />
            </g>
          );
        })}

        {/* Les 6 aiguillages par bloc (4 actifs 3-positions A1..A4 + 2 statiques de nez S1..S2) */}
        {switches.map((sw) => renderSwitchMarker(sw, side))}

        {/* Les 4 emplacements d'arrêt par bloc (DZI1 · Bleu, DZI2 · Vert, DZI3 · KUKA/Stäubli, DZI4) */}
        {slots.map((sl) => renderSlotMarker(sl, shuttlePose))}

        {/* Identifiant réseau au centre entre les 2 branches de bypass */}
        <text
          x={centerLabelPos.x}
          y={centerLabelPos.y + 3}
          textAnchor="middle"
          fontSize={8.2}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelMuted}
        >
          {isLeft ? 'MTR-A · RÉSEAU GAUCHE (2.16×1.72m)' : 'MTR-B · RÉSEAU DROIT (2.16×1.72m)'}
        </text>

        {/* Navette Montrac temps réel avec berceau 4 parois anti-glissement */}
        <g transform={`translate(${shSvg.x.toFixed(1)}, ${shSvg.y.toFixed(1)}) rotate(${shRot.toFixed(1)})`}>
          <rect
            x={-11.5}
            y={-8}
            width={23}
            height={16}
            rx={2}
            fill={rail.status === 'fault' ? '#dc2626' : '#eab308'}
            stroke="#0f1115"
            strokeWidth={1.4}
          />
          <rect
            x={-6.5}
            y={-5.2}
            width={13}
            height={10.4}
            rx={1}
            fill="#181b20"
            stroke="#fef08a"
            strokeWidth={1.1}
          />
        </g>
        <rect
          x={shSvg.x - 11}
          y={shSvg.y + 10}
          width={22}
          height={11}
          rx={1.5}
          fill={pal.slotCalloutBg}
          stroke={pal.slotCalloutStroke}
          strokeWidth={0.8}
        />
        <text
          x={shSvg.x}
          y={shSvg.y + 18}
          textAnchor="middle"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.slotText}
        >
          {shuttlePose.name}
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
    const fixtureW = isA ? { x: -10.18, y: -3.0 } : { x: -15.42, y: -3.0 };
    const tblRect = cadBoxToSvgRect(isA ? ROBOT_TABLES_CAD.yaskawa_a : ROBOT_TABLES_CAD.yaskawa_b);

    const baseSvg = worldToSvg(baseW.x, baseW.y);
    const elbowSvg = worldToSvg(kin.elbowX, kin.elbowY);
    const tcpSvg = worldToSvg(kin.tcpX, kin.tcpY);
    const handoffSvg = worldToSvg(handoffW.x, handoffW.y);
    const fixtureSvg = worldToSvg(fixtureW.x, fixtureW.y);
    const isSelected = selectedId === arm.id;
    const stroke = statusStroke(arm.status);

    return (
      <g {...interactiveProps(arm.id, arm.name)}>
        {/* Table CAO exacte room315_yaskawa_table_{1,2} (1.215m × 1.214m) */}
        <rect
          x={tblRect.x}
          y={tblRect.y}
          width={tblRect.width}
          height={tblRect.height}
          rx={2}
          fill={pal.tableFill}
          stroke={isSelected ? pal.selectAccent : pal.tableStroke}
          strokeWidth={isSelected ? 2 : 1.3}
        />

        {/* Gabarit d'assemblage Op1 / Op2 */}
        <rect
          x={fixtureSvg.x - 10}
          y={fixtureSvg.y - 8}
          width={20}
          height={16}
          rx={1.5}
          fill={pal.fixtureFill}
          stroke={pal.tableStroke}
          strokeDasharray="3 2"
        />

        {/* Zone d'échange TIAGo sur l'aile ouverte côté baie centrale */}
        <rect
          x={handoffSvg.x - 8}
          y={handoffSvg.y - 8}
          width={16}
          height={16}
          rx={2}
          fill={pal.bayFill}
          stroke={pal.bayText}
          strokeWidth={1.4}
          strokeDasharray="3 2"
        />
        <text
          x={handoffSvg.x}
          y={handoffSvg.y - 21}
          textAnchor="middle"
          fontSize={7.8}
          fontFamily="var(--font-mono)"
          fill={pal.bayText}
        >
          {isA ? 'poste_a_out' : 'poste_b_in'}
        </text>

        {/* Socle & cinématique planaire 6-DOF Yaskawa */}
        <circle cx={baseSvg.x} cy={baseSvg.y} r={13} fill={pal.fixtureFill} stroke={stroke} strokeWidth={2.2} />
        <circle cx={baseSvg.x} cy={baseSvg.y} r={4.8} fill={pal.selectAccent} />

        <line
          x1={baseSvg.x}
          y1={baseSvg.y}
          x2={elbowSvg.x}
          y2={elbowSvg.y}
          stroke={pal.armLinkOuter}
          strokeWidth={6.5}
          strokeLinecap="round"
        />
        <line
          x1={baseSvg.x}
          y1={baseSvg.y}
          x2={elbowSvg.x}
          y2={elbowSvg.y}
          stroke={pal.armLinkInner}
          strokeWidth={2}
          strokeLinecap="round"
        />
        <line
          x1={elbowSvg.x}
          y1={elbowSvg.y}
          x2={tcpSvg.x}
          y2={tcpSvg.y}
          stroke={pal.armLinkOuter}
          strokeWidth={5}
          strokeLinecap="round"
        />
        <line
          x1={elbowSvg.x}
          y1={elbowSvg.y}
          x2={tcpSvg.x}
          y2={tcpSvg.y}
          stroke={pal.armLinkInner}
          strokeWidth={1.6}
          strokeLinecap="round"
        />
        <circle cx={elbowSvg.x} cy={elbowSvg.y} r={4} fill={pal.selectAccent} stroke="#0f1115" strokeWidth={1.1} />
        <circle
          cx={tcpSvg.x}
          cy={tcpSvg.y}
          r={4.5}
          fill={arm.gripperState === 'holding' ? '#16a34a' : '#94a3b8'}
          stroke="#0f1115"
          strokeWidth={1.1}
        />

        <text
          x={tblRect.x + tblRect.width / 2}
          y={tblRect.y + tblRect.height - 6}
          textAnchor="middle"
          fontSize={9}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={isSelected ? pal.selectAccent : pal.labelPrimary}
        >
          {isA ? 'ROB-A1 · POSTE A (HC10DT)' : 'ROB-B1 · POSTE B (HC10)'}
        </text>
      </g>
    );
  };

  const eastWallX = worldToSvg(-7.46, -3.5).x;
  const westWallX = worldToSvg(-17.98, -3.5).x;
  const southWallY = worldToSvg(-12.8, -6.65).y;
  const northFloorY = worldToSvg(-12.8, 0.05).y;

  const kukaTableRect = cadBoxToSvgRect(ROBOT_TABLES_CAD.kuka_a);
  const staubliTableRect = cadBoxToSvgRect(ROBOT_TABLES_CAD.staubli_b);
  const stockTableRect = cadBoxToSvgRect(ROBOT_TABLES_CAD.stock);
  const expedTableRect = cadBoxToSvgRect(ROBOT_TABLES_CAD.expedition);

  const kukaPos = worldToSvg(-10.64, -6.0);
  const staubliFixturePos = worldToSvg(-14.85, -5.9);
  const camAPos = worldToSvg(-9.42, -3.0);
  const camBPos = worldToSvg(-16.08, -3.0);
  const stockCenter = worldToSvg(-9.0, -0.8);
  const expedCenter = worldToSvg(-16.6, -0.8);
  const bayNW = worldToSvg(-11.1, -3.62);
  const baySE = worldToSvg(-14.39, -2.36);
  const collabNW = worldToSvg(-9.75, -2.18);
  const collabSE = worldToSvg(-15.85, -0.52);

  // Écart inter-blocs exact 1.858 m entre les deux nez Montrac (-11.855 et -13.713)
  const leftNoseTip = worldToSvg(-11.8545, -4.69);
  const rightNoseTip = worldToSvg(-13.7128, -4.69);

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
      viewBox="0 0 920 576"
      role="img"
      aria-labelledby="room315-svg-title room315-svg-desc"
    >
      <title id="room315-svg-title">
        Plan CAO métrique 1:1 de la Salle 315 MFJA aligné sur la vue 3D Gazebo Harmonic
      </title>
      <desc id="room315-svg-desc">
        Réseaux Montrac multi-branches 2,16m par 1,72m avec 8 emplacements DZI1 à DZI4 (Bleu, Vert, KUKA, Stäubli) et
        12 aiguillages 3 positions, séparés par un espace libre de 1,86m sans convoyeur inter-blocs; postes Yaskawa
        HC10DT et HC10 ouverts sur la baie centrale de 3,29m desservie exclusivement par PAL TIAGo.
      </desc>

      <defs>
        <pattern
          id="room315-grid-1m"
          width={PX_PER_M}
          height={PX_PER_M}
          patternUnits="userSpaceOnUse"
          x={OFFSET_X}
          y={OFFSET_Y}
        >
          <path d={`M ${PX_PER_M} 0 L 0 0 0 ${PX_PER_M}`} fill="none" stroke={pal.gridStroke} strokeWidth="0.9" />
        </pattern>
      </defs>

      {/* Cadre CAO externe */}
      <rect x={2} y={2} width={916} height={572} rx={2} fill={pal.outerBg} stroke={pal.outerStroke} strokeWidth={1} />

      {/* Empreinte métrique exacte du sol de la Salle 315 */}
      <rect
        x={eastWallX}
        y={southWallY}
        width={westWallX - eastWallX}
        height={northFloorY - southWallY}
        rx={2}
        fill={pal.floorBg}
      />
      <rect
        x={eastWallX}
        y={southWallY}
        width={westWallX - eastWallX}
        height={northFloorY - southWallY}
        rx={2}
        fill="url(#room315-grid-1m)"
        stroke={snapshot.safety.status === 'estop_triggered' ? '#dc2626' : pal.floorBorder}
        strokeWidth={snapshot.safety.status === 'estop_triggered' ? 2 : 1.3}
      />

      {/* Vitrages mur Sud (arrière-plan caméra Gazebo 3D) */}
      {[140, 290, 445, 600, 740].map((wxPx) => (
        <rect
          key={wxPx}
          x={wxPx}
          y={southWallY - 2.5}
          width={76}
          height={4}
          fill={pal.selectAccent}
          opacity={0.35}
        />
      ))}
      <text x={456} y={19} textAnchor="middle" fontSize={8.5} fontFamily="var(--font-mono)" fill={pal.headerText}>
        MUR SUD VITRÉ (Y = -6.65m) · PERSPECTIVE GAZEBO 3D (EST -7.5m À GAUCHE → OUEST -18.0m À DROITE)
      </text>

      {/* Graduations métriques 1 m */}
      {xTicks.map((xm) => {
        const p = worldToSvg(xm, -6.65);
        return (
          <text
            key={xm}
            x={p.x}
            y={northFloorY + 11}
            textAnchor="middle"
            fontSize={7.8}
            fontFamily="var(--font-mono)"
            fill={pal.tickText}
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
            x={eastWallX - 7}
            y={p.y + 3}
            textAnchor="end"
            fontSize={7.8}
            fontFamily="var(--font-mono)"
            fill={pal.tickText}
          >
            {ym}m
          </text>
        );
      })}

      {/* Cote d'écart physique 1.86 m entre les deux nez Montrac (AUCUN CONVOYEUR A <-> B) */}
      <g aria-label="Séparation physique de 1,86m entre réseaux Montrac A et B">
        <line
          x1={leftNoseTip.x + 8}
          y1={leftNoseTip.y}
          x2={rightNoseTip.x - 8}
          y2={rightNoseTip.y}
          stroke={pal.labelMuted}
          strokeWidth={1}
          strokeDasharray="3 3"
        />
        <line
          x1={leftNoseTip.x + 8}
          y1={leftNoseTip.y - 6}
          x2={leftNoseTip.x + 8}
          y2={leftNoseTip.y + 6}
          stroke={pal.labelMuted}
          strokeWidth={1.2}
        />
        <line
          x1={rightNoseTip.x - 8}
          y1={rightNoseTip.y - 6}
          x2={rightNoseTip.x - 8}
          y2={rightNoseTip.y + 6}
          stroke={pal.labelMuted}
          strokeWidth={1.2}
        />
        <text
          x={(leftNoseTip.x + rightNoseTip.x) / 2}
          y={leftNoseTip.y - 12}
          textAnchor="middle"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          ÉCART 1.86 m
        </text>
        <text
          x={(leftNoseTip.x + rightNoseTip.x) / 2}
          y={leftNoseTip.y + 13}
          textAnchor="middle"
          fontSize={7.6}
          fontWeight={600}
          fontFamily="var(--font-mono)"
          fill={pal.labelMuted}
        >
          AUCUN CONVOYEUR A↔B
        </text>
      </g>

      {/* Baie centrale collaborative ouverte 3.29 m entre Poste A et Poste B */}
      <rect
        x={bayNW.x}
        y={bayNW.y}
        width={baySE.x - bayNW.x}
        height={baySE.y - bayNW.y}
        rx={2}
        fill={pal.bayFill}
        stroke={pal.bayStroke}
        strokeDasharray="5 3"
      />
      <text
        x={(bayNW.x + baySE.x) / 2}
        y={bayNW.y + 12}
        textAnchor="middle"
        fontSize={8.2}
        fontWeight={700}
        fontFamily="var(--font-mono)"
        fill={pal.bayText}
      >
        BAIE CENTRALE OUVERTE (3.29 m)
      </text>

      {/* Couloir logistique Nord & Zone Collaborative ISO/TS 15066 */}
      <rect
        x={collabNW.x}
        y={collabNW.y}
        width={collabSE.x - collabNW.x}
        height={collabSE.y - collabNW.y}
        rx={2}
        fill={humanInZone ? pal.collabActiveFill : pal.collabFill}
        stroke={pal.collabStroke}
        strokeWidth={humanInZone ? 1.6 : 1.1}
        strokeDasharray="6 4"
      />
      <text
        x={456}
        y={collabSE.y - 7}
        textAnchor="middle"
        fontSize={8.3}
        fontWeight={700}
        fontFamily="var(--font-mono)"
        fill={pal.collabText}
      >
        COULOIR LOGISTIQUE NORD &amp; ZONE COLLABORATIVE ISO/TS 15066 (/tiago1/cmd_vel)
      </text>

      {/* Cloisons architecturales double-trait 2.425m : carter_gauche & carter_droit */}
      <g aria-label="Cloisons de protection 2.425m carter_gauche et carter_droit">
        <path
          d={worldPolyline(CARTER_GAUCHE_WORLD)}
          fill="none"
          stroke={pal.carterOuter}
          strokeWidth={4.6}
          strokeLinejoin="miter"
          strokeLinecap="square"
        />
        <path
          d={worldPolyline(CARTER_GAUCHE_WORLD)}
          fill="none"
          stroke={pal.carterInner}
          strokeWidth={1.4}
          strokeLinejoin="miter"
          strokeLinecap="square"
        />
        <text
          x={186}
          y={166}
          textAnchor="end"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          BLOC A · carter_gauche
        </text>
        <text x={186} y={177} textAnchor="end" fontSize={7.5} fontFamily="var(--font-mono)" fill={pal.labelMuted}>
          cloison h=2.42m
        </text>

        <path
          d={worldPolyline(CARTER_DROIT_WORLD)}
          fill="none"
          stroke={pal.carterOuter}
          strokeWidth={4.6}
          strokeLinejoin="miter"
          strokeLinecap="square"
        />
        <path
          d={worldPolyline(CARTER_DROIT_WORLD)}
          fill="none"
          stroke={pal.carterInner}
          strokeWidth={1.4}
          strokeLinejoin="miter"
          strokeLinecap="square"
        />
        <text
          x={716}
          y={166}
          textAnchor="start"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          BLOC B · carter_droit
        </text>
        <text x={716} y={177} textAnchor="start" fontSize={7.5} fontFamily="var(--font-mono)" fill={pal.labelMuted}>
          cloison h=2.42m
        </text>
      </g>

      {/* HAUT-GAUCHE : Table CAO room315_kuka_table_1 + KUKA KR6 R900 (-10.64, -6.00) */}
      <g {...interactiveProps('kuka_a', 'ROB-A2 KUKA KR6 R900 (Bloc A Sud)')}>
        <rect
          x={kukaTableRect.x}
          y={kukaTableRect.y}
          width={kukaTableRect.width}
          height={kukaTableRect.height}
          rx={2}
          fill={pal.tableFill}
          stroke={selectedId === 'kuka_a' ? pal.selectAccent : pal.tableStroke}
          strokeWidth={selectedId === 'kuka_a' ? 2 : 1.2}
        />
        <circle cx={kukaPos.x} cy={kukaPos.y} r={9.5} fill="#c26a27" stroke="#0f1115" strokeWidth={1.3} />
        <line
          x1={kukaPos.x}
          y1={kukaPos.y}
          x2={kukaPos.x - 18}
          y2={kukaPos.y + 11}
          stroke="#ea8c42"
          strokeWidth={4}
          strokeLinecap="round"
        />
        <line
          x1={kukaTableRect.x}
          y1={kukaPos.y}
          x2={232}
          y2={kukaPos.y}
          stroke={pal.tableStroke}
          strokeWidth={0.9}
          strokeDasharray="2 2"
        />
        <text
          x={228}
          y={kukaPos.y + 3}
          textAnchor="end"
          fontSize={8.5}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          ROB-A2 · KUKA KR6
        </text>
      </g>

      {/* HAUT-DROITE : Table CAO room315_staubli_table_1 + Stäubli TX2-60L (-15.16, -6.00) */}
      <g {...interactiveProps('staubli_b', 'ROB-B2 Stäubli TX2-60L (Reprise Qualité Bloc B Sud)')}>
        <rect
          x={staubliTableRect.x}
          y={staubliTableRect.y}
          width={staubliTableRect.width}
          height={staubliTableRect.height}
          rx={2}
          fill={pal.tableFill}
          stroke={
            snapshot.staubliB.status === 'active'
              ? '#eab308'
              : selectedId === 'staubli_b'
                ? pal.selectAccent
                : pal.tableStroke
          }
          strokeWidth={selectedId === 'staubli_b' ? 2 : 1.3}
        />
        <rect
          x={staubliFixturePos.x - 7}
          y={staubliFixturePos.y - 6}
          width={14}
          height={12}
          rx={1.5}
          fill={pal.fixtureFill}
          stroke={pal.tableStroke}
          strokeDasharray="2 2"
        />
        <circle cx={staubliBase.x} cy={staubliBase.y} r={9.5} fill="#d99b26" stroke="#0f1115" strokeWidth={1.3} />
        <line
          x1={staubliBase.x}
          y1={staubliBase.y}
          x2={staubliTcp.x}
          y2={staubliTcp.y}
          stroke="#facc15"
          strokeWidth={4}
          strokeLinecap="round"
        />
        <circle cx={staubliTcp.x} cy={staubliTcp.y} r={3.5} fill="#eab308" stroke="#0f1115" strokeWidth={1} />
        <line
          x1={staubliTableRect.x + staubliTableRect.width}
          y1={staubliBase.y}
          x2={672}
          y2={staubliBase.y}
          stroke={pal.tableStroke}
          strokeWidth={0.9}
          strokeDasharray="2 2"
        />
        <text
          x={676}
          y={staubliBase.y + 3}
          textAnchor="start"
          fontSize={8.5}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelPrimary}
        >
          ROB-B2 · STÄUBLI TX2
        </text>
      </g>

      {/* CENTRE-HAUT : Vrais réseaux CAO Montrac 2.16m × 1.72m (14 segments, 6 aiguillages & 4 emplacements chacun) */}
      {renderCadMontracNetwork(
        'left',
        'montrac_a',
        snapshot.montracA,
        MONTRAC_LEFT_SEGMENTS,
        MONTRAC_LEFT_SLOTS,
        MONTRAC_LEFT_SWITCHES,
        shuttleLeft
      )}
      {renderCadMontracNetwork(
        'right',
        'montrac_b',
        snapshot.montracB,
        MONTRAC_RIGHT_SEGMENTS,
        MONTRAC_RIGHT_SLOTS,
        MONTRAC_RIGHT_SWITCHES,
        shuttleRight
      )}

      {/* CENTRE-BAS : Cellules Yaskawa Poste A (-10.44, -3.00) & Poste B (-15.16, -3.00) */}
      {renderYaskawaCell('A', snapshot.yaskawaA, armA)}
      {renderYaskawaCell('B', snapshot.yaskawaB, armB)}

      {/* Caméras stéréo ZED 2 Poste A & Poste B sur portiques extérieurs Est / Ouest */}
      <g {...interactiveProps('camera_a', 'CAM-A1 Caméra ZED 2 Poste A')}>
        <polygon
          points={`${camAPos.x + 12},${camAPos.y} ${camAPos.x + 54},${camAPos.y - 22} ${camAPos.x + 54},${camAPos.y + 22}`}
          fill={pal.selectHalo}
          stroke={selectedId === 'camera_a' ? pal.selectAccent : pal.tableStroke}
          strokeDasharray="3 2"
        />
        <rect
          x={camAPos.x - 12}
          y={camAPos.y - 7}
          width={24}
          height={14}
          rx={1.5}
          fill={selectedId === 'camera_a' ? pal.selectAccent : pal.tableFill}
          stroke={pal.carterInner}
          strokeWidth={1}
        />
        <text
          x={camAPos.x - 15}
          y={camAPos.y + 3}
          textAnchor="end"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          CAM-A1 · ZED2
        </text>
      </g>

      <g {...interactiveProps('camera_b', 'CAM-B1 Caméra ZED 2 Poste B Contrôle Qualité')}>
        <polygon
          points={`${camBPos.x - 12},${camBPos.y} ${camBPos.x - 54},${camBPos.y - 22} ${camBPos.x - 54},${camBPos.y + 22}`}
          fill={pal.bayFill}
          stroke={selectedId === 'camera_b' ? pal.selectAccent : pal.bayText}
          strokeDasharray="3 2"
        />
        <rect
          x={camBPos.x - 12}
          y={camBPos.y - 7}
          width={24}
          height={14}
          rx={1.5}
          fill={selectedId === 'camera_b' ? pal.selectAccent : pal.tableFill}
          stroke={pal.bayText}
          strokeWidth={1}
        />
        <text
          x={camBPos.x + 15}
          y={camBPos.y + 3}
          textAnchor="start"
          fontSize={8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelSecondary}
        >
          CAM-B1 · ZED2 QC
        </text>
      </g>

      {/* BAS-GAUCHE (Premier plan Est) : Table CAO usine40_stock_table (-9.00, -0.80) */}
      <g aria-label="Zone de Stock matière première (-9.00, -0.80)">
        <rect
          x={stockTableRect.x}
          y={stockTableRect.y}
          width={stockTableRect.width}
          height={stockTableRect.height}
          rx={2}
          fill={pal.tableFill}
          stroke="#2563eb"
          strokeWidth={1.6}
        />
        <text
          x={stockCenter.x}
          y={stockTableRect.y + stockTableRect.height + 12}
          textAnchor="middle"
          fontSize={8.8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelPrimary}
        >
          STOCK (-9.0, -0.8)
        </text>
      </g>

      {/* BAS-DROITE (Premier plan Ouest) : Table CAO usine40_expedition_table (-16.60, -0.80) */}
      <g aria-label="Zone d'Expédition produits finis (-16.60, -0.80)">
        <rect
          x={expedTableRect.x}
          y={expedTableRect.y}
          width={expedTableRect.width}
          height={expedTableRect.height}
          rx={2}
          fill={pal.tableFill}
          stroke="#16a34a"
          strokeWidth={1.6}
        />
        <text
          x={expedCenter.x}
          y={expedTableRect.y + expedTableRect.height + 12}
          textAnchor="middle"
          fontSize={8.8}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelPrimary}
        >
          EXPÉDITION (-16.6, -0.8)
        </text>
      </g>

      {/* Graphe de navigation orthogonal sans collision : Couloir Nord <-> bay_center <-> Poste A / Poste B */}
      <g aria-label="Trajectoire PAL TIAGo Couloir Nord et Baie Centrale">
        <path
          d={routeSpine}
          fill="none"
          stroke={pal.selectAccent}
          strokeOpacity={0.5}
          strokeWidth={1.6}
          strokeDasharray="6 4"
        />
        <path
          d={routeBayEntry}
          fill="none"
          stroke={pal.bayText}
          strokeOpacity={0.7}
          strokeWidth={1.8}
          strokeDasharray="5 4"
        />
        <path
          d={routeBayDocks}
          fill="none"
          stroke={snapshot.partLocation === 'tiago' ? pal.selectAccent : pal.bayText}
          strokeWidth={snapshot.partLocation === 'tiago' ? 2.4 : 1.8}
          strokeDasharray="6 4"
        />
        <circle cx={dockASvg.x} cy={dockASvg.y} r={3.5} fill={pal.bayText} />
        <circle cx={bayCenterSvg.x} cy={bayCenterSvg.y} r={4} fill={pal.floorBg} stroke={pal.bayText} strokeWidth={1.5} />
        <circle cx={dockBSvg.x} cy={dockBSvg.y} r={3.5} fill={pal.bayText} />
        <text
          x={bayCenterSvg.x}
          y={bayCenterSvg.y + 13}
          textAnchor="middle"
          fontSize={7.5}
          fontFamily="var(--font-mono)"
          fill={pal.bayText}
        >
          bay_center (-12.80, -3.05)
        </text>
      </g>

      {/* Rendu métrique multi-pièces */}
      <g aria-label="Pièces en cours et expédiées">
        {allWorkpieces.map((wp, idx) => {
          const px = Number(wp.pose?.x ?? NaN);
          const py = Number(wp.pose?.y ?? NaN);
          const pz = Number(wp.pose?.z ?? 0.7);
          if (!Number.isFinite(px) || !Number.isFinite(py) || pz < -0.5) return null;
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
                <circle r={11.5} fill="none" stroke="#dc2626" strokeWidth={1.4} strokeDasharray="3 2" />
              )}
              <g transform={`rotate(${rot.toFixed(1)})`}>
                <rect
                  x={-6}
                  y={-4.8}
                  width={12}
                  height={9.6}
                  rx={1.5}
                  fill={st.fill}
                  stroke={st.stroke}
                  strokeWidth={1.3}
                />
                <line x1={-3} y1={0} x2={3} y2={0} stroke="#0b0d10" strokeWidth={1.2} />
              </g>
              <text
                x={0}
                y={-8}
                textAnchor="middle"
                fontSize={7.8}
                fontWeight={700}
                fontFamily="var(--font-mono)"
                fill={pal.labelPrimary}
              >
                {st.kind === 'nok' ? `!${label}` : st.kind === 'ok' ? `✓${label}` : label}
              </text>
            </g>
          );
        })}
      </g>

      {/* Opérateur collaboratif + anneaux ISO/TS 15066 (2.2 m ralentissement, 1.1 m arrêt) */}
      <g
        transform={`translate(${humanSvg.x.toFixed(1)}, ${humanSvg.y.toFixed(1)})`}
        aria-label="Opérateur collaboratif ISO 15066"
      >
        {humanInZone && (
          <>
            <circle
              r={2.2 * PX_PER_M}
              fill="rgba(224, 168, 46, 0.06)"
              stroke="#eab308"
              strokeWidth={1.2}
              strokeDasharray="5 4"
            />
            <circle
              r={1.1 * PX_PER_M}
              fill="rgba(220, 38, 38, 0.08)"
              stroke="#dc2626"
              strokeWidth={1.4}
              strokeDasharray="4 3"
            />
          </>
        )}
        <rect
          x={-9}
          y={-9}
          width={18}
          height={18}
          rx={2}
          fill={humanInZone ? '#eab308' : pal.tableFill}
          stroke={humanInZone ? '#141517' : pal.tableStroke}
          strokeWidth={1.4}
        />
        <text
          x={0}
          y={3.2}
          textAnchor="middle"
          fontSize={8}
          fontWeight={800}
          fontFamily="var(--font-mono)"
          fill={humanInZone ? '#141517' : pal.labelPrimary}
        >
          OP
        </text>
        <text
          x={13}
          y={3.2}
          fontSize={8}
          fontWeight={600}
          fontFamily="var(--font-mono)"
          fill={humanInZone ? pal.collabText : pal.labelMuted}
        >
          {humanInZone
            ? `OPÉRATEUR (${(snapshot.liveSim?.humanDistanceM ?? 1.5).toFixed(2)} m)`
            : 'OPÉRATEUR HORS ZONE'}
        </text>
      </g>

      {/* Robot mobile manipulateur PAL Robotics TIAGo (PMB-2 DiffDrive + bras 7-DOF + pince parallèle) */}
      <g
        {...interactiveProps('tiago', 'AMR-01 PAL Robotics TIAGo — Liaison exclusive Bloc A vers Bloc B')}
        transform={`translate(${tiagoSvg.x.toFixed(1)}, ${tiagoSvg.y.toFixed(1)})`}
      >
        {(humanInZone || speedScale < 0.99) && (
          <circle
            cx={0}
            cy={0}
            r={26}
            fill="rgba(234, 179, 8, 0.12)"
            stroke="#eab308"
            strokeWidth={1.4}
            strokeDasharray="4 3"
          />
        )}

        <g transform={`rotate(${tiagoHeadingDeg.toFixed(1)})`}>
          <rect x={-7} y={-19} width={14} height={3.8} rx={1} fill="#141517" stroke="#94a3b8" strokeWidth={0.9} />
          <rect x={-7} y={15.2} width={14} height={3.8} rx={1} fill="#141517" stroke="#94a3b8" strokeWidth={0.9} />

          <circle
            cx={0}
            cy={0}
            r={17.5}
            fill="#1e242d"
            stroke={statusStroke(snapshot.tiago.status)}
            strokeWidth={selectedId === 'tiago' ? 2.6 : 2}
          />
          <path d="M -12.5 -9 A 14.5 14.5 0 0 1 8 -11 L 8 11 A 14.5 14.5 0 0 1 -12.5 9 Z" fill="#cbd5e1" opacity={0.92} />

          <path d="M 10.5 -9 A 13.5 13.5 0 0 1 10.5 9" fill="none" stroke="#38bdf8" strokeWidth={2.1} strokeLinecap="round" />
          <polygon points="21,0 14.5,-3.5 14.5,3.5" fill="#38bdf8" />

          <rect x={-9} y={-6} width={10} height={12} rx={1.5} fill="#334155" stroke="#0f172a" strokeWidth={1} />
          <rect x={-4} y={-4} width={5} height={8} rx={1} fill={pal.selectAccent} />

          <polyline
            points={tiagoArmExtended ? '-1,5 14,9 33,0' : '-1,5 8,8 15,2'}
            fill="none"
            stroke="#f8fafc"
            strokeWidth={4}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
          <polyline
            points={tiagoArmExtended ? '-1,5 14,9 33,0' : '-1,5 8,8 15,2'}
            fill="none"
            stroke="#ea580c"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />

          {(() => {
            const gx = tiagoArmExtended ? 33 : 15;
            const jawY = snapshot.tiago.carryingPart ? 4.2 : 5.6;
            const heldStyle = activeWp ? workpieceVisualStyle(activeWp) : { fill: '#0284c7', stroke: '#bae6fd' };
            return (
              <g>
                <line x1={gx} y1={-jawY} x2={gx} y2={jawY} stroke="#e2e8f0" strokeWidth={1.8} />
                <line x1={gx} y1={-jawY} x2={gx + 7.5} y2={-jawY} stroke="#e2e8f0" strokeWidth={1.6} strokeLinecap="round" />
                <line x1={gx} y1={jawY} x2={gx + 7.5} y2={jawY} stroke="#e2e8f0" strokeWidth={1.6} strokeLinecap="round" />
                {snapshot.tiago.carryingPart && (
                  <rect
                    x={gx + 1.5}
                    y={-4}
                    width={8.5}
                    height={8}
                    rx={1}
                    fill={heldStyle.fill}
                    stroke={heldStyle.stroke}
                    strokeWidth={1.2}
                  />
                )}
              </g>
            );
          })()}
        </g>

        <rect
          x={-38}
          y={21}
          width={76}
          height={14}
          rx={1.5}
          fill={pal.tiagoTagBg}
          stroke={pal.slotCalloutStroke}
          strokeWidth={0.9}
        />
        <text
          x={0}
          y={30.8}
          textAnchor="middle"
          fontSize={8.4}
          fontWeight={700}
          fontFamily="var(--font-mono)"
          fill={pal.labelPrimary}
        >
          AMR-01 · TIAGo
        </text>
      </g>

      {/* Cartouche technique inférieur : légende CAO & coordonnées monde Gazebo en direct */}
      <g transform="translate(54, 563)" fontSize={8} fontFamily="var(--font-mono)" fill={pal.labelSecondary}>
        <rect x={0} y={-8} width={8} height={8} rx={1} fill="#2563eb" />
        <text x={11} y={-1}>DZI1·Bleu</text>

        <rect x={68} y={-8} width={8} height={8} rx={1} fill="#16a34a" />
        <text x={79} y={-1}>DZI2·Vert</text>

        <rect x={136} y={-8} width={8} height={8} rx={1} fill="#d97706" />
        <text x={147} y={-1}>DZI3·Sud</text>

        <rect x={200} y={-8} width={8} height={8} rx={1} fill="#dc2626" />
        <text x={211} y={-1}>DZI4</text>

        <rect x={246} y={-7.5} width={7} height={7} rx={1} fill="#eab308" stroke="#0f1115" strokeWidth={0.9} />
        <text x={257} y={-1}>Aig. A1..A4</text>

        <line x1={326} y1={-4} x2={342} y2={-4} stroke={pal.railBypassCasing} strokeWidth={4.5} />
        <line x1={326} y1={-4} x2={342} y2={-4} stroke={pal.railBypassGroove} strokeWidth={1.5} />
        <text x={346} y={-1}>Bypass I</text>

        <text x={802} y={-1} textAnchor="end" fontWeight={600} fill={pal.selectAccent}>
          {activeCoord.label} [X={activeCoord.x.toFixed(2)}m Y={activeCoord.y.toFixed(2)}m
          {typeof activeCoord.yawDeg === 'number' ? ` θ=${activeCoord.yawDeg}°` : ''}]
        </text>
      </g>
    </svg>
  );
};
