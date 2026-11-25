import React from 'react';
import type { CellSnapshot, EquipmentId, EquipmentStatus } from '../types/cell';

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

function statusStroke(status: EquipmentStatus): string {
  switch (status) {
    case 'active':
      return '#4E93E6';
    case 'ready':
      return '#38B87C';
    case 'warning':
      return '#EBB52A';
    case 'fault':
      return '#E55353';
    case 'standby':
    case 'out_of_scope':
    default:
      return '#526477';
  }
}

function shuttleCoords(cx: number, cy: number, progress: number): { x: number; y: number } {
  const p = ((progress % 1) + 1) % 1;
  if (p <= 0.3) {
    const t = p / 0.3;
    return { x: cx - 76 + t * 152, y: cy + 44 };
  }
  if (p <= 0.5) {
    const t = (p - 0.3) / 0.2;
    const angle = Math.PI / 2 - t * Math.PI;
    return { x: cx + 76 + Math.cos(angle) * 44, y: cy + Math.sin(angle) * 44 };
  }
  if (p <= 0.8) {
    const t = (p - 0.5) / 0.3;
    return { x: cx + 76 - t * 152, y: cy - 44 };
  }
  const t = (p - 0.8) / 0.2;
  const angle = -Math.PI / 2 - t * Math.PI;
  return { x: cx - 76 + Math.cos(angle) * 44, y: cy + Math.sin(angle) * 44 };
}

function yaskawaEffector(
  baseX: number,
  baseY: number,
  target: CellSnapshot['yaskawaA']['poseTarget'],
  zone: 'A' | 'B'
): { x: number; y: number } {
  const dir = zone === 'A' ? 1 : -1;
  switch (target) {
    case 'table':
      return { x: baseX - 54 * dir, y: baseY + 14 };
    case 'station_blue':
      return { x: baseX - 46, y: baseY - 64 };
    case 'station_green':
      return { x: baseX + 46, y: baseY - 64 };
    case 'tiago_handover':
      return { x: baseX + 112 * dir, y: baseY - 18 };
    case 'home':
    default:
      return { x: baseX, y: baseY - 32 };
  }
}

function handleKeySelect(
  event: React.KeyboardEvent,
  id: EquipmentId,
  onSelect: (id: EquipmentId) => void
) {
  if (event.key === 'Enter' || event.key === ' ') {
    event.preventDefault();
    onSelect(id);
  }
}

export const Room315Synoptic: React.FC<Room315SynopticProps> = ({
  snapshot,
  selectedId,
  onSelectEquipment,
}) => {
  const zoneACx = 230;
  const zoneBCx = 710;
  const railCy = 238;
  const yaskawaY = 348;

  const shuttleA = shuttleCoords(zoneACx, railCy, snapshot.montracA.loopProgress);
  const shuttleB = shuttleCoords(zoneBCx, railCy, snapshot.montracB.loopProgress);

  const effA = yaskawaEffector(zoneACx, yaskawaY, snapshot.yaskawaA.poseTarget, 'A');
  const effB = yaskawaEffector(zoneBCx, yaskawaY, snapshot.yaskawaB.poseTarget, 'B');

  const activeWp = snapshot.liveSim?.activeWorkpiece as SimWorkpieceItem | undefined;
  const allWorkpieces = (snapshot.liveSim?.workpieces ?? []) as SimWorkpieceItem[];
  const wpHolder = String(activeWp?.holder ?? '').toLowerCase();
  const partAtStaubli =
    wpHolder === 'staubli1' ||
    wpHolder === 'staubli' ||
    wpHolder === 'staubli_ee' ||
    wpHolder === 'staubli_fixture';
  const qualUpper = String(activeWp?.quality_status ?? '').toUpperCase();
  const wpYawRad = Number(activeWp?.pose?.yaw ?? 0);
  const wpYawDeg = Number.isFinite(wpYawRad) ? (-wpYawRad * 180) / Math.PI : 0;
  const wpIsDefect =
    qualUpper.includes('NON_CONFORM') ||
    qualUpper.includes('NOK') ||
    (Boolean(activeWp?.simulated_defect) && !qualUpper.includes('CONFORMING'));
  const wpIsConforming = qualUpper === 'CONFORMING' || qualUpper === 'OK';
  const partFill = wpIsDefect ? '#E55353' : wpIsConforming ? '#38B87C' : '#4E93E6';

  const stockPartsCount = allWorkpieces.filter((w) => {
    const h = String(w.holder ?? '').toLowerCase();
    const px = Number(w.pose?.x ?? 0);
    const py = Number(w.pose?.y ?? -9);
    return h === 'stock' || (px > -9.6 && py > -1.45);
  }).length;

  const shippedPartsCount = allWorkpieces.filter((w) => {
    const h = String(w.holder ?? '').toLowerCase();
    const st = String(w.stage ?? '').toUpperCase();
    const px = Number(w.pose?.x ?? 0);
    const py = Number(w.pose?.y ?? -9);
    return (
      h === 'expedition' ||
      st.includes('EXPED') ||
      st.includes('SHIPPED') ||
      (px < -16.0 && py > -1.45)
    );
  }).length;

  const partWaitingPosteAOut = allWorkpieces.some((w) => {
    const h = String(w.holder ?? '').toLowerCase();
    return h === 'poste_a_out';
  });
  const partWaitingPosteBIn = allWorkpieces.some((w) => {
    const h = String(w.holder ?? '').toLowerCase();
    return h === 'poste_b_in';
  });

  // Collision-free central collaborative bay kinematics (stock <-> corridor_center <-> bay_center <-> poste_a / poste_b <-> expedition)
  const tiagoPoseSvg = (() => {
    const p = Math.max(0, Math.min(1, snapshot.tiago.corridorProgress));
    const wp = snapshot.liveSim?.tiagoWorldPose;

    if (snapshot.simConnected && wp && typeof wp.x === 'number' && typeof wp.y === 'number') {
      const wx = wp.x;
      const wy = wp.y;
      const wyaw = typeof wp.yaw === 'number' ? wp.yaw : snapshot.tiago.headingRad ?? -Math.PI / 2;
      // Room315Synoptic has Bloc A / Stock on Left (-X_svg), Bloc B / Expéd on Right (+X_svg), North at Top (-Y_svg)
      const headingDeg = (Math.atan2(-Math.sin(wyaw), -Math.cos(wyaw)) * 180) / Math.PI;

      const v = Math.max(0, Math.min(1, (-1.58 - wy) / 1.42));
      const xNorth = Math.max(448, Math.min(492, 470 + ((-12.8 - wx) / 3.8) * 20));
      const xBay = 470 + Math.max(-1.08, Math.min(1.08, (-12.8 - wx) / 1.15)) * 92;
      const x = xNorth * (1 - v) + xBay * v;
      const y = wy > -1.58 ? 88 - Math.min(8, (wy + 1.58) * 16) : 88 + v * 242;
      const dockedBay = wy <= -2.7 && (Math.abs(wx - -11.66) < 0.35 || Math.abs(wx - -13.96) < 0.35);
      return { x, y, headingDeg, armExtended: dockedBay || snapshot.tiago.carryingPart };
    }

    // Orthogonal corridor + central-bay fallback (demo / standalone)
    if (p <= 0.05) {
      return { x: 450, y: 88, headingDeg: -90, armExtended: false };
    }
    if (p < 0.12) {
      const t = (p - 0.05) / 0.07;
      return { x: 450 + t * 20, y: 88, headingDeg: 0, armExtended: false };
    }
    if (p < 0.20) {
      const t = (p - 0.12) / 0.08;
      return { x: 470, y: 88 + t * 242, headingDeg: 90, armExtended: false };
    }
    if (p < 0.25) {
      const t = (p - 0.20) / 0.05;
      return { x: 470 - t * 92, y: 330, headingDeg: 180, armExtended: t > 0.7 };
    }
    if (p <= 0.75) {
      const t = (p - 0.25) / 0.50;
      const x = 378 + t * 184;
      const headingDeg = t < 0.08 ? 180 : 0;
      const armExtended = t < 0.12 || t > 0.88 || snapshot.tiago.carryingPart;
      return { x, y: 330, headingDeg, armExtended };
    }
    if (p < 0.83) {
      const t = (p - 0.75) / 0.08;
      return { x: 562 - t * 92, y: 330, headingDeg: 180, armExtended: false };
    }
    if (p < 0.91) {
      const t = (p - 0.83) / 0.08;
      return { x: 470, y: 330 - t * 242, headingDeg: -90, armExtended: false };
    }
    if (p < 0.95) {
      const t = (p - 0.91) / 0.04;
      return { x: 470 + t * 20, y: 88, headingDeg: 0, armExtended: false };
    }
    return { x: 490, y: 88, headingDeg: -90, armExtended: false };
  })();

  const humanInZone = Boolean(snapshot.liveSim?.humanInCollabZone);
  const speedScale = snapshot.liveSim?.tiagoSpeedScale ?? 1.0;

  const renderCarterWalls = () => (
    <g aria-label="Carters de protection Salle 315 (carter_gauche & carter_droit, baie centrale ouverte)">
      {/* carter_gauche (Bloc A) : murs Nord, Ouest/Extérieur et Sud pleins (Z=2.425m), OUVERT sur la baie centrale y=294..384 */}
      <path
        d="M 426 292 L 426 68 L 46 68 L 46 340 L 38 340 L 38 418 L 426 418 L 426 386"
        fill="none"
        stroke="#64748B"
        strokeWidth={4.2}
        strokeLinejoin="round"
        strokeLinecap="square"
      />
      <path
        d="M 426 292 L 426 68 L 46 68 L 46 340 L 38 340 L 38 418 L 426 418 L 426 386"
        fill="none"
        stroke="#F59E0B"
        strokeWidth={1.3}
        strokeDasharray="8 6"
        opacity={0.75}
      />
      {/* Poteaux d'ouverture baie centrale Poste A */}
      <rect x={422} y={288} width={8} height={8} rx={1.5} fill="#38B87C" stroke="#0E141B" strokeWidth={1} />
      <rect x={422} y={382} width={8} height={8} rx={1.5} fill="#38B87C" stroke="#0E141B" strokeWidth={1} />
      <text x={338} y={63} textAnchor="end" fontSize={8} fontFamily="monospace" fill="#CBD5E1">
        CARTER GAUCHE (2.42m · Nord fermé)
      </text>

      {/* carter_droit (Bloc B) : murs Nord, Est/Extérieur et Sud pleins (Z=2.425m), OUVERT sur la baie centrale y=294..384 */}
      <path
        d="M 514 292 L 514 68 L 894 68 L 894 340 L 902 340 L 902 418 L 514 418 L 514 386"
        fill="none"
        stroke="#64748B"
        strokeWidth={4.2}
        strokeLinejoin="round"
        strokeLinecap="square"
      />
      <path
        d="M 514 292 L 514 68 L 894 68 L 894 340 L 902 340 L 902 418 L 514 418 L 514 386"
        fill="none"
        stroke="#F59E0B"
        strokeWidth={1.3}
        strokeDasharray="8 6"
        opacity={0.75}
      />
      {/* Poteaux d'ouverture baie centrale Poste B */}
      <rect x={510} y={288} width={8} height={8} rx={1.5} fill="#38B87C" stroke="#0E141B" strokeWidth={1} />
      <rect x={510} y={382} width={8} height={8} rx={1.5} fill="#38B87C" stroke="#0E141B" strokeWidth={1} />
      <text x={602} y={63} textAnchor="start" fontSize={8} fontFamily="monospace" fill="#CBD5E1">
        CARTER DROIT (2.42m · Nord fermé)
      </text>
    </g>
  );

  const renderMontracLoop = (
    cx: number,
    zone: 'A' | 'B',
    id: 'montrac_a' | 'montrac_b',
    shuttle: { x: number; y: number },
    shuttleId: string,
    partPresent: boolean,
    status: EquipmentStatus,
    watchdogOk: boolean
  ) => {
    const isSelected = selectedId === id;
    const stroke = statusStroke(status);
    return (
      <g
        role="button"
        tabIndex={0}
        aria-label={`Montrac Bloc ${zone}`}
        onClick={() => onSelectEquipment(id)}
        onKeyDown={(e) => handleKeySelect(e, id, onSelectEquipment)}
        style={{ cursor: 'pointer' }}
      >
        <rect
          x={cx - 134}
          y={railCy - 66}
          width={268}
          height={132}
          rx={6}
          fill={isSelected ? 'rgba(78, 147, 230, 0.09)' : 'transparent'}
          stroke={isSelected ? '#4E93E6' : 'transparent'}
          strokeWidth={isSelected ? 1.8 : 0}
          strokeDasharray={isSelected ? '5 3' : undefined}
        />

        <rect
          x={cx - 120}
          y={railCy - 44}
          width={240}
          height={88}
          rx={44}
          fill="none"
          stroke="#253241"
          strokeWidth={14}
        />
        <line
          x1={cx - 88}
          y1={railCy}
          x2={cx + 88}
          y2={railCy}
          stroke="#253241"
          strokeWidth={10}
        />
        <line
          x1={cx - 88}
          y1={railCy}
          x2={cx + 88}
          y2={railCy}
          stroke="#4F6275"
          strokeWidth={2.5}
        />

        <rect
          x={cx - 120}
          y={railCy - 44}
          width={240}
          height={88}
          rx={44}
          fill="none"
          stroke={status === 'fault' ? '#E55353' : '#657A8F'}
          strokeWidth={3.5}
        />

        <circle cx={cx - 102} cy={railCy} r={5.5} fill="#526477" />
        <circle cx={cx + 102} cy={railCy} r={5.5} fill="#526477" />

        <rect x={cx - 56} y={railCy - 55} width={22} height={10} rx={2} fill="#C94444" />
        <rect x={cx + 34} y={railCy - 55} width={22} height={10} rx={2} fill="#D9A326" />
        <rect x={cx - 56} y={railCy + 44} width={22} height={10} rx={2} fill="#3578CC" />
        <text x={cx - 45} y={railCy + 66} textAnchor="middle" fontSize={10} fill="#99A9BA">
          Bleu
        </text>
        <rect x={cx + 34} y={railCy + 44} width={22} height={10} rx={2} fill="#2A9B68" />
        <text x={cx + 45} y={railCy + 66} textAnchor="middle" fontSize={10} fill="#99A9BA">
          Vert
        </text>

        <g transform={`translate(${shuttle.x}, ${shuttle.y})`}>
          <rect
            x={-16}
            y={-11}
            width={32}
            height={22}
            rx={4}
            fill={status === 'fault' ? '#E55353' : '#EBB52A'}
            stroke="#0E141B"
            strokeWidth={1.6}
          />
          <rect x={-11} y={-7} width={22} height={14} rx={2} fill="#F5CE62" />
          {partPresent && (
            <rect
              x={-6}
              y={-6}
              width={12}
              height={12}
              rx={1.5}
              fill={partFill}
              stroke="#0E141B"
              strokeWidth={1.4}
            />
          )}
          <text x={0} y={-15} textAnchor="middle" fontSize={10} fontWeight={700} fill="#E8EEF5">
            {shuttleId}
          </text>
        </g>

        <text
          x={cx}
          y={railCy + 4}
          textAnchor="middle"
          fontSize={10.5}
          fontWeight={600}
          fill={watchdogOk ? '#99A9BA' : stroke}
        >
          {watchdogOk ? `Boucle locale ${zone}` : `Boucle ${zone} (défaut)`}
        </text>
      </g>
    );
  };

  const renderYaskawa = (
    baseX: number,
    eff: { x: number; y: number },
    zone: 'A' | 'B',
    arm: CellSnapshot['yaskawaA'],
    partOnTable: boolean,
    partOnHandoff: boolean
  ) => {
    const isSelected = selectedId === arm.id;
    const stroke = statusStroke(arm.status);
    const dir = zone === 'A' ? 1 : -1;
    const tablePadX = baseX - 56 * dir;
    const tablePadY = yaskawaY + 12;
    const handoffX = baseX + 112 * dir;
    const handoffY = yaskawaY - 18;
    const tableX = zone === 'A' ? baseX - 90 : baseX - 126;
    const tableW = 216;
    const elbowX = (baseX + eff.x) / 2 + 16 * dir;
    const elbowY = (yaskawaY + eff.y) / 2 + 8;
    const partRot = zone === 'B' ? wpYawDeg : 0;

    return (
      <g
        role="button"
        tabIndex={0}
        aria-label={arm.name}
        onClick={() => onSelectEquipment(arm.id)}
        onKeyDown={(e) => handleKeySelect(e, arm.id, onSelectEquipment)}
        style={{ cursor: 'pointer' }}
      >
        {/* Table Yaskawa avec aile interne vers la baie centrale ouverte */}
        <rect
          x={tableX}
          y={yaskawaY - 24}
          width={tableW}
          height={68}
          rx={4}
          fill="#1A2430"
          stroke={isSelected ? '#4E93E6' : '#324254'}
          strokeWidth={isSelected ? 2 : 1.2}
        />

        <circle
          cx={handoffX}
          cy={handoffY}
          r={8.5}
          fill="rgba(56, 184, 124, 0.16)"
          stroke="#38B87C"
          strokeWidth={1.5}
          strokeDasharray="2 2"
        />
        {partOnHandoff && (
          <rect
            x={handoffX - 6}
            y={handoffY - 5}
            width={12}
            height={10}
            rx={1.5}
            fill={partFill}
            stroke="#E8EEF5"
            strokeWidth={1.2}
          />
        )}
        <text
          x={handoffX}
          y={handoffY - 12}
          textAnchor="middle"
          fontSize={8.2}
          fontFamily="monospace"
          fill="#38B87C"
        >
          {zone === 'A' ? 'poste_a_out' : 'poste_b_in'}
        </text>

        <rect
          x={tablePadX - 15}
          y={tablePadY - 12}
          width={30}
          height={24}
          rx={2}
          fill="#121922"
          stroke="#46596E"
          strokeDasharray="3 2"
        />
        {partOnTable && (
          <g transform={`translate(${tablePadX}, ${tablePadY}) rotate(${partRot.toFixed(1)})`}>
            <rect
              x={-7}
              y={-5}
              width={14}
              height={10}
              rx={1.5}
              fill={partFill}
              stroke="#E8EEF5"
              strokeWidth={1.3}
            />
          </g>
        )}

        <circle cx={baseX} cy={yaskawaY + 8} r={16} fill="#233142" stroke={stroke} strokeWidth={2.4} />
        <circle cx={baseX} cy={yaskawaY + 8} r={6.5} fill="#4E93E6" />

        <line
          x1={baseX}
          y1={yaskawaY + 8}
          x2={elbowX}
          y2={elbowY}
          stroke="#DCE6F2"
          strokeWidth={8}
          strokeLinecap="round"
        />
        <line
          x1={baseX}
          y1={yaskawaY + 8}
          x2={elbowX}
          y2={elbowY}
          stroke="#4E93E6"
          strokeWidth={2.2}
          strokeLinecap="round"
        />

        <line
          x1={elbowX}
          y1={elbowY}
          x2={eff.x}
          y2={eff.y}
          stroke="#DCE6F2"
          strokeWidth={6.5}
          strokeLinecap="round"
        />
        <line
          x1={elbowX}
          y1={elbowY}
          x2={eff.x}
          y2={eff.y}
          stroke="#4E93E6"
          strokeWidth={2}
          strokeLinecap="round"
        />

        <circle cx={elbowX} cy={elbowY} r={5} fill="#4E93E6" stroke="#11171E" strokeWidth={1.5} />
        <circle
          cx={eff.x}
          cy={eff.y}
          r={5.5}
          fill={arm.gripperState === 'holding' ? '#38B87C' : '#99A9BA'}
        />
        {arm.carryingPart && (
          <g transform={`translate(${eff.x}, ${eff.y}) rotate(${partRot.toFixed(1)})`}>
            <rect
              x={-6}
              y={-5}
              width={12}
              height={10}
              rx={1.5}
              fill={partFill}
              stroke="#E8EEF5"
              strokeWidth={1.3}
            />
          </g>
        )}

        <text
          x={baseX}
          y={yaskawaY + 60}
          textAnchor="middle"
          fontSize={11.5}
          fontWeight={600}
          fill={isSelected ? '#4E93E6' : '#E8EEF5'}
        >
          {arm.name}
        </text>
      </g>
    );
  };

  return (
    <svg
      className="synoptic-svg"
      viewBox="0 0 940 445"
      role="img"
      aria-label="Synoptique Salle 315 MFJA — Carters de sécurité, baie centrale ouverte et PAL TIAGo"
    >
      <defs>
        <pattern id="hall-grid-dark" width="24" height="24" patternUnits="userSpaceOnUse">
          <path d="M 24 0 L 0 0 0 24" fill="none" stroke="#18222E" strokeWidth="0.8" />
        </pattern>
      </defs>

      <rect x="8" y="8" width="924" height="429" rx="4" fill="#10161D" stroke="#24303F" strokeWidth="1.2" />
      <rect x="8" y="8" width="924" height="429" rx="4" fill="url(#hall-grid-dark)" />

      {/* Bloc A */}
      <rect
        x="34"
        y="28"
        width="392"
        height="392"
        rx="4"
        fill="rgba(25, 34, 46, 0.55)"
        stroke={snapshot.safety.status === 'estop_triggered' ? '#E55353' : '#2C3B4D'}
        strokeWidth={snapshot.safety.status === 'estop_triggered' ? 2 : 1.2}
      />
      <text x="50" y="50" fontSize="13" fontWeight="700" fill="#E8EEF5">
        Bloc A · Poste A (HC10DT Op1)
      </text>

      {/* Bloc B */}
      <rect
        x="514"
        y="28"
        width="392"
        height="392"
        rx="4"
        fill="rgba(25, 34, 46, 0.45)"
        stroke={snapshot.safety.status === 'estop_triggered' ? '#E55353' : '#2C3B4D'}
        strokeWidth={snapshot.safety.status === 'estop_triggered' ? 2 : 1.2}
      />
      <text x="530" y="50" fontSize="13" fontWeight="700" fill="#E8EEF5">
        Bloc B · Poste B (HC10 Op2, QC ZED 2 &amp; TX2)
      </text>

      {/* Couloir Nord & Baie Centrale Collaborative (3.29 m, aucun convoyeur A <-> B) */}
      <rect
        x="432"
        y="28"
        width="76"
        height="392"
        rx="3"
        fill="rgba(56, 184, 124, 0.06)"
        stroke="#2E4A43"
        strokeDasharray="5 4"
      />
      {/* Extension baie centrale vers les ouvertures internes de carter_gauche & carter_droit */}
      <rect
        x="358"
        y="294"
        width="224"
        height="88"
        rx="4"
        fill="rgba(56, 184, 124, 0.05)"
        stroke="rgba(56, 184, 124, 0.25)"
        strokeDasharray="4 3"
      />
      <text x="470" y="45" textAnchor="middle" fontSize="9.2" fontWeight="700" fill="#38B87C">
        BAIE &amp; COULOIR
      </text>
      <rect x="435" y="52" width="32" height="22" rx="2" fill="#13233D" stroke="#4E93E6" strokeWidth="1" />
      <text x="451" y="63" textAnchor="middle" fontSize="7.2" fontWeight="700" fill="#99C2F7">
        STOCK
      </text>
      {stockPartsCount > 0 && (
        <rect x="446" y="66" width="10" height="6" rx="1" fill="#4E93E6" stroke="#E8EEF5" strokeWidth="0.9" />
      )}
      <rect x="473" y="52" width="32" height="22" rx="2" fill="#102920" stroke="#38B87C" strokeWidth="1" />
      <text x="489" y="63" textAnchor="middle" fontSize="7.2" fontWeight="700" fill="#86EFAC">
        EXPÉD.
      </text>
      {shippedPartsCount >= 1 && (
        <rect x="478" y="66" width="9" height="6" rx="1" fill="#38B87C" stroke="#E8EEF5" strokeWidth="0.9" />
      )}
      {shippedPartsCount >= 2 && (
        <rect x="490" y="66" width="9" height="6" rx="1" fill="#38B87C" stroke="#E8EEF5" strokeWidth="0.9" />
      )}

      <text x="470" y="218" textAnchor="middle" fontSize="8" fontFamily="monospace" fill="#687A8C">
        AUCUN
      </text>
      <text x="470" y="229" textAnchor="middle" fontSize="8" fontFamily="monospace" fill="#687A8C">
        CONVOYEUR
      </text>
      <text x="470" y="240" textAnchor="middle" fontSize="8" fontFamily="monospace" fill="#687A8C">
        A ↔ B
      </text>
      <text x="470" y="284" textAnchor="middle" fontSize="7.8" fontFamily="monospace" fill="#38B87C">
        BAIE CENTRALE (3.29m)
      </text>

      {renderCarterWalls()}

      {/* Caméras ZED 2 A et B */}
      <g
        role="button"
        tabIndex={0}
        aria-label="Caméra ZED 2 Bloc A"
        onClick={() => onSelectEquipment('camera_a')}
        onKeyDown={(e) => handleKeySelect(e, 'camera_a', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
      >
        <polygon
          points="74,126 168,176 168,288"
          fill="rgba(78, 147, 230, 0.08)"
          stroke={selectedId === 'camera_a' ? '#4E93E6' : 'rgba(78, 147, 230, 0.22)'}
          strokeDasharray="3 3"
        />
        <rect x="56" y="116" width="26" height="16" rx="3" fill={selectedId === 'camera_a' ? '#4E93E6' : '#314255'} />
        <text x="56" y="110" fontSize="10" fill="#99A9BA">
          ZED 2 A
        </text>
      </g>

      <g
        role="button"
        tabIndex={0}
        aria-label="Caméra ZED 2 Bloc B"
        onClick={() => onSelectEquipment('camera_b')}
        onKeyDown={(e) => handleKeySelect(e, 'camera_b', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
      >
        <polygon
          points="866,126 772,176 772,288"
          fill="rgba(56, 184, 124, 0.08)"
          stroke={selectedId === 'camera_b' ? '#4E93E6' : 'rgba(56, 184, 124, 0.25)'}
          strokeDasharray="3 3"
        />
        <rect x="858" y="116" width="26" height="16" rx="3" fill={selectedId === 'camera_b' ? '#4E93E6' : '#314255'} />
        <text x="884" y="110" textAnchor="end" fontSize="10" fill="#99A9BA">
          ZED 2 B (QC)
        </text>
      </g>

      {/* KUKA & Stäubli */}
      <g
        role="button"
        tabIndex={0}
        aria-label="KUKA KR6"
        onClick={() => onSelectEquipment('kuka_a')}
        onKeyDown={(e) => handleKeySelect(e, 'kuka_a', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
        opacity={selectedId === 'kuka_a' ? 1 : 0.58}
      >
        <rect
          x={zoneACx - 52}
          y={84}
          width={104}
          height={40}
          rx={3}
          fill="#19232E"
          stroke={selectedId === 'kuka_a' ? '#4E93E6' : '#2E3D4F'}
        />
        <circle cx={zoneACx - 16} cy={104} r={9} fill="#B87635" />
        <line x1={zoneACx - 16} y1={104} x2={zoneACx + 20} y2={104} stroke="#B87635" strokeWidth={5} strokeLinecap="round" />
        <text x={zoneACx} y={138} textAnchor="middle" fontSize="10" fill="#687A8C">
          KUKA KR6
        </text>
      </g>

      <g
        role="button"
        tabIndex={0}
        aria-label="Stäubli TX2"
        onClick={() => onSelectEquipment('staubli_b')}
        onKeyDown={(e) => handleKeySelect(e, 'staubli_b', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
        opacity={snapshot.staubliB.status === 'active' || selectedId === 'staubli_b' ? 1 : 0.78}
      >
        <rect
          x={zoneBCx - 52}
          y={84}
          width={104}
          height={40}
          rx={3}
          fill="#19232E"
          stroke={
            snapshot.staubliB.status === 'active'
              ? '#EBB52A'
              : selectedId === 'staubli_b'
                ? '#4E93E6'
                : '#2E3D4F'
          }
        />
        <circle cx={zoneBCx + 16} cy={104} r={9} fill="#C49E38" />
        <line x1={zoneBCx + 16} y1={104} x2={zoneBCx - 20} y2={104} stroke="#C49E38" strokeWidth={5} strokeLinecap="round" />
        {partAtStaubli && (
          <g transform={`translate(${zoneBCx - 20}, 104) rotate(${wpYawDeg.toFixed(1)})`}>
            <rect
              x={-6}
              y={-5}
              width={12}
              height={10}
              rx={1.5}
              fill={partFill}
              stroke="#E8EEF5"
              strokeWidth={1.3}
            />
          </g>
        )}
        <text x={zoneBCx} y={138} textAnchor="middle" fontSize="10" fill="#99A9BA">
          Stäubli TX2 (Reprise)
        </text>
      </g>

      {renderMontracLoop(
        zoneACx,
        'A',
        'montrac_a',
        shuttleA,
        snapshot.montracA.shuttleId,
        snapshot.montracA.partPresent,
        snapshot.montracA.status,
        snapshot.montracA.watchdogOk
      )}
      {renderMontracLoop(
        zoneBCx,
        'B',
        'montrac_b',
        shuttleB,
        snapshot.montracB.shuttleId,
        snapshot.montracB.partPresent && !partAtStaubli,
        snapshot.montracB.status,
        snapshot.montracB.watchdogOk
      )}

      {renderYaskawa(
        zoneACx,
        effA,
        'A',
        snapshot.yaskawaA,
        snapshot.partLocation === 'table_a' && stockPartsCount === 0 && !partWaitingPosteAOut,
        partWaitingPosteAOut
      )}
      {renderYaskawa(
        zoneBCx,
        effB,
        'B',
        snapshot.yaskawaB,
        snapshot.partLocation === 'table_b' && wpHolder !== 'expedition' && !partWaitingPosteBIn,
        partWaitingPosteBIn
      )}

      {/* Trajectoire orthogonale sans collision carter : Couloir Nord <-> bay_center <-> poste_a / poste_b */}
      <g aria-label="Trajectoire TIAGo baie centrale Bloc A vers Bloc B">
        {/* Dorsale Couloir Nord <-> bay_center (-12.80, -3.05) */}
        <path
          d="M 450 76 L 450 88 L 490 88 L 490 76 M 470 88 L 470 330"
          fill="none"
          stroke="rgba(56, 184, 124, 0.5)"
          strokeWidth="1.6"
          strokeDasharray="4 4"
        />
        {/* Baie centrale : poste_a (-11.66, -2.98) <-> bay_center (-12.80, -3.05) <-> poste_b (-13.96, -3.18) */}
        <path
          d="M 342 330 L 378 330 L 470 330 L 562 330 L 598 330"
          fill="none"
          stroke={snapshot.partLocation === 'tiago' ? '#4E93E6' : '#38B87C'}
          strokeWidth={snapshot.partLocation === 'tiago' ? 2.6 : 1.9}
          strokeDasharray="6 4"
        />
        {/* Points d'accostage baie centrale & bay_center */}
        <circle cx={378} cy={330} r={3.5} fill="#38B87C" />
        <circle cx={470} cy={330} r={4} fill="#10161D" stroke="#38B87C" strokeWidth={1.6} />
        <circle cx={562} cy={330} r={3.5} fill="#38B87C" />
        <text x={470} y={345} textAnchor="middle" fontSize="7.5" fontFamily="monospace" fill="#86EFAC">
          bay_center (-12.80,-3.05)
        </text>
        <rect x="372" y="388" width="196" height="22" rx="3" fill="#132220" stroke="#38B87C" strokeWidth="1" />
        <text x="470" y="403" textAnchor="middle" fontSize="9.2" fontWeight="700" fill="#38B87C">
          LIEN EXCLUSIF A → B : PAL TIAGo
        </text>
      </g>

      {/* Robot mobile manipulateur PAL Robotics TIAGo (base DiffDrive + colonne torso + bras 7-DOF + pince parallèle) */}
      <g
        role="button"
        tabIndex={0}
        aria-label="TIAGo"
        onClick={() => onSelectEquipment('tiago')}
        onKeyDown={(e) => handleKeySelect(e, 'tiago', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
        transform={`translate(${tiagoPoseSvg.x.toFixed(1)}, ${tiagoPoseSvg.y.toFixed(1)})`}
      >
        {(humanInZone || speedScale < 0.99) && (
          <circle
            cx={0}
            cy={0}
            r={31}
            fill="rgba(235, 181, 42, 0.12)"
            stroke="#EBB52A"
            strokeWidth={1.5}
            strokeDasharray="4 3"
          />
        )}

        {/* Silhouette orientée selon le cap réel yaw (/tiago1/cmd_vel + /tiago1/odom) */}
        <g transform={`rotate(${tiagoPoseSvg.headingDeg.toFixed(1)})`}>
          {/* Roues différentielles gauche / droite (PMB-2 DiffDrive) */}
          <rect x={-7} y={-18.5} width={14} height={4} rx={1.5} fill="#0B1016" stroke="#7E92A8" strokeWidth={1} />
          <rect x={-7} y={14.5} width={14} height={4} rx={1.5} fill="#0B1016" stroke="#7E92A8" strokeWidth={1} />

          {/* Base circulaire PAL TIAGo */}
          <circle
            cx={0}
            cy={0}
            r={16.5}
            fill="#19232E"
            stroke={statusStroke(snapshot.tiago.status)}
            strokeWidth={selectedId === 'tiago' ? 2.6 : 1.9}
          />
          {/* Coque supérieure ivoire PAL Robotics */}
          <path d="M -12 -9 A 14 14 0 0 1 8 -11 L 8 11 A 14 14 0 0 1 -12 9 Z" fill="#CBD5E1" opacity={0.9} />

          {/* Fente LiDAR frontal + indicateur de cap */}
          <path d="M 10 -9 A 13 13 0 0 1 10 9" fill="none" stroke="#38BDF8" strokeWidth={2.2} strokeLinecap="round" />
          <polygon points="20,0 14,-3.5 14,3.5" fill="#38BDF8" />

          {/* Colonne torso_lift_link + tête RGB-D */}
          <rect x={-9} y={-6.5} width={10} height={13} rx={2.5} fill="#334155" stroke="#0F172A" strokeWidth={1.1} />
          <rect x={-4} y={-4.5} width={5.5} height={9} rx={1.5} fill="#4E93E6" />

          {/* Bras articulé 7-DOF PAL TIAGo + pince parallèle */}
          <polyline
            points={tiagoPoseSvg.armExtended ? '-1,5 9,8 21,0' : '-1,5 7,8 13,2'}
            fill="none"
            stroke="#F8FAFC"
            strokeWidth={4}
            strokeLinecap="round"
            strokeLinejoin="round"
          />
          <polyline
            points={tiagoPoseSvg.armExtended ? '-1,5 9,8 21,0' : '-1,5 7,8 13,2'}
            fill="none"
            stroke="#EA580C"
            strokeWidth={1.6}
            strokeLinecap="round"
            strokeLinejoin="round"
          />

          {/* Mâchoires parallèles gripper_left_finger / gripper_right_finger */}
          {(() => {
            const gx = tiagoPoseSvg.armExtended ? 21 : 13;
            const jawY = snapshot.tiago.carryingPart ? 4.2 : 5.5;
            return (
              <g>
                <line x1={gx} y1={-jawY} x2={gx} y2={jawY} stroke="#E2E8F0" strokeWidth={2} />
                <line x1={gx} y1={-jawY} x2={gx + 7} y2={-jawY} stroke="#E2E8F0" strokeWidth={1.8} strokeLinecap="round" />
                <line x1={gx} y1={jawY} x2={gx + 7} y2={jawY} stroke="#E2E8F0" strokeWidth={1.8} strokeLinecap="round" />
                {snapshot.tiago.carryingPart && (
                  <rect
                    x={gx + 1}
                    y={-4}
                    width={8.5}
                    height={8}
                    rx={1.3}
                    fill={partFill}
                    stroke="#E8EEF5"
                    strokeWidth={1.2}
                  />
                )}
              </g>
            );
          })()}
        </g>

        <text x={0} y={31} textAnchor="middle" fontSize="10.5" fontWeight="700" fill="#E8EEF5">
          PAL TIAGo
        </text>
      </g>
    </svg>
  );
};
