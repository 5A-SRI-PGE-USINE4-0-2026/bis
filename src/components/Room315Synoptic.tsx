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
      return { x: baseX + 92 * dir, y: baseY - 18 };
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

  const tiagoPos = (() => {
    const p = Math.max(0, Math.min(1, snapshot.tiago.corridorProgress));
    const wp = snapshot.liveSim?.tiagoWorldPose;

    if (snapshot.simConnected && wp && typeof wp.x === 'number' && typeof wp.y === 'number') {
      // North corridor spine (wy = -1.60) vs docked facing Poste A / Poste B (wy = -1.97)
      if (!snapshot.tiago.carryingPart && wp.y > -1.72) {
        const u = Math.max(0, Math.min(1, (-9.0 - wp.x) / 7.6));
        const midArc = Math.sin(u * Math.PI) * 24;
        return { x: 444 + u * 52, y: 94 + midArc };
      }
    }

    if (p <= 0.05) {
      return { x: 444, y: 94 };
    }
    if (p < 0.25) {
      const t = (p - 0.05) / 0.2;
      return { x: 444 + t * (378 - 444), y: 94 + t * (326 - 94) };
    }
    if (p <= 0.75) {
      const t = (p - 0.25) / 0.5;
      return { x: 378 + t * 184, y: 326 };
    }
    if (p < 0.95) {
      const t = (p - 0.75) / 0.2;
      return { x: 562 + t * (496 - 562), y: 326 + t * (94 - 326) };
    }
    return { x: 496, y: 94 };
  })();

  const humanInZone = Boolean(snapshot.liveSim?.humanInCollabZone);
  const speedScale = snapshot.liveSim?.tiagoSpeedScale ?? 1.0;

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
    partOnTable: boolean
  ) => {
    const isSelected = selectedId === arm.id;
    const stroke = statusStroke(arm.status);
    const dir = zone === 'A' ? 1 : -1;
    const tablePadX = baseX - 56 * dir;
    const tablePadY = yaskawaY + 12;
    const handoffX = baseX + 92 * dir;
    const handoffY = yaskawaY - 18;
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
        <rect
          x={baseX - 90}
          y={yaskawaY - 22}
          width={180}
          height={68}
          rx={4}
          fill="#1A2430"
          stroke={isSelected ? '#4E93E6' : '#324254'}
          strokeWidth={isSelected ? 2 : 1.2}
        />

        <circle
          cx={handoffX}
          cy={handoffY}
          r={8}
          fill="rgba(56, 184, 124, 0.14)"
          stroke="#38B87C"
          strokeWidth={1.4}
          strokeDasharray="2 2"
        />
        <text
          x={handoffX}
          y={handoffY - 11}
          textAnchor="middle"
          fontSize={8.5}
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
          y={yaskawaY + 64}
          textAnchor="middle"
          fontSize={12}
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
      aria-label="Synoptique Salle 315 MFJA — Liaison exclusive TIAGo entre Bloc A et Bloc B"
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
      <text x="50" y="52" fontSize="13" fontWeight="700" fill="#E8EEF5">
        Bloc A · Poste A (Assemblage Op1)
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
      <text x="530" y="52" fontSize="13" fontWeight="700" fill="#E8EEF5">
        Bloc B · Poste B (Op2, QC ZED 2 &amp; Reprise TX2)
      </text>

      {/* Couloir central & nord de navigation TIAGo (aucun convoyeur entre Bloc A et Bloc B) */}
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
      <text x="470" y="46" textAnchor="middle" fontSize="9.5" fontWeight="700" fill="#38B87C">
        COULOIR TIAGo
      </text>
      <rect x="435" y="54" width="32" height="22" rx="2" fill="#13233D" stroke="#4E93E6" strokeWidth="1" />
      <text x="451" y="65" textAnchor="middle" fontSize="7.2" fontWeight="700" fill="#99C2F7">
        STOCK
      </text>
      {stockPartsCount > 0 && (
        <rect x="446" y="68" width="10" height="6" rx="1" fill="#4E93E6" stroke="#E8EEF5" strokeWidth="0.9" />
      )}
      <rect x="473" y="54" width="32" height="22" rx="2" fill="#102920" stroke="#38B87C" strokeWidth="1" />
      <text x="489" y="65" textAnchor="middle" fontSize="7.2" fontWeight="700" fill="#86EFAC">
        EXPÉD.
      </text>
      {shippedPartsCount >= 1 && (
        <rect x="478" y="68" width="9" height="6" rx="1" fill="#38B87C" stroke="#E8EEF5" strokeWidth="0.9" />
      )}
      {shippedPartsCount >= 2 && (
        <rect x="490" y="68" width="9" height="6" rx="1" fill="#38B87C" stroke="#E8EEF5" strokeWidth="0.9" />
      )}

      <text x="470" y="236" textAnchor="middle" fontSize="8.5" fontFamily="monospace" fill="#687A8C">
        AUCUN
      </text>
      <text x="470" y="248" textAnchor="middle" fontSize="8.5" fontFamily="monospace" fill="#687A8C">
        CONVOYEUR
      </text>
      <text x="470" y="260" textAnchor="middle" fontSize="8.5" fontFamily="monospace" fill="#687A8C">
        A ↔ B
      </text>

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
          points="70,126 168,176 168,288"
          fill="rgba(78, 147, 230, 0.08)"
          stroke={selectedId === 'camera_a' ? '#4E93E6' : 'rgba(78, 147, 230, 0.22)'}
          strokeDasharray="3 3"
        />
        <rect x="52" y="116" width="26" height="16" rx="3" fill={selectedId === 'camera_a' ? '#4E93E6' : '#314255'} />
        <text x="52" y="110" fontSize="10" fill="#99A9BA">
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
          points="870,126 772,176 772,288"
          fill="rgba(56, 184, 124, 0.08)"
          stroke={selectedId === 'camera_b' ? '#4E93E6' : 'rgba(56, 184, 124, 0.25)'}
          strokeDasharray="3 3"
        />
        <rect x="862" y="116" width="26" height="16" rx="3" fill={selectedId === 'camera_b' ? '#4E93E6' : '#314255'} />
        <text x="888" y="110" textAnchor="end" fontSize="10" fill="#99A9BA">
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
        snapshot.partLocation === 'table_a' && stockPartsCount === 0
      )}
      {renderYaskawa(
        zoneBCx,
        effB,
        'B',
        snapshot.yaskawaB,
        snapshot.partLocation === 'table_b' && wpHolder !== 'expedition'
      )}

      {/* Trajectoire permanente de liaison exclusive Bloc A <-> Bloc B par TIAGo */}
      <g aria-label="Trajectoire TIAGo Bloc A vers Bloc B">
        <path
          d="M 322 330 L 378 326 L 562 326 L 618 330"
          fill="none"
          stroke={snapshot.partLocation === 'tiago' ? '#4E93E6' : '#38B87C'}
          strokeWidth={snapshot.partLocation === 'tiago' ? 2.6 : 1.9}
          strokeDasharray="6 4"
        />
        <path
          d="M 451 78 L 378 326 M 562 326 L 489 78"
          fill="none"
          stroke="rgba(56, 184, 124, 0.35)"
          strokeWidth="1.3"
          strokeDasharray="4 4"
        />
        <rect x="380" y="388" width="180" height="22" rx="3" fill="#132220" stroke="#38B87C" strokeWidth="1" />
        <text x="470" y="403" textAnchor="middle" fontSize="9.5" fontWeight="700" fill="#38B87C">
          LIEN EXCLUSIF A → B : TIAGo
        </text>
      </g>

      {/* Robot mobile collaboratif TIAGo */}
      <g
        role="button"
        tabIndex={0}
        aria-label="TIAGo"
        onClick={() => onSelectEquipment('tiago')}
        onKeyDown={(e) => handleKeySelect(e, 'tiago', onSelectEquipment)}
        style={{ cursor: 'pointer' }}
        transform={`translate(${tiagoPos.x}, ${tiagoPos.y})`}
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
        <circle
          cx={0}
          cy={0}
          r={20}
          fill="#19232E"
          stroke={statusStroke(snapshot.tiago.status)}
          strokeWidth={selectedId === 'tiago' ? 2.6 : 1.8}
        />
        <circle cx={0} cy={-3} r={8} fill="#99A9BA" />
        <rect x={-9} y={7} width={18} height={5} rx={2} fill="#4F6275" />
        {snapshot.tiago.carryingPart && (
          <rect
            x={-6}
            y={-9}
            width={12}
            height={12}
            rx={1.5}
            fill={partFill}
            stroke="#E8EEF5"
            strokeWidth={1.3}
          />
        )}
        <text x={0} y={33} textAnchor="middle" fontSize="11" fontWeight="600" fill="#E8EEF5">
          TIAGo
        </text>
      </g>
    </svg>
  );
};
