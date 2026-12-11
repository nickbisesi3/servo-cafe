// Floor layout in world millimetres (+x = east/right, +y = north/up), matching the
// overhead camera. Positions come from the scene's world-state (table lights) and
// the overhead image.

export type Side = 'A' | 'B';

export interface TableDef {
  id: string; // "A1".."B4"
  side: Side;
  x: number;
  y: number;
  seats: number;
}

const ROWS = [3900, 1300, -1300, -3900];

export const TABLES: TableDef[] = (['A', 'B'] as Side[]).flatMap((side) =>
  ROWS.map((y, i) => ({ id: `${side}${i + 1}`, side, x: side === 'A' ? -2440 : 2440, y, seats: 3 })),
);

export const KITCHEN = {
  prep: { x: -920, y: 594, w: 1840, h: 3130, label: 'Kitchen · clean pass' },
  pass: { x: -920, y: -3618, w: 1840, h: 3080, label: 'Dish return' },
};

export const ENTRANCE = { x: -650, y: -5076, w: 1300, h: 640 };

export const BOUNDS = { minX: -3700, maxX: 3700, minY: -5200, maxY: 5200 };

export interface RobotDef {
  id: Side;
  label: string;
  base: string;
  grippers: string[];
  tray: string; // world-state label
  cups: string[]; // world-state labels
  headCam: string;
  home: { x: number; y: number };
}

export const ROBOTS: RobotDef[] = (['A', 'B'] as Side[]).map((s) => {
  const l = s.toLowerCase();
  return {
    id: s,
    label: `Robot ${s}`,
    base: `tiago-${l}-base`,
    grippers: [`left-gripper-${l}`, `right-gripper-${l}`],
    tray: `cafe/tray_${l}`,
    cups: [1, 2, 3].map((n) => `cafe/cup_${l}${n}`),
    headCam: `head-cam-${l}`,
    home: { x: s === 'A' ? -1500 : 1500, y: 1600 },
  };
});

export const CAMERAS = {
  overhead: 'overhead-cam',
  kitchen: 'scene-cam',
};

/** Part of the overhead image that shows the café (fractions of width/height), before rotating. */
export const OVERHEAD_CROP = { x0: 0.234, x1: 0.766, y0: 0, y1: 1 };

/**
 * Screen layout is rotated 90° clockwise from the world: north (kitchen pass, tables 1)
 * points right and aisle A (west) is on top, so the long café fits a wide panel.
 */
export const toScreen = (p: { x: number; y: number }) => ({ x: p.y, y: p.x });

/** Seat light positions relative to the table centre (from the module's `layout`). */
export function seatPos(t: TableDef, seat: 'north' | 'far' | 'south') {
  const out = t.side === 'A' ? -1 : 1;
  if (seat === 'far') return { x: t.x + out * 700, y: t.y };
  return { x: t.x, y: t.y + (seat === 'north' ? 760 : -760) };
}

/** Human-readable zone for a world position: nearest table, the pass, or an aisle. */
export function zoneOf(p: { x: number; y: number }): string {
  if (Math.abs(p.x) < 1900 && Math.abs(p.y - 1600) < 500) return 'At the clean pass';
  if (Math.abs(p.x) < 1900 && Math.abs(p.y + 1600) < 500) return 'At the dish return';
  let best = TABLES[0];
  let bestD = Infinity;
  for (const t of TABLES) {
    const d = Math.hypot(t.x - p.x, t.y - p.y);
    if (d < bestD) [best, bestD] = [t, d];
  }
  return bestD < 1500 ? `At table ${best.id}` : `Aisle ${p.x < 0 ? 'A' : 'B'}`;
}
