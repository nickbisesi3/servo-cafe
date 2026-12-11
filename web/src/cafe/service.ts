// LIVE café service: talks to the `simjam-test` service from the hackathons:servo-cafe module.
//   reset  -> {"reset": true}               scene back to its starting state, seats empty
//   run    -> {"passed","summary","metrics"} one full service (~4 min): guests sit, robots serve, bus, return
//   status -> last run result, or {"running": true, "phase": {a: "...", b: "..."}} while a run is going
//   look   -> {"tables": {...}, "seats": {"a1_north": {"state": "empty"|"waiting"|"done"}, ...}}
import { useCallback, useEffect, useRef, useState } from 'react';
import * as VIAM from '@viamrobotics/sdk';

export const SERVICE_NAME = 'simjam-test';

export type SeatState = 'empty' | 'waiting' | 'done';

export interface WaiterReport {
  table?: string;
  guests?: string[];
  seen_table?: string | null;
  seen_guests?: string[];
  delivered?: Record<string, { cups: number; ok: boolean; boba?: number; tilt_deg?: number }>;
  error?: string | null;
  max_tray_tilt_deg?: number;
  dwell_s?: number;
  final?: { tray_off_target_m: number; tray_tilt_deg: number; cups_on_tray: number; boba_spilled: number };
}

export interface RunResult {
  passed: boolean | null;
  summary: string;
  running?: boolean;
  phase?: Record<string, string>;
  metrics: {
    seed?: number;
    service_time_s?: number;
    run_time_s?: number;
    guests_served?: number;
    guests_total?: number;
    boba_spilled?: number;
    max_tray_tilt_deg?: number;
    checks?: Record<string, Record<string, boolean>>;
    waiters?: Record<string, WaiterReport>;
  };
}

export type Stage =
  | 'idle' | 'seating' | 'kitchen' | 'pickup' | 'delivering' | 'serving'
  | 'drinking' | 'clearing' | 'returning' | 'done' | 'failed' | 'blocked' | 'working';

export const STAGE_LABEL: Record<Stage, string> = {
  idle: 'Idle',
  seating: 'Guests sitting down',
  kitchen: 'Kitchen loading tray',
  pickup: 'Picking up tray',
  delivering: 'Carrying drinks',
  serving: 'Serving drinks',
  drinking: 'Guests drinking',
  clearing: 'Clearing table',
  returning: 'Returning tray',
  done: 'Done',
  failed: 'Failed',
  blocked: 'Waiting · aisle blocked',
  working: 'Working',
};

export function stageOf(phase: string | undefined): Stage {
  if (!phase) return 'idle';
  if (phase.startsWith('failed')) return 'failed';
  if (phase.includes('blocked')) return 'blocked';
  if (phase === 'done') return 'done';
  if (phase.includes('sit down')) return 'seating';
  if (phase.startsWith('kitchen loads')) return 'kitchen';
  if (phase.startsWith('picking up')) return 'pickup';
  if (phase.startsWith('carrying')) return 'delivering';
  if (phase.startsWith('serving')) return 'serving';
  if (phase.includes('drinking')) return 'drinking';
  if (phase.startsWith('clearing')) return 'clearing';
  if (phase.includes('dish return')) return 'returning';
  return 'working';
}

export interface WaiterLive {
  phase?: string;
  stage: Stage;
  table?: string; // table this waiter is working, upper-case ("A3")
  cups?: number;
}

export interface CafeService {
  ready: boolean;
  running: boolean;
  busy?: 'opening' | 'closing' | 'refreshing';
  runStartedAt?: number;
  seats: Record<string, SeatState>; // "a1_north" -> state
  waiters: Record<string, WaiterLive>; // "a" | "b"
  last?: RunResult;
  checkedAt?: Date;
  error?: string;
  open: () => Promise<void>;
  close: () => Promise<void>;
  refresh: () => Promise<void>;
}

const RUN_TIMEOUT_MS = 10 * 60_000; // run takes ~4 min; the module's own limit is 420 s

export function useCafeService(machine: VIAM.RobotClient | undefined, pollMs = 2000): CafeService {
  const [state, setState] = useState<Omit<CafeService, 'open' | 'close' | 'refresh'>>({
    ready: false, running: false, seats: {}, waiters: {},
  });
  const svc = useRef<VIAM.GenericServiceClient>(undefined);
  const tableOf = useRef<Record<string, string>>({});
  const cupsOf = useRef<Record<string, number>>({});

  const poll = useCallback(async () => {
    const s = svc.current;
    if (!s) return;
    try {
      const [status, look] = (await Promise.all([
        s.doCommand({ command: 'status' }),
        s.doCommand({ command: 'look' }),
      ])) as unknown as [RunResult, { seats: Record<string, { state: SeatState }> }];

      const seats: Record<string, SeatState> = {};
      for (const [k, v] of Object.entries(look.seats ?? {})) seats[k] = v.state;

      const waiters: Record<string, WaiterLive> = {};
      for (const [r, phase] of Object.entries(status.phase ?? {})) {
        if (!tableOf.current[r]) {
          // joined mid-run: the one lit table on this robot's side
          const lit = [...new Set(Object.entries(seats).filter(([k, v]) => v !== 'empty' && k.startsWith(r)).map(([k]) => k.split('_')[0]))];
          if (lit.length === 1) tableOf.current[r] = lit[0].toUpperCase();
        }
        const t = /table (\w\d)/.exec(phase)?.[1];
        if (t) tableOf.current[r] = t.toUpperCase();
        const c = /loads (\d) cup/.exec(phase)?.[1];
        if (c) cupsOf.current[r] = +c;
        waiters[r] = { phase, stage: stageOf(phase), table: tableOf.current[r], cups: cupsOf.current[r] };
      }
      const running = !!status.running;
      setState((p) => ({
        ...p,
        ready: true,
        running,
        runStartedAt: running ? (p.runStartedAt ?? Date.now()) : undefined,
        seats,
        waiters: running ? waiters : {},
        last: running ? p.last : status.passed === null && status.summary === 'no run yet' ? undefined : status,
        checkedAt: new Date(),
        error: undefined,
      }));
    } catch (e) {
      setState((p) => ({ ...p, error: `Café service: ${e}` }));
    }
  }, []);

  useEffect(() => {
    if (!machine) return;
    svc.current = new VIAM.GenericServiceClient(machine, SERVICE_NAME);
    poll();
    const t = window.setInterval(poll, pollMs);
    return () => window.clearInterval(t);
  }, [machine, poll, pollMs]);

  /** Open café: start from the initial scene, then run one full service. */
  const open = useCallback(async () => {
    const s = svc.current;
    if (!s) return;
    tableOf.current = {};
    cupsOf.current = {};
    setState((p) => ({ ...p, busy: 'opening', error: undefined }));
    try {
      await s.doCommand({ command: 'reset' });
      setState((p) => ({ ...p, busy: undefined, running: true, runStartedAt: Date.now(), last: undefined }));
      const result = (await s.doCommand({ command: 'run' }, { timeoutMs: RUN_TIMEOUT_MS })) as unknown as RunResult;
      setState((p) => ({ ...p, running: false, runStartedAt: undefined, last: result, waiters: {} }));
    } catch (e) {
      setState((p) => ({ ...p, busy: undefined, error: `Open café failed: ${e}` }));
    }
    poll();
  }, [poll]);

  /** Close café: stop any service and put everyone and everything back. */
  const close = useCallback(async () => {
    const s = svc.current;
    if (!s) return;
    setState((p) => ({ ...p, busy: 'closing', error: undefined }));
    try {
      await s.doCommand({ command: 'reset' });
      setState((p) => ({ ...p, busy: undefined, running: false, runStartedAt: undefined, waiters: {} }));
    } catch (e) {
      setState((p) => ({ ...p, busy: undefined, error: `Close café failed: ${e}` }));
    }
    poll();
  }, [poll]);

  const refresh = useCallback(async () => {
    setState((p) => ({ ...p, busy: p.busy ?? 'refreshing' }));
    await poll();
    setState((p) => ({ ...p, busy: p.busy === 'refreshing' ? undefined : p.busy }));
  }, [poll]);

  return { ...state, open, close, refresh };
}

/* ── derived table view ── */

export type TableStatus = 'empty' | 'waiting' | 'delivering' | 'drinking' | 'done' | 'clearing';

export const TABLE_STATUS_LABEL: Record<TableStatus, string> = {
  empty: 'Open',
  waiting: 'Waiting for drinks',
  delivering: 'Drinks on the way',
  drinking: 'Drinking',
  done: 'Finished · needs clearing',
  clearing: 'Being cleared',
};

export const SEATS = ['north', 'far', 'south'] as const;

export interface TableView {
  id: string;
  status: TableStatus;
  seats: Record<(typeof SEATS)[number], SeatState>;
  guests: number;
  waiter?: string;
  stage?: Stage;
}

export function tableView(id: string, svc: CafeService): TableView {
  const key = id.toLowerCase();
  const seats = Object.fromEntries(SEATS.map((s) => [s, svc.seats[`${key}_${s}`] ?? 'empty'])) as TableView['seats'];
  const lit = Object.values(seats);
  const guests = lit.filter((s) => s !== 'empty').length;
  const r = id[0].toLowerCase();
  const w = svc.waiters[r];
  const mine = w && w.table === id ? w : undefined;
  let status: TableStatus = lit.includes('done') ? 'done' : guests ? 'waiting' : 'empty';
  if (mine && status === 'waiting') {
    if (['kitchen', 'pickup', 'delivering', 'blocked', 'working'].includes(mine.stage)) status = 'delivering';
    if (['serving', 'drinking'].includes(mine.stage)) status = 'drinking';
  }
  if (mine && mine.stage === 'clearing') status = 'clearing';
  return { id, status, seats, guests, waiter: r.toUpperCase(), stage: mine?.stage };
}
