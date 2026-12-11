// Event log for the whole simulation: everything that changes is recorded once, with the
// wall-clock time and the time since the current service started. Kept in localStorage
// (last 3000 events) so a page reload does not lose it.
import { useCallback, useEffect, useRef, useState } from 'react';
import type { MachineLive, RobotLive } from '../hooks/live';
import type { CafeService } from './service';

export type EventSource = 'cafe' | 'robot a' | 'robot b' | 'tables' | 'machine' | 'you';
export type EventLevel = 'info' | 'warn' | 'error';

export interface CafeEvent {
  id: number;
  t: number; // ms epoch
  serviceS?: number; // seconds since the current service started
  source: EventSource;
  level: EventLevel;
  text: string;
}

const KEY = 'servo-cafe-events';
const LIMIT = 3000;

function load(): CafeEvent[] {
  try {
    return JSON.parse(localStorage.getItem(KEY) ?? '[]');
  } catch {
    return [];
  }
}

const SEAT_WORDS: Record<string, string> = {
  waiting: 'guest sat down (light green)',
  done: 'guest finished (light amber)',
  empty: 'seat empty',
};

export function useEventLog(live: MachineLive, robots: RobotLive[], svc: CafeService) {
  const [events, setEvents] = useState<CafeEvent[]>(load);
  const prev = useRef<Map<string, unknown>>(new Map());
  const startRef = useRef<number | undefined>(undefined);
  useEffect(() => {
    startRef.current = svc.runStartedAt;
  }, [svc.runStartedAt]);

  const log = useCallback((source: EventSource, text: string, level: EventLevel = 'info') => {
    setEvents((list) => {
      const t = Date.now();
      const e: CafeEvent = {
        id: (list[list.length - 1]?.id ?? 0) + 1,
        t,
        serviceS: startRef.current ? Math.round((t - startRef.current) / 100) / 10 : undefined,
        source, level, text,
      };
      return [...list, e].slice(-LIMIT);
    });
  }, []);

  /** true if the value changed since last time (the first value seen is not a change). */
  const changed = (key: string, value: unknown): [boolean, unknown] => {
    const had = prev.current.has(key);
    const old = prev.current.get(key);
    prev.current.set(key, value);
    // a reading after "unknown" is a first reading, not a change
    return [had && old !== undefined && value !== undefined && JSON.stringify(old) !== JSON.stringify(value), old];
  };

  useEffect(() => {
    localStorage.setItem(KEY, JSON.stringify(events));
  }, [events]);

  // machine connection + resource errors
  useEffect(() => {
    const quiet = ['starting', 'dialing', 'connecting', 'dialing'].includes(live.conn);
    const [c] = changed('conn', quiet ? prev.current.get('conn') ?? live.conn : live.conn);
    if (!quiet && (c || (live.conn === 'connected' && !prev.current.has('logged-connect')))) {
      prev.current.set('logged-connect', true);
      log('machine', live.conn === 'connected' ? 'Connected to the machine' : `Machine ${live.conn}`, live.conn === 'connected' ? 'info' : 'error');
    }
    for (const r of live.status?.resources ?? []) {
      const name = r.name?.name ?? '?';
      const [ch, old] = changed(`err:${name}`, r.error || '');
      if (ch && r.error) log('machine', `${name}: ${r.error.slice(0, 200)}`, 'error');
      else if (ch && old) log('machine', `${name} recovered`);
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [live.conn, live.status]);

  // service, robot phases, seats, results
  useEffect(() => {
    if (!svc.ready) return;
    const [runCh] = changed('running', svc.running);
    if (runCh && svc.running) log('cafe', 'Service started');
    for (const [r, w] of Object.entries(svc.waiters)) {
      const [ch] = changed(`phase:${r}`, w.phase);
      const first = svc.running && !prev.current.has(`phase-logged:${r}`);
      if (ch || first) {
        prev.current.set(`phase-logged:${r}`, true);
        log(`robot ${r}` as EventSource, w.phase ?? '', w.stage === 'failed' ? 'error' : 'info');
      }
    }
    if (!svc.running) {
      prev.current.delete('phase-logged:a');
      prev.current.delete('phase-logged:b');
    }
    for (const [k, v] of Object.entries(svc.seats)) {
      const [ch, old] = changed(`seat:${k}`, v);
      if (ch) {
        const [table, seat] = k.split('_');
        log('tables', `${table.toUpperCase()} ${seat}: ${SEAT_WORDS[v] ?? v}${v === 'empty' && old === 'done' ? ' · cleared' : ''}`);
      }
    }
    const last = svc.last;
    const [resCh] = changed('last', last ? `${last.summary}|${last.metrics.run_time_s ?? ''}` : null);
    if (resCh && last) {
      const s = last.metrics.service_time_s;
      log('cafe', `Service finished: ${last.summary}${s ? ` (${s} s)` : ''}`, last.passed ? 'info' : 'warn');
    }
    if (svc.error) {
      const [ch] = changed('svc-error', svc.error);
      if (ch) log('cafe', svc.error, 'error');
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [svc.ready, svc.running, svc.waiters, svc.seats, svc.last, svc.error]);

  // robot zones + grippers
  useEffect(() => {
    for (const r of robots) {
      const src = `robot ${r.id.toLowerCase()}` as EventSource;
      const [zc, oldZone] = changed(`zone:${r.id}`, r.zone);
      if (zc && r.zone) log(src, `${oldZone ?? '—'} → ${r.zone}`);
      for (const side of ['left', 'right'] as const) {
        const h = r.arms?.[side].holding;
        const [gc] = changed(`grip:${r.id}:${side}`, h);
        if (gc && h !== undefined) log(src, `${side} gripper ${h ? 'grabbed an item' : 'released'}`);
      }
      const [ec] = changed(`rerr:${r.id}`, r.error ?? '');
      if (ec && r.error) log(src, `not responding: ${r.error.slice(0, 160)}`, 'error');
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [robots]);

  const clear = useCallback(() => {
    setEvents([]);
    setTimeout(() => log('you', 'Event log cleared'), 0);
  }, [log]);

  return { events, log, clear };
}

export function downloadCsv(events: CafeEvent[]) {
  const rows = ['time,service_s,source,level,text', ...events.map((e) =>
    [new Date(e.t).toISOString(), e.serviceS ?? '', e.source, e.level, `"${e.text.replace(/"/g, "'")}"`].join(','))];
  const url = URL.createObjectURL(new Blob([rows.join('\n') + '\n'], { type: 'text/csv' }));
  const a = Object.assign(document.createElement('a'), { href: url, download: 'servo-cafe-events.csv' });
  a.click();
  URL.revokeObjectURL(url);
}
