import { useState } from 'react';
import type { ArmLive, RobotLive } from '../hooks/live';
import { downloadCsv, type CafeEvent } from '../cafe/events';
import { Tag } from './ui';

const m = (mm?: number) => (mm === undefined ? '—' : (mm / 1000).toFixed(2));
const n = (v: number | undefined, d = 0, u = '') => (v === undefined ? '—' : `${v.toFixed(d)}${u}`);
const YesNo = ({ v, yes, no }: { v?: boolean; yes: string; no: string }) =>
  v === undefined ? <>—</> : v ? <span className="yes">{yes}</span> : <span className="no">{no}</span>;

/* ───────────── Robot telemetry ───────────── */

export function Telemetry({ r }: { r: RobotLive }) {
  const arm = (side: 'left' | 'right', a?: ArmLive) => (
    <>
      <dt>{side} hand</dt>
      <dd>{a?.hand ? `x ${a.hand.x.toFixed(0)} · y ${a.hand.y.toFixed(0)} · z ${a.hand.z.toFixed(0)} mm` : '—'} {a?.moving && <span className="yes">moving</span>}</dd>
      <dt>{side} joints</dt>
      <dd>{a?.joints ? `${a.joints.map((v) => v.toFixed(0)).join(' / ')}°` : '—'}</dd>
      <dt>{side} gripper</dt>
      <dd><YesNo v={a?.holding} yes="holding" no="empty" /></dd>
    </>
  );
  return (
    <div className="tele">
      <section>
        <h4>Base</h4>
        <dl>
          <dt>Position</dt><dd>x {m(r.pos?.x)} · y {m(r.pos?.y)} m</dd>
          <dt>Heading</dt><dd>{n(r.heading, 1, '°')}</dd>
          <dt>Speed</dt><dd>{n(r.speed, 2, ' m/s')}</dd>
          <dt>Moving</dt><dd><YesNo v={r.moving} yes="yes" no="no" /></dd>
          <dt>Distance</dt><dd>{n(r.distance, 1, ' m')} <span className="muted">this service</span></dd>
        </dl>
      </section>
      <section>
        <h4>Body</h4>
        <dl>
          <dt>Torso lift</dt><dd>{n(r.torsoLift, 0, ' mm')}</dd>
          <dt>Head</dt><dd>{r.head ? `pan ${n(r.head.pan, 1, '°')} · tilt ${n(r.head.tilt, 1, '°')}` : '—'}</dd>
        </dl>
      </section>
      <section className="wide">
        <h4>Arms &amp; grippers <span className="muted lc">(hand position in the arm's own frame)</span></h4>
        <dl>{arm('left', r.arms?.left)}{arm('right', r.arms?.right)}</dl>
      </section>
      <section className="wide">
        <h4>Tray &amp; drinks</h4>
        <dl>
          <dt>Tray</dt>
          <dd>{r.tray ? `x ${m(r.tray.x)} · y ${m(r.tray.y)} · height ${m(r.tray.z)} m · tilt ${n(r.tray.tilt, 1, '°')}` : '—'}</dd>
          {(r.cups ?? []).map((c, i) => (
            <span key={i} style={{ display: 'contents' }}>
              <dt>Cup {i + 1}</dt>
              <dd>{c ? `x ${m(c.x)} · y ${m(c.y)} · height ${m(c.z)} m · tilt ${n(c.tilt, 1, '°')}` : '—'}</dd>
            </span>
          ))}
        </dl>
      </section>
    </div>
  );
}

/* ───────────── Event log ───────────── */

const FILTERS: [string, string][] = [
  ['all', 'All'], ['cafe', 'Café'], ['robot a', 'Robot A'], ['robot b', 'Robot B'],
  ['tables', 'Tables'], ['machine', 'Machine'], ['you', 'You'], ['problems', 'Problems'],
];

const mmss = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;

export function EventLog({ events, onClear }: { events: CafeEvent[]; onClear: () => void }) {
  const [filter, setFilter] = useState('all');
  const [paused, setPaused] = useState<CafeEvent[] | null>(null);
  const shown = (paused ?? events).filter((e) =>
    filter === 'all' || (filter === 'problems' ? e.level !== 'info' : e.source === filter));
  return (
    <section className="panel log">
      <header className="panel-head">
        <h2>Event log</h2>
        <Tag kind="live" />
        <span className="muted small">{shown.length} of {events.length} events{paused ? ' · paused' : ''}</span>
        <div className="logbar">
          {FILTERS.map(([k, l]) => (
            <button key={k} className={filter === k ? 'on' : ''} onClick={() => setFilter(k)}>{l}</button>
          ))}
        </div>
        <div className="logbar tight">
          <button onClick={() => setPaused(paused ? null : events)}>{paused ? 'Resume' : 'Pause'}</button>
          <button onClick={() => downloadCsv(events)}>Download CSV</button>
          <button onClick={() => window.confirm('Clear the event log?') && onClear()}>Clear</button>
        </div>
      </header>
      <div className="logbox">
        <table>
          <tbody>
            {shown.slice(-500).reverse().map((e) => (
              <tr key={e.id} className={e.level}>
                <td className="t">{new Date(e.t).toLocaleTimeString()}</td>
                <td className="t">{e.serviceS !== undefined ? `+${mmss(e.serviceS)}` : ''}</td>
                <td className="src">{e.source}</td>
                <td>{e.text}</td>
              </tr>
            ))}
            {shown.length === 0 && <tr><td className="t">No events yet.</td></tr>}
          </tbody>
        </table>
      </div>
    </section>
  );
}
