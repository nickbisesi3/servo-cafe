import type { RobotClient } from '@viamrobotics/sdk';
import { CAMERAS, ROBOTS, TABLES, zoneOf } from '../cafe/layout';
import {
  SEATS, STAGE_LABEL, TABLE_STATUS_LABEL, tableView,
  type CafeService, type Stage, type WaiterReport,
} from '../cafe/service';
import type { MachineLive, RobotLive } from '../hooks/live';
import { machineStateName } from '../viam';
import { CameraView } from './FloorView';
import { Tag } from './ui';
import { Telemetry } from './Details';

const mmss = (ms: number) => {
  const s = Math.max(0, Math.floor(ms / 1000));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
};

/* ───────────── Top bar ───────────── */

export function TopBar({ live, svc, alerts, now }: { live: MachineLive; svc: CafeService; alerts: number; now: number }) {
  const views = TABLES.map((t) => tableView(t.id, svc));
  const guests = views.reduce((a, v) => a + v.guests, 0);
  const occupied = views.filter((v) => v.guests > 0).length;
  const online = live.conn === 'connected';
  const m = svc.last?.metrics;

  const serviceLabel = svc.busy === 'opening' ? 'Opening…'
    : svc.busy === 'closing' ? 'Closing…'
    : svc.running ? `Open · ${svc.runStartedAt ? mmss(now - svc.runStartedAt) : ''}`
    : 'Closed';

  return (
    <header className="topbar">
      <div className="brand">Servo Cafe <span>Service dashboard</span></div>
      <div className={`pill ${online ? 'ok' : 'bad'}`} title={live.error}>
        <i />{online ? 'Machine online' : `Machine ${live.conn}`}
        {live.status && <small> · {machineStateName(live.status.state)}</small>}
      </div>
      <div className={`pill ${svc.running ? 'busy' : ''}`}><i />Café {serviceLabel}</div>

      <div className="controls">
        <button className="primary" disabled={!svc.ready || svc.running || !!svc.busy} onClick={svc.open}
          title="Reset to the starting state, then run one full service: guests arrive, robots serve and clear">
          Open café
        </button>
        <button className="danger" disabled={!svc.ready || svc.busy === 'closing' || svc.busy === 'opening'}
          onClick={() => {
            if (!svc.running || window.confirm('A service is in progress. Close the café and stop it now?')) svc.close();
          }}
          title="Stop any service and put guests, drinks and robots back to the starting state">
          Close café
        </button>
        <button disabled={!svc.ready || !!svc.busy} onClick={svc.refresh} title="Query café, robots and seats now">
          {svc.busy === 'refreshing' ? 'Checking…' : 'Status'}
        </button>
      </div>

      <div className="kpis">
        <Kpi label="Guests seated" value={guests} />
        <Kpi label="Tables occupied" value={`${occupied}/${TABLES.length}`} />
        <Kpi label="Last service" value={m?.guests_total ? `${m.guests_served}/${m.guests_total} served` : '—'} />
        <Kpi label="Boba spilled" value={m?.boba_spilled ?? '—'} warn={!!m?.boba_spilled} />
        <Kpi label="Alerts" value={alerts} warn={alerts > 0} />
      </div>
      <div className="clock">
        {new Date(now).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' })}
        {svc.checkedAt && <small>checked {svc.checkedAt.toLocaleTimeString([], { minute: '2-digit', second: '2-digit' })}</small>}
      </div>
    </header>
  );
}

function Kpi({ label, value, warn }: { label: string; value: string | number; warn?: boolean }) {
  return (
    <div className={`kpi ${warn ? 'warn' : ''}`}>
      <b>{value}</b>
      <span>{label}</span>
    </div>
  );
}

/* ───────────── Side panel: table detail or service overview ───────────── */

export function SidePanel({ id, svc, robots, onBack }: { id?: string; svc: CafeService; robots: RobotLive[]; onBack: () => void }) {
  if (!id) {
    return (
      <aside className="panel side">
        <header className="panel-head"><h2>Tables</h2><Tag kind="live" /></header>
        <TableList svc={svc} />
        <LastService svc={svc} />
      </aside>
    );
  }
  const v = tableView(id, svc);
  const robot = robots.find((r) => r.id === v.waiter);
  const report = lastReportFor(id, svc);
  return (
    <aside className="panel side">
      <header className="panel-head">
        <button className="link" onClick={onBack}>← All tables</button>
        <h2>Table {id}</h2>
        <Tag kind="live" />
      </header>
      <div className={`status-banner s-${v.status}`}>{TABLE_STATUS_LABEL[v.status]}</div>
      <div className="seats">
        {SEATS.map((s) => (
          <div key={s} className={`seat-chip seat-${v.seats[s]}`}>
            <b>{s}</b>
            <span>{v.seats[s] === 'waiting' ? 'Guest waiting' : v.seats[s] === 'done' ? 'Finished' : 'Empty'}</span>
          </div>
        ))}
      </div>
      <dl className="facts">
        <dt>Guests</dt><dd>{v.guests || '—'}</dd>
        <dt>Server</dt><dd>Robot {v.waiter}{robot?.pos && <small> · {zoneOf(robot.pos)}</small>}</dd>
        <dt>Activity</dt><dd>{v.stage ? STAGE_LABEL[v.stage] : svc.waiters[v.waiter!.toLowerCase()]?.table ? `Busy at ${svc.waiters[v.waiter!.toLowerCase()].table}` : '—'}</dd>
      </dl>
      {report && (
        <div className="order">
          <h3>Last service at this table</h3>
          <ul>
            {Object.entries(report.delivered ?? {}).filter(([, d]) => d.cups > 0 || report.guests?.length).map(([seat, d]) => (
              <li key={seat}>
                {seat}: {report.guests?.includes(seat) ? (d.ok ? '✓ served, full cup' : `✗ ${d.cups} cup(s)${d.boba !== undefined ? `, ${d.boba}/5 boba` : ''}`) : d.cups ? '✗ cup at empty seat' : 'no guest'}
              </li>
            ))}
          </ul>
          {report.error && <p className="err small">{report.error}</p>}
        </div>
      )}
    </aside>
  );
}

function lastReportFor(id: string, svc: CafeService): WaiterReport | undefined {
  const w = svc.last?.metrics.waiters?.[id[0].toLowerCase()];
  return w && w.table?.toUpperCase() === id ? w : undefined;
}

function TableList({ svc }: { svc: CafeService }) {
  return (
    <table className="tlist">
      <tbody>
        {TABLES.map((d) => {
          const v = tableView(d.id, svc);
          return (
            <tr key={d.id}>
              <td>{d.id}</td>
              <td>
                {SEATS.map((s) => <i key={s} className={`dot seat-${v.seats[s]}`} title={s} />)}
              </td>
              <td>{TABLE_STATUS_LABEL[v.status]}</td>
              <td>{v.guests ? `${v.guests}p` : ''}</td>
            </tr>
          );
        })}
      </tbody>
    </table>
  );
}

const CHECK_LABEL: Record<string, string> = {
  order_read_correctly: 'Order read correctly',
  every_guest_served: 'Every guest served',
  no_drink_at_an_empty_seat: 'No drink at empty seat',
  no_boba_spilled: 'No boba spilled',
  tray_stayed_level: 'Tray stayed level',
  table_cleared_to_dish_return: 'Table cleared to dish return',
};

function LastService({ svc }: { svc: CafeService }) {
  const r = svc.last;
  if (svc.running) return <div className="report"><h3>Service in progress</h3><p className="muted">Results appear here when it finishes.</p></div>;
  if (!r) return <div className="report"><h3>Last service</h3><p className="muted">No service yet. Press <b>Open café</b>.</p></div>;
  const m = r.metrics;
  return (
    <div className="report">
      <h3>Last service <span className={`result ${r.passed ? 'pass' : 'fail'}`}>{r.passed ? 'PASS' : 'FAIL'}</span></h3>
      <p className="summary">{r.summary.replace(/^(PASS|FAIL): /, '')}</p>
      <dl className="facts">
        {m.service_time_s !== undefined && <><dt>Service time</dt><dd>{mmss(m.service_time_s * 1000)}</dd></>}
        {m.guests_total !== undefined && <><dt>Guests served</dt><dd>{m.guests_served}/{m.guests_total}</dd></>}
        {m.max_tray_tilt_deg !== undefined && <><dt>Max tray tilt</dt><dd>{m.max_tray_tilt_deg}°</dd></>}
      </dl>
      {m.checks && Object.entries(m.checks).map(([robot, checks]) => (
        <div key={robot} className="checks">
          <b>Robot {robot.toUpperCase()}</b>
          {Object.entries(checks).map(([k, ok]) => (
            <span key={k} className={ok ? 'ok' : 'bad'}>{ok ? '✓' : '✗'} {CHECK_LABEL[k] ?? k}</span>
          ))}
        </div>
      ))}
    </div>
  );
}

/* ───────────── Robot servers ───────────── */

export function RobotCards({ robots, svc, machine }: { robots: RobotLive[]; svc: CafeService; machine?: RobotClient }) {
  return (
    <section className="robots">
      {ROBOTS.map((def) => {
        const r = robots.find((x) => x.id === def.id)!;
        const w = svc.waiters[def.id.toLowerCase()];
        const stage: Stage = w?.stage ?? 'idle';
        return (
          <div key={def.id} className="panel robot">
            <header className="panel-head">
              <h2>{def.label}</h2>
              <Tag kind="live" />
              <span className={`pill small ${r.error || stage === 'failed' ? 'bad' : r.moving ? 'busy' : 'ok'}`}>
                <i />{r.error ? 'Error' : r.moving ? 'Moving' : 'Stopped'}
              </span>
            </header>
            <div className="robot-body">
              <div>
                <div className={`stage stage-${stage}`}>
                  <b>{STAGE_LABEL[stage]}</b>
                  {w?.table && <span> · table {w.table}</span>}
                  {w?.phase && w.phase !== STAGE_LABEL[stage] && <small>{w.phase}</small>}
                </div>
                <dl className="facts">
                  <dt>Location</dt>
                  <dd>{r.pos ? zoneOf(r.pos) : '—'}{r.pos && <span className="muted"> · ({(r.pos.x / 1000).toFixed(2)}, {(r.pos.y / 1000).toFixed(2)}) m</span>}</dd>
                  <dt>Tray</dt><dd>{r.cupsOnTray === undefined ? '—' : `${r.cupsOnTray} of ${def.cups.length} cups`}</dd>
                  <dt>Gripper</dt><dd>{r.holding === undefined ? '—' : r.holding ? 'Holding item' : 'Empty'}</dd>
                </dl>
              </div>
              <CameraView machine={machine} name={def.headCam} label={`${def.label} · head cam`} compact />
            </div>
            <Telemetry r={r} />
            {r.error && <p className="err small">{r.error}</p>}
          </div>
        );
      })}
    </section>
  );
}

/* ───────────── Kitchen / service rail ───────────── */

const RAIL: { label: string; stages: Stage[] }[] = [
  { label: 'Kitchen', stages: ['seating', 'kitchen'] },
  { label: 'Out for delivery', stages: ['pickup', 'delivering', 'blocked', 'working', 'serving'] },
  { label: 'At table', stages: ['drinking'] },
  { label: 'Bussing', stages: ['clearing', 'returning'] },
];

export function Kitchen({ svc, machine }: { svc: CafeService; machine?: RobotClient }) {
  const entries = Object.entries(svc.waiters);
  return (
    <section className="panel kitchen">
      <header className="panel-head">
        <h2>Service flow</h2>
        <Tag kind="live" />
      </header>
      <div className="kitchen-body">
        {RAIL.map((col) => {
          const list = entries.filter(([, w]) => col.stages.includes(w.stage));
          return (
            <div key={col.label} className="kcol">
              <h3>{col.label} <span>{list.length}</span></h3>
              {list.map(([r, w]) => (
                <div key={r} className="ticket">
                  <div className="ticket-head"><b>{w.table ?? '—'}</b><span>Robot {r.toUpperCase()}</span></div>
                  <p className="small">{STAGE_LABEL[w.stage]}{w.cups ? ` · ${w.cups} cup${w.cups > 1 ? 's' : ''}` : ''}</p>
                </div>
              ))}
            </div>
          );
        })}
        <CameraView machine={machine} name={CAMERAS.kitchen} label="Café · scene cam" compact />
      </div>
      {!svc.running && <p className="muted small">Café closed. Tickets appear here while a service runs.</p>}
    </section>
  );
}

/* ───────────── Alerts ───────────── */

export interface Alert { level: 'warn' | 'error'; text: string }

export function buildAlerts(live: MachineLive, robots: RobotLive[], svc: CafeService): Alert[] {
  const out: Alert[] = [];
  if (live.conn !== 'connected') out.push({ level: 'error', text: `Machine ${live.conn}` });
  for (const r of live.status?.resources ?? []) {
    if (r.error) out.push({ level: 'error', text: `${r.name?.name}: ${r.error}` });
  }
  for (const r of robots) if (r.error) out.push({ level: 'error', text: `Robot ${r.id} not responding` });
  if (svc.error) out.push({ level: 'error', text: svc.error });
  for (const [r, w] of Object.entries(svc.waiters)) {
    if (w.stage === 'failed') out.push({ level: 'error', text: `Robot ${r.toUpperCase()} ${w.phase}` });
  }
  if (svc.last && svc.last.passed === false) out.push({ level: 'warn', text: svc.last.summary });
  return out;
}

export function Alerts({ alerts }: { alerts: Alert[] }) {
  return (
    <section className="alerts">
      <b>Alerts</b>
      {alerts.length === 0 && <span className="muted">All clear</span>}
      {alerts.map((a, i) => (
        <span key={i} className={`alert ${a.level}`}>{a.text}</span>
      ))}
    </section>
  );
}
