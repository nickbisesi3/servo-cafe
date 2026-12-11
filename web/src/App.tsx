import { useEffect, useMemo, useState } from 'react';
import { useMachine, useRobots } from './hooks/live';
import { useCafeService } from './cafe/service';
import { useEventLog } from './cafe/events';
import { FloorView } from './components/FloorView';
import { Alerts, Kitchen, RobotCards, SidePanel, TopBar, buildAlerts } from './components/Panels';
import { EventLog } from './components/Details';

export default function App() {
  const live = useMachine();
  const rawSvc = useCafeService(live.machine);
  const robots = useRobots(live.machine, rawSvc.running);
  const { events, log, clear } = useEventLog(live, robots, rawSvc);
  const [selected, setSelected] = useState<string>();
  const [now, setNow] = useState(() => Date.now());

  // the three buttons, recorded in the event log
  const svc = useMemo(() => ({
    ...rawSvc,
    open: () => { log('you', 'Open café pressed: reset, then run one service'); return rawSvc.open(); },
    close: () => { log('you', 'Close café pressed: reset the café'); return rawSvc.close(); },
    refresh: () => { log('you', 'Status checked'); return rawSvc.refresh(); },
  }), [rawSvc, log]);

  useEffect(() => {
    const t = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(t);
  }, []);

  const alerts = buildAlerts(live, robots, svc);

  return (
    <div className="app">
      <TopBar live={live} svc={svc} alerts={alerts.length} now={now} />
      <main className="grid">
        <FloorView machine={live.machine} svc={svc} robots={robots} selected={selected} onSelect={setSelected} />
        <SidePanel id={selected} svc={svc} robots={robots} onBack={() => setSelected(undefined)} />
        <RobotCards robots={robots} svc={svc} machine={live.machine} />
        <Kitchen svc={svc} machine={live.machine} />
        <EventLog events={events} onClear={clear} />
      </main>
      <Alerts alerts={alerts} />
    </div>
  );
}
