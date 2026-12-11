import { useEffect, useRef, useState } from 'react';
import type { RobotClient } from '@viamrobotics/sdk';
import { CAMERAS, ENTRANCE, KITCHEN, OVERHEAD_CROP, ROBOTS, TABLES, seatPos, toScreen } from '../cafe/layout';
import { SEATS, TABLE_STATUS_LABEL, tableView, type CafeService } from '../cafe/service';
import { useCamera, type RobotLive } from '../hooks/live';
import { Tag } from './ui';

interface Props {
  machine?: RobotClient;
  svc: CafeService;
  robots: RobotLive[];
  selected?: string;
  onSelect: (id: string) => void;
}

export function FloorView({ machine, svc, robots, selected, onSelect }: Props) {
  const [view, setView] = useState<'camera' | 'map'>('camera');
  return (
    <section className="panel floor">
      <header className="panel-head">
        <h2>Floor</h2>
        <div className="seg">
          <button className={view === 'camera' ? 'on' : ''} onClick={() => setView('camera')}>Camera</button>
          <button className={view === 'map' ? 'on' : ''} onClick={() => setView('map')}>Map</button>
        </div>
        <Tag kind="live" />
        <span className="muted small">Kitchen pass → right · Aisle A on top</span>
        <Legend />
      </header>
      <div className="floor-body">
        {view === 'camera' ? (
          <CameraView machine={machine} name={CAMERAS.overhead} rotate crop={OVERHEAD_CROP} />
        ) : (
          <FloorMap svc={svc} robots={robots} selected={selected} onSelect={onSelect} />
        )}
      </div>
    </section>
  );
}

type Crop = { x0: number; x1: number; y0: number; y1: number };

/**
 * Live camera. `rotate` turns the picture 90° clockwise (and `crop` trims it first),
 * drawn on a canvas so it works for both the video stream and still frames.
 * `compact` cameras open larger when clicked.
 */
export function CameraView({ machine, name, compact, rotate, crop, label }: {
  machine?: RobotClient; name: string; compact?: boolean; rotate?: boolean; crop?: Crop; label?: string;
}) {
  const { stream, frameUrl, mode } = useCamera(machine, name);
  const [big, setBig] = useState(false);

  useEffect(() => {
    if (!big) return;
    const onKey = (e: KeyboardEvent) => e.key === 'Escape' && setBig(false);
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [big]);

  const picture = (cls?: string) => (
    <Picture stream={mode === 'video' ? stream : undefined} frameUrl={mode === 'stills' ? frameUrl : undefined}
      rotate={rotate} crop={crop} alt={name} className={cls} />
  );
  const status = mode === 'video' ? 'video' : mode === 'stills' ? '1 fps' : mode;

  return (
    <>
      <div className={`cam ${compact ? 'compact clickable' : ''}`} onClick={compact ? () => setBig(true) : undefined}
        title={compact ? 'Click to enlarge' : undefined}>
        {(mode === 'video' || (mode === 'stills' && frameUrl)) && picture()}
        {(mode === 'connecting' || (mode === 'stills' && !frameUrl)) && <div className="cam-msg">Connecting to {name}…</div>}
        {mode === 'error' && <div className="cam-msg err">Camera {name} unavailable</div>}
        <span className="cam-badge"><Tag kind="live" /> {label ?? name} · {status}</span>
        {compact && <span className="cam-zoom">⤢</span>}
      </div>
      {big && (
        <div className="lightbox" onClick={() => setBig(false)}>
          <div className="lightbox-inner" onClick={(e) => e.stopPropagation()}>
            <header><b>{label ?? name}</b> <span className="muted">· {status}</span><button onClick={() => setBig(false)}>Close ✕</button></header>
            {picture('big')}
          </div>
        </div>
      )}
    </>
  );
}

// Kept rendered (not display:none) so the browser keeps decoding video frames for the canvas.
const HIDDEN = { position: 'absolute', width: 2, height: 2, opacity: 0, pointerEvents: 'none' } as const;

function Picture({ stream, frameUrl, rotate, crop, alt, className }: {
  stream?: MediaStream; frameUrl?: string; rotate?: boolean; crop?: Crop; alt: string; className?: string;
}) {
  const videoRef = useRef<HTMLVideoElement>(null);
  const imgRef = useRef<HTMLImageElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const transformed = rotate || crop;

  useEffect(() => {
    if (videoRef.current && stream) videoRef.current.srcObject = stream;
  }, [stream]);

  useEffect(() => {
    if (!transformed) return;
    let raf = 0;
    const draw = () => {
      const src = (stream ? videoRef.current : imgRef.current) as HTMLVideoElement | HTMLImageElement | null;
      const cv = canvasRef.current;
      const w = src ? ('videoWidth' in src ? src.videoWidth : src.naturalWidth) : 0;
      const h = src ? ('videoHeight' in src ? src.videoHeight : src.naturalHeight) : 0;
      if (src && cv && w && h) {
        const c = crop ?? { x0: 0, x1: 1, y0: 0, y1: 1 };
        const sx = c.x0 * w, sy = c.y0 * h, sw = (c.x1 - c.x0) * w, sh = (c.y1 - c.y0) * h;
        const W = rotate ? sh : sw, H = rotate ? sw : sh;
        if (cv.width !== Math.round(W)) cv.width = Math.round(W);
        if (cv.height !== Math.round(H)) cv.height = Math.round(H);
        const ctx = cv.getContext('2d')!;
        ctx.save();
        if (rotate) { ctx.translate(W, 0); ctx.rotate(Math.PI / 2); }
        ctx.drawImage(src, sx, sy, sw, sh, 0, 0, sw, sh);
        ctx.restore();
      }
      if (stream) raf = requestAnimationFrame(draw);
    };
    if (stream) raf = requestAnimationFrame(draw);
    else if (imgRef.current) {
      imgRef.current.onload = draw;
      if (imgRef.current.complete) draw();
    }
    return () => cancelAnimationFrame(raf);
  }, [stream, frameUrl, rotate, crop, transformed]);

  if (!transformed) {
    return stream
      ? <video ref={videoRef} className={className} autoPlay muted playsInline />
      : <img ref={imgRef} className={className} src={frameUrl} alt={alt} />;
  }
  return (
    <>
      {stream
        ? <video ref={videoRef} autoPlay muted playsInline style={HIDDEN} />
        : <img ref={imgRef} src={frameUrl} alt={alt} style={HIDDEN} />}
      <canvas ref={canvasRef} className={className} />
    </>
  );
}

function FloorMap({ svc, robots, selected, onSelect }: Omit<Props, 'machine'>) {
  // World y (north) → screen x; world x (east) → screen y. viewBox in screen mm.
  const rect = (r: { x: number; y: number; w: number; h: number }) => ({ x: r.y, y: r.x, width: r.h, height: r.w });
  return (
    <svg className="map" viewBox="-5200 -3700 10400 7400" preserveAspectRatio="xMidYMid meet">
      <rect x={-5100} y={-3600} width={10200} height={7200} className="m-wall" rx={80} />
      {Object.values(KITCHEN).map((k) => (
        <g key={k.label}>
          <rect {...rect(k)} className="m-kitchen" rx={60} />
          <text x={k.y + k.h / 2} y={0} className="m-klabel">{k.label}</text>
        </g>
      ))}
      <rect {...rect(ENTRANCE)} className="m-entrance" rx={40} />
      <text x={ENTRANCE.y + ENTRANCE.h / 2} y={0} className="m-klabel" transform={`rotate(-90 ${ENTRANCE.y + ENTRANCE.h / 2} 0)`}>Entrance</text>
      <text x={-4300} y={-1650} className="m-aisle">AISLE A</text>
      <text x={-4300} y={1750} className="m-aisle">AISLE B</text>

      {TABLES.map((t) => {
        const v = tableView(t.id, svc);
        const c = toScreen(t);
        return (
          <g key={t.id} className={`m-table s-${v.status} ${selected === t.id ? 'sel' : ''}`} onClick={() => onSelect(t.id)}>
            <rect x={c.x - 560} y={c.y - 420} width={1120} height={840} rx={100} />
            <text x={c.x} y={c.y - 90} className="m-tid">{t.id}</text>
            <text x={c.x} y={c.y + 140} className="m-tsub">{TABLE_STATUS_LABEL[v.status].split(' · ')[0]}</text>
            {v.guests > 0 && <text x={c.x} y={c.y + 300} className="m-tsub">{v.guests} guest{v.guests > 1 ? 's' : ''}</text>}
            {SEATS.map((s) => {
              const p = toScreen(seatPos(t, s));
              return <circle key={s} cx={p.x} cy={p.y} r={150} className={`m-seat seat-${v.seats[s]}`} />;
            })}
          </g>
        );
      })}

      {ROBOTS.map((def) => {
        const live = robots.find((r) => r.id === def.id);
        const p = toScreen(live?.pos ?? def.home);
        // world heading (deg, CCW from +x) → screen angle (deg, CW from +x): screen = world_y,world_x swap
        const a = live?.heading !== undefined ? ((90 - live.heading) * Math.PI) / 180 : undefined;
        return (
          <g key={def.id} className={`m-robot ${live?.pos ? '' : 'stale'} ${live?.moving ? 'moving' : ''}`}>
            {a !== undefined && (
              <line x1={p.x} y1={p.y} x2={p.x + Math.cos(a) * 520} y2={p.y + Math.sin(a) * 520} className="m-heading" />
            )}
            <circle cx={p.x} cy={p.y} r={300} />
            <text x={p.x} y={p.y + 110} className="m-rid">{def.id}</text>
          </g>
        );
      })}
    </svg>
  );
}

function Legend() {
  return (
    <div className="legend">
      <span><i className="dot seat-empty" />Empty seat</span>
      <span><i className="dot seat-waiting" />Guest waiting</span>
      <span><i className="dot seat-done" />Finished</span>
    </div>
  );
}
