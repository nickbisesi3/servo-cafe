// LIVE data from the Viam machine.
import { useEffect, useRef, useState } from 'react';
import * as VIAM from '@viamrobotics/sdk';
import { connect, getMachineCreds } from '../viam';
import { ROBOTS, zoneOf } from '../cafe/layout';

type MachineStatus = Awaited<ReturnType<VIAM.RobotClient['getMachineStatus']>>;

export interface MachineLive {
  machine?: VIAM.RobotClient;
  conn: string;
  error?: string;
  status?: MachineStatus;
  lastPoll?: Date;
}

/** Connect once; keep machine status fresh every 3 s. */
export function useMachine(): MachineLive {
  const [s, setS] = useState<MachineLive>({ conn: 'starting' });
  useEffect(() => {
    let timer: number | undefined;
    let cancelled = false;
    try {
      const creds = getMachineCreds();
      setS((p) => ({ ...p, conn: 'dialing' }));
      connect(creds)
        .then((machine) => {
          if (cancelled) return;
          setS((p) => ({ ...p, machine, conn: 'connected' }));
          machine.on('connectionstatechange', (e) =>
            setS((p) => ({ ...p, conn: (e as { eventType: string }).eventType })),
          );
          const poll = async () => {
            try {
              const status = await machine.getMachineStatus();
              setS((p) => ({ ...p, status, lastPoll: new Date(), error: undefined }));
            } catch (e) {
              setS((p) => ({ ...p, error: String(e) }));
            }
          };
          poll();
          timer = window.setInterval(poll, 3000);
        })
        .catch((e) => setS((p) => ({ ...p, conn: 'failed', error: `Connect failed: ${e}` })));
    } catch (e) {
      setS((p) => ({ ...p, conn: 'no credentials', error: String(e) }));
    }
    return () => {
      cancelled = true;
      window.clearInterval(timer);
    };
  }, []);
  return s;
}

/**
 * Live camera: try a WebRTC video stream first; if the camera can't stream,
 * fall back to polling still images.
 */
export function useCamera(machine: VIAM.RobotClient | undefined, name: string, pollMs = 1000) {
  const [stream, setStream] = useState<MediaStream>();
  const [frameUrl, setFrameUrl] = useState<string>();
  const [mode, setMode] = useState<'video' | 'stills' | 'connecting' | 'error'>('connecting');

  useEffect(() => {
    if (!machine) return;
    let cancelled = false;
    let timer: number | undefined;
    let lastUrl: string | undefined;
    const sc = new VIAM.StreamClient(machine);

    const pollStills = () => {
      setMode('stills');
      const cam = new VIAM.CameraClient(machine, name);
      const tick = async () => {
        try {
          const { images } = await cam.getImages();
          const img = images[0];
          if (!img || cancelled) return;
          const url = URL.createObjectURL(new Blob([img.image as BlobPart], { type: img.mimeType || 'image/jpeg' }));
          setFrameUrl(url);
          if (lastUrl) URL.revokeObjectURL(lastUrl);
          lastUrl = url;
        } catch {
          setMode('error');
        }
      };
      tick();
      timer = window.setInterval(tick, pollMs);
    };

    sc.getStream(name)
      .then((ms) => {
        if (cancelled) return;
        setStream(ms);
        setMode('video');
      })
      .catch(() => !cancelled && pollStills());

    return () => {
      cancelled = true;
      window.clearInterval(timer);
      if (lastUrl) URL.revokeObjectURL(lastUrl);
      sc.remove(name).catch(() => {});
    };
  }, [machine, name, pollMs]);

  return { stream, frameUrl, mode };
}

export interface Xyz { x: number; y: number; z: number; tilt?: number }

export interface ArmLive {
  joints?: number[]; // degrees
  hand?: Xyz; // end position in the arm's own frame (mm)
  moving?: boolean;
  holding?: boolean; // its gripper
}

export interface RobotLive {
  id: string;
  moving?: boolean;
  holding?: boolean;
  pos?: { x: number; y: number }; // base position from the physics (mm)
  heading?: number; // degrees, 0 = +x (east), counter-clockwise
  speed?: number; // m/s, from successive positions
  distance?: number; // m travelled since the current service started
  torsoLift?: number; // mm
  head?: { pan: number; tilt: number }; // degrees
  arms?: { left: ArmLive; right: ArmLive };
  tray?: Xyz; // world mm, tilt in degrees
  cups?: (Xyz | undefined)[];
  cupsOnTray?: number;
  zone?: string;
  error?: string;
}

/** Find world-state UUIDs for the labels we care about (one scan at startup). */
async function findUuids(ws: VIAM.WorldStateStoreClient, labels: Set<string>) {
  const found = new Map<string, string>();
  const uuids = await ws.listUUIDs();
  for (let i = 0; i < uuids.length && found.size < labels.size; i += 12) {
    const batch = await Promise.all(uuids.slice(i, i + 12).map((u) => ws.getTransform(u).catch(() => undefined)));
    batch.forEach((t, j) => {
      if (t && labels.has(t.referenceFrame)) found.set(t.referenceFrame, uuids[i + j]);
    });
  }
  return found;
}

const tiltOf = (oZ: number) => (Math.acos(Math.max(-1, Math.min(1, oZ))) * 180) / Math.PI;

/**
 * Robot servers: base pose (from the physics), motion, torso, head, both arms and grippers,
 * the tray and its cups (from the world-state store).
 * `serviceRunning` resets the distance counter when a new service starts.
 */
export function useRobots(machine: VIAM.RobotClient | undefined, serviceRunning = false, pollMs = 1000): RobotLive[] {
  const [robots, setRobots] = useState<RobotLive[]>(ROBOTS.map((r) => ({ id: r.id })));
  const uuidsRef = useRef<Map<string, string>>(new Map());
  const trackRef = useRef<Record<string, { last?: { x: number; y: number; t: number }; dist: number }>>(
    Object.fromEntries(ROBOTS.map((r) => [r.id, { dist: 0 }])),
  );

  useEffect(() => {
    if (serviceRunning) for (const t of Object.values(trackRef.current)) t.dist = 0;
  }, [serviceRunning]);

  useEffect(() => {
    if (!machine) return;
    let cancelled = false;
    let timer: number | undefined;
    const ws = new VIAM.WorldStateStoreClient(machine, 'world-state');
    const labels = new Set(ROBOTS.flatMap((r) => [r.tray, ...r.cups]));
    findUuids(ws, labels)
      .then((m) => (uuidsRef.current = m))
      .catch(() => {});

    const pose = async (label: string): Promise<Xyz | undefined> => {
      const u = uuidsRef.current.get(label);
      if (!u) return undefined;
      const t = await ws.getTransform(u);
      const p = t.poseInObserverFrame?.pose;
      return p ? { x: p.x, y: p.y, z: p.z, tilt: tiltOf(p.oZ) } : undefined;
    };
    const safe = <T,>(p: Promise<T>) => p.catch(() => undefined);

    const arm = async (name: string, gripper: string): Promise<ArmLive> => {
      const a = new VIAM.ArmClient(machine, name);
      const [j, e, mv, h] = await Promise.all([
        safe(a.getJointPositions()), safe(a.getEndPosition()), safe(a.isMoving()),
        safe(new VIAM.GripperClient(machine, gripper).isHoldingSomething()),
      ]);
      return { joints: j?.values, hand: e ? { x: e.x, y: e.y, z: e.z } : undefined, moving: mv, holding: h };
    };

    const tick = async () => {
      const next = await Promise.all(
        ROBOTS.map(async (r): Promise<RobotLive> => {
          try {
            const base = new VIAM.BaseClient(machine, r.base);
            const l = r.id.toLowerCase();
            const [moving, truePose, torso, head, left, right, tray, ...cups] = await Promise.all([
              base.isMoving(),
              safe(base.doCommand({ command: 'get_true_pose' })) as Promise<unknown>,
              safe(new VIAM.ArmClient(machine, `torso-${l}`).getJointPositions()),
              safe(new VIAM.ArmClient(machine, `head-${l}`).getJointPositions()),
              arm(`left-arm-${l}`, r.grippers[0]),
              arm(`right-arm-${l}`, r.grippers[1]),
              safe(pose(r.tray)),
              ...r.cups.map((c) => safe(pose(c))),
            ]);
            const tp = (truePose as { pose?: { x: number; y: number; theta: number } } | undefined)?.pose;
            const pos = tp ? { x: tp.x, y: tp.y } : tray;
            const tr = trackRef.current[r.id];
            const now = Date.now();
            let speed: number | undefined;
            if (pos && tr.last) {
              const step = Math.hypot(pos.x - tr.last.x, pos.y - tr.last.y) / 1000;
              if (now > tr.last.t) speed = step / ((now - tr.last.t) / 1000);
              if (step > 0.005) tr.dist += step;
            }
            if (pos) tr.last = { ...pos, t: now };
            const cupsOnTray = tray
              ? cups.filter((c) => c && Math.hypot(c.x - tray.x, c.y - tray.y) < 250 && c.z > tray.z).length
              : undefined;
            return {
              id: r.id, moving, pos, heading: tp?.theta, speed, distance: tr.dist,
              holding: !!(left.holding || right.holding),
              torsoLift: torso?.values[0],
              head: head?.values.length ? { pan: head.values[0], tilt: head.values[1] } : undefined,
              arms: { left, right }, tray, cups, cupsOnTray,
              zone: pos ? zoneOf(pos) : undefined,
            };
          } catch (e) {
            return { id: r.id, error: String(e) };
          }
        }),
      );
      if (!cancelled) setRobots(next);
    };
    tick();
    timer = window.setInterval(tick, pollMs);
    return () => {
      cancelled = true;
      window.clearInterval(timer);
    };
  }, [machine, pollMs]);

  return robots;
}
