import * as VIAM from '@viamrobotics/sdk';
import Cookies from 'js-cookie';

/**
 * Where the machine credentials come from:
 *  - Hosted Viam App, or `viam module local-app-testing`:
 *    a cookie named after the machine ID in the URL path (/machine/<id>/...).
 *  - Plain `npm run dev` (fallback): VITE_VIAM_* values in .env.local.
 */
export interface MachineCreds {
  source: 'cookie' | 'env';
  machineId: string;
  host: string;
  credentials: VIAM.Credential;
}

export function getMachineCreds(): MachineCreds {
  // The path segment may be the machine ID or its hostname; Viam sets a cookie under both.
  // If the segment is missing, fall back to any cookie that carries machine credentials.
  const machineId = window.location.pathname.split('/')[2];
  const raw =
    (machineId ? Cookies.get(machineId) : undefined) ??
    Object.values(Cookies.get()).find((v) => v.includes('"credentials"') && v.includes('"hostname"'));
  if (raw) {
    const c = JSON.parse(raw);
    return {
      source: 'cookie',
      machineId: c.machineId ?? machineId,
      host: c.hostname,
      credentials: c.credentials ?? {
        type: 'api-key',
        authEntity: c.apiKey.id,
        payload: c.apiKey.key,
      },
    };
  }

  const env = import.meta.env;
  if (env.VITE_VIAM_HOST && env.VITE_VIAM_API_KEY_ID && env.VITE_VIAM_API_KEY) {
    return {
      source: 'env',
      machineId: env.VITE_VIAM_MACHINE_ID ?? '',
      host: env.VITE_VIAM_HOST,
      credentials: {
        type: 'api-key',
        authEntity: env.VITE_VIAM_API_KEY_ID,
        payload: env.VITE_VIAM_API_KEY,
      },
    };
  }

  throw new Error(
    'No machine credentials. Open the app through `viam module local-app-testing` ' +
      '(http://localhost:8012) or set VITE_VIAM_* in .env.local.',
  );
}

// One client for the whole app: create it once, never in a render or click handler.
let clientPromise: Promise<VIAM.RobotClient> | undefined;

export function connect(creds: MachineCreds): Promise<VIAM.RobotClient> {
  clientPromise ??= VIAM.createRobotClient({
    host: creds.host,
    credentials: creds.credentials,
    signalingAddress: 'https://app.viam.com:443',
    reconnectMaxAttempts: 1000, // must be a positive integer; effectively "keep trying" during service
  }).catch((e) => {
    clientPromise = undefined; // allow a retry
    throw e;
  });
  return clientPromise;
}

export const resourceStateName = (s: number) =>
  VIAM.robotApi.ResourceStatus_State[s] ?? String(s);
export const machineStateName = (s: number) =>
  VIAM.robotApi.GetMachineStatusResponse_State[s] ?? String(s);
