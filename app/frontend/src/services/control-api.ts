import type {Telemetry} from '../types/control';

export async function getTelemetry(): Promise<Telemetry> {
  const response = await fetch('/telemetry/poses',{cache:'no-store',signal:AbortSignal.timeout(2000)});
  if (!response.ok) throw new Error('HTTP ' + response.status);
  return response.json();
}
