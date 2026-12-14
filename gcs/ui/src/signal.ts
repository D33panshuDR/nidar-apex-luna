// Signal map: grades link samples and groups them into map cells. Pure functions; map.ts draws the result.

export interface SignalSample {
  seq: number; ts_unix_ms: number; vehicle: string; lat_deg: number; lon_deg: number; alt_rel_m: number; distance_m: number;
  rssi_dbm: number | null; loss_pct: number; rtt_ms: number; link: boolean;
}
export interface SignalBand {
  from_m: number; to_m: number; samples: number; link_losses: number; rssi_avg_dbm: number | null;
  rssi_min_dbm: number | null; loss_avg_pct: number; rtt_avg_ms: number;
}
export type SignalMetric = "rssi" | "loss" | "rtt";
export type Grade = "good" | "weak" | "bad" | "lost";

/** Limits between good|weak and weak|bad. Loss and RTT follow the link walk in docs/how-to/field-experiments.md. */
export const LIMITS: Record<SignalMetric, { good: number; weak: number; unit: string; label: string }> = {
  rssi: { good: -65, weak: -75, unit: "dBm", label: "Wi-Fi level" },
  loss: { good: 2, weak: 10, unit: "%", label: "packet loss" },
  rtt: { good: 150, weak: 500, unit: "ms", label: "round trip" },
};

export function metricValue(s: SignalSample, m: SignalMetric): number | null {
  if (m === "rssi") return s.rssi_dbm;
  if (m === "loss") return s.loss_pct;
  return s.rtt_ms < 0 ? null : s.rtt_ms;
}

export function grade(value: number, m: SignalMetric): Grade {
  const { good, weak } = LIMITS[m];
  if (m === "rssi") return value >= good ? "good" : value >= weak ? "weak" : "bad";
  return value <= good ? "good" : value <= weak ? "weak" : "bad";
}

export interface SignalCell { x: number; y: number; grade: Grade; title: string }

/** Averages the samples that fall into the same `size` px square, so the map stays readable (and fast) when a drone
 *  passes a place often. A lost link is never averaged away. Samples without the metric are left out. */
export function signalCells(samples: SignalSample[], m: SignalMetric, project: (lat: number, lon: number) => [number, number], size: number): SignalCell[] {
  const sums = new Map<string, { x: number; y: number; n: number; sum: number; lost: number }>();
  for (const s of samples) {
    const v = metricValue(s, m);
    if (s.link && v === null) continue;
    const [px, py] = project(s.lat_deg, s.lon_deg);
    const cx = Math.floor(px / size), cy = Math.floor(py / size);
    const key = `${cx},${cy}`;
    let c = sums.get(key);
    if (!c) sums.set(key, c = { x: cx * size, y: cy * size, n: 0, sum: 0, lost: 0 });
    if (!s.link) c.lost += 1;
    else {
      c.n += 1;
      c.sum += v!;
    }
  }
  return [...sums.values()].map(({ x, y, n, sum, lost }) => {
    const avg = n ? `${LIMITS[m].label} ${(sum / n).toFixed(0)} ${LIMITS[m].unit} (${n} samples)` : "";
    return { x, y, grade: lost ? "lost" : grade(sum / n, m), title: [lost ? `link lost here ${lost}×` : "", avg].filter(Boolean).join(" · ") };
  });
}

/** Adds newly fetched samples to the ones held, dropping what the core no longer has (cleared, or its limit reached). */
export function mergeSamples(held: SignalSample[], fresh: SignalSample[], firstSeq: number): SignalSample[] {
  if (firstSeq === 0) return [];
  const last = held[held.length - 1]?.seq ?? 0;  // two overlapping fetches may bring the same samples
  return [...held.filter((s) => s.seq >= firstSeq), ...fresh.filter((s) => s.seq > last)];
}
