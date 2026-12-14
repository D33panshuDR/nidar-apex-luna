// Geofence editing: the operator draws the corners on the map, walks them with a drone, or pastes coordinates.
// The core validates (crossing edges, ceiling, airborne drones outside); this file only builds the draft.
import type { Geofence } from "./api";
import type { LatLon } from "./map";

/** Reads one corner per line: `lat, lon`, also with spaces, semicolons or policy.yaml's `- {lat: .., lon: ..}`.
 *  Throws an Error naming the first line it cannot read. */
export function parseCorners(text: string): LatLon[] {
  const out: LatLon[] = [];
  for (const [i, line] of text.split("\n").entries()) {
    if (!line.trim()) continue;
    const nums = line.match(/-?\d+(\.\d+)?/g)?.map(Number) ?? [];
    if (nums.length !== 2 || Math.abs(nums[0]) > 90 || Math.abs(nums[1]) > 180) {
      throw new Error(`line ${i + 1}: expected "lat, lon", got "${line.trim().slice(0, 40)}"`);
    }
    out.push({ lat: nums[0], lon: nums[1] });
  }
  return out;
}

export const cornersText = (pts: LatLon[]): string => pts.map((p) => `${p.lat.toFixed(7)}, ${p.lon.toFixed(7)}`).join("\n");

export interface FenceHooks {
  /** Draft changed (redraw the map). */
  changed: () => void;
  /** Let the operator edit the corners as text; null = cancelled. */
  editText: (text: string) => Promise<string | null>;
  /** Position of the selected drone, if known. */
  drone: () => { callsign: string; pos: LatLon } | null;
  /** Send to the core; resolves to true when it was accepted. */
  apply: (fence: Geofence, save: boolean) => Promise<boolean>;
  error: (msg: string) => void;
}

export class FenceEditor {
  /** Corners being edited, or null when not editing. */
  draft: LatLon[] | null = null;
  private count: HTMLElement;
  private ceiling: HTMLInputElement;
  private save: HTMLInputElement;

  constructor(private bar: HTMLElement, private hooks: FenceHooks) {
    const q = <T extends HTMLElement>(sel: string) => bar.querySelector(sel) as T;
    this.count = q("#fence-count");
    this.ceiling = q<HTMLInputElement>("#fence-alt");
    this.save = q<HTMLInputElement>("#fence-save");
    const on = (sel: string, fn: () => void) => q(sel).addEventListener("click", fn);
    on("#fence-undo", () => this.set((this.draft ?? []).slice(0, -1)));
    on("#fence-clear", () => this.set([]));
    on("#fence-drone", () => {
      const d = this.hooks.drone();
      if (d) this.add(d.pos);
      else this.hooks.error("Select a drone with a GPS position first.");
    });
    on("#fence-text", () => void this.text());
    on("#fence-apply", () => void this.apply());
    on("#fence-cancel", () => this.stop());
  }

  start(current: Geofence | null): void {
    this.ceiling.value = String(current?.max_alt_m ?? 60);
    this.bar.classList.remove("hidden");
    this.set((current?.polygon ?? []).map((v) => ({ lat: v.lat_deg, lon: v.lon_deg })));
  }

  stop(): void {
    this.draft = null;
    this.bar.classList.add("hidden");
    this.hooks.changed();
  }

  add(p: LatLon): void {
    if (this.draft) this.set([...this.draft, p]);
  }

  remove(index: number): void {
    if (this.draft) this.set(this.draft.filter((_, i) => i !== index));
  }

  private set(draft: LatLon[]): void {
    this.draft = draft;
    this.count.textContent = `${draft.length} corner${draft.length === 1 ? "" : "s"}`;
    this.hooks.changed();
  }

  private async text(): Promise<void> {
    const t = await this.hooks.editText(cornersText(this.draft ?? []));
    if (t === null || !this.draft) return;
    try {
      this.set(parseCorners(t));
    } catch (e) {
      this.hooks.error((e as Error).message);
    }
  }

  private async apply(): Promise<void> {
    if (!this.draft) return;
    const fence: Geofence = {
      polygon: this.draft.map((p) => ({ lat_deg: p.lat, lon_deg: p.lon })), max_alt_m: Number(this.ceiling.value),
    };
    if (await this.hooks.apply(fence, this.save.checked)) this.stop();
  }
}
