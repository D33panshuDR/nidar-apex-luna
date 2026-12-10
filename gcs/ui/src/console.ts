// Console tab: a MAVLink command line for one drone (grammar and rules live in rs_core; type `help`).
//
// One line runs at a time. Its output streams in until the core finishes it, or until Stop / Escape (needed for
// `watch`). Output text comes from the core and the vehicles, so it is only ever set via textContent.
import { Channel } from "@tauri-apps/api/core";
import { api, type ConsoleLine, type VehicleInfo } from "./api";

/** Lines kept on screen; older ones are dropped so a long `watch` cannot grow the page without bound. */
export const MAX_LINES = 2000;
/** Commands remembered for the Up/Down keys. */
export const MAX_HISTORY = 100;

/** Commands that only read: they never need the operator's confirmation. */
export function isReadOnly(line: string): boolean {
  const [verb = "", sub = ""] = line.trim().toLowerCase().split(/\s+/);
  return verb === "help" || verb === "?" || verb === "watch" || (verb === "param" && sub === "get");
}

/** Command history with shell-style Up/Down browsing. */
export class History {
  private items: string[] = [];
  private pos = 0;

  add(line: string): void {
    if (line && this.items[this.items.length - 1] !== line) this.items.push(line);
    if (this.items.length > MAX_HISTORY) this.items.shift();
    this.pos = this.items.length;
  }

  /** Older entry (Up), or the oldest when already there. */
  prev(): string | undefined {
    if (this.items.length === 0) return undefined;
    this.pos = Math.max(0, this.pos - 1);
    return this.items[this.pos];
  }

  /** Newer entry (Down); "" past the newest. */
  next(): string {
    this.pos = Math.min(this.items.length, this.pos + 1);
    return this.items[this.pos] ?? "";
  }
}

const KIND_CLASS: Record<ConsoleLine["kind"], string> = {
  INFO: "con-info", RESULT: "con-ok", ERROR: "con-err", MESSAGE: "con-msg", END: "con-info",
};

function clock(ts: number): string {
  return ts ? new Date(ts).toTimeString().slice(0, 8) : "";
}

export class ConsoleView {
  private readonly out: HTMLElement;
  private readonly input: HTMLInputElement;
  private readonly vehicle: HTMLSelectElement;
  private readonly run: HTMLButtonElement;
  private readonly stop: HTMLButtonElement;
  private readonly history = new History();
  private running: number | null = null;
  private starting = false;
  private generation = 0;  // bumped by Stop, so lines still in flight from a stopped run are dropped

  /** `confirm` asks the operator before a command that acts on the drone (only where the profile requires it). */
  constructor(root: HTMLElement, private readonly confirm: (vehicle: string, line: string) => Promise<boolean>) {
    const q = <T extends HTMLElement>(sel: string) => root.querySelector<T>(sel) as T;  // present in index.html
    this.out = q("#console-out");
    this.input = q<HTMLInputElement>("#console-input");
    this.vehicle = q<HTMLSelectElement>("#console-vehicle");
    this.run = q<HTMLButtonElement>("#console-run");
    this.stop = q<HTMLButtonElement>("#console-stop");
    q<HTMLButtonElement>("#console-clear").addEventListener("click", () => this.out.replaceChildren());
    q<HTMLFormElement>("#console-form").addEventListener("submit", (e) => {
      e.preventDefault();
      void this.submit();
    });
    this.stop.addEventListener("click", () => void this.halt());
    this.input.addEventListener("keydown", (e) => {
      if (e.key === "ArrowUp") {
        e.preventDefault();
        const v = this.history.prev();
        if (v !== undefined) this.input.value = v;
      } else if (e.key === "ArrowDown") {
        e.preventDefault();
        this.input.value = this.history.next();
      } else if (e.key === "Escape") {
        void this.halt();
      }
    });
    this.write("INFO", "Pick a drone and type a command; 'help' lists them. Up/Down recalls, Esc stops.", 0);
    this.sync();
  }

  /** Keeps the drone list in step with the fleet; the current choice survives if the drone still exists. */
  setFleet(fleet: VehicleInfo[]): void {
    const keep = this.vehicle.value;
    const opts = fleet.map((v) => {
      const o = document.createElement("option");
      o.value = v.callsign;
      o.textContent = `${v.callsign} (sysid ${v.sysid}, ${v.role})`;
      return o;
    });
    this.vehicle.replaceChildren(...opts);
    if (fleet.some((v) => v.callsign === keep)) this.vehicle.value = keep;
  }

  show(): void {
    this.input.focus();
  }

  private sync(): void {
    const busy = this.running !== null || this.starting;
    this.run.disabled = busy;
    this.stop.disabled = !busy;
    this.vehicle.disabled = busy;
  }

  private write(kind: ConsoleLine["kind"], text: string, ts: number): void {
    const stick = this.out.scrollTop + this.out.clientHeight >= this.out.scrollHeight - 4;
    const row = document.createElement("div");
    row.className = `con-line ${KIND_CLASS[kind]}`;
    const t = document.createElement("span");
    t.className = "con-ts";
    t.textContent = clock(ts);
    const body = document.createElement("span");
    body.textContent = text;
    row.append(t, body);
    this.out.append(row);
    while (this.out.childElementCount > MAX_LINES) this.out.firstElementChild?.remove();
    if (stick) this.out.scrollTop = this.out.scrollHeight;
  }

  private async submit(): Promise<void> {
    const line = this.input.value.trim();
    const vehicle = this.vehicle.value;
    if (!line || this.running !== null || this.starting) return;
    this.history.add(line);
    this.input.value = "";
    this.write("INFO", `${vehicle || "-"}> ${line}`, Date.now());
    this.starting = true;
    this.sync();
    try {
      const confirmed = isReadOnly(line) || (await this.confirm(vehicle, line));
      if (!confirmed) {
        this.write("ERROR", "cancelled", Date.now());
        return;
      }
      const ch = new Channel<ConsoleLine>();
      const gen = ++this.generation;
      let ended = false;  // END can arrive before consoleRun resolves (help, refused lines)
      ch.onmessage = (o) => {
        if (gen !== this.generation) return;
        if (o.kind === "END") {
          ended = true;
          if (o.text) this.write("ERROR", `connection: ${o.text}`, Date.now());
          this.running = null;
          this.sync();
          this.input.focus();
          return;
        }
        this.write(o.kind, o.text, o.ts_unix_ms);
      };
      const id = await api.consoleRun(vehicle, line, confirmed, ch);
      if (!ended) this.running = id;
    } catch (e) {
      this.write("ERROR", String(e), Date.now());
      this.running = null;
    } finally {
      this.starting = false;
      this.sync();
    }
  }

  private async halt(): Promise<void> {
    const id = this.running;
    if (id === null) return;
    this.generation++;
    this.running = null;
    this.sync();
    if (await api.consoleStop(id).catch(() => false)) this.write("INFO", "stopped", Date.now());
  }
}
