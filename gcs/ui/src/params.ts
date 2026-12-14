// Parameters tab: read a drone's parameters, search and edit them, compare with a preset or a .param file, write the
// changes. The core refuses writes while the drone is armed and verifies each one.
import { api, type Ack, describeError, type RsEvent, type VehicleInfo } from "./api";
import { formatValue, ParamEdits } from "./param-edit";

/** Rows on screen at once; a drone has well over a thousand parameters. */
const MAX_ROWS = 300;

export interface ParamHooks {
  /** Ask where the profile wants a confirmation; resolves to false on cancel. */
  confirm: (message: string) => Promise<boolean>;
  askName: () => Promise<string | null>;
  toast: (text: string, kind: "ok" | "bad" | "", sub?: string) => void;
  /** Send a command and report its outcome event. */
  send: (label: string, call: () => Promise<Ack>, outcomeS?: number) => Promise<void>;
}

function cell(text: string, cls = ""): HTMLTableCellElement {
  const td = document.createElement("td");
  td.textContent = text;
  td.className = cls;
  return td;
}

export class ParamsView {
  private readonly hooks: ParamHooks;
  private readonly edits = new ParamEdits();
  private readonly vehicle: HTMLSelectElement;
  private readonly preset: HTMLSelectElement;
  private readonly search: HTMLInputElement;
  private readonly changed: HTMLInputElement;
  private readonly file: HTMLInputElement;
  private readonly body: HTMLElement;
  private readonly status: HTMLElement;
  private readonly log: HTMLElement;
  private readonly writeBtn: HTMLButtonElement;
  private readonly readBtn: HTMLButtonElement;
  private shown = false;
  private polling = false;

  constructor(root: HTMLElement, hooks: ParamHooks) {
    const q = <T extends HTMLElement>(sel: string) => root.querySelector<T>(sel) as T;  // present in index.html
    this.hooks = hooks;
    this.vehicle = q("#param-vehicle");
    this.preset = q("#param-preset");
    this.search = q("#param-search");
    this.changed = q("#param-changed");
    this.file = q("#param-file");
    this.body = q("#param-rows");
    this.status = q("#param-status");
    this.log = q("#param-log");
    this.writeBtn = q("#param-write");
    this.readBtn = q("#param-read");
    this.vehicle.addEventListener("change", () => this.switched());
    this.search.addEventListener("input", () => this.render());
    this.changed.addEventListener("change", () => this.render());
    this.readBtn.addEventListener("click", () => void this.read());
    this.writeBtn.addEventListener("click", () => void this.write());
    q("#param-clear").addEventListener("click", () => {
      this.edits.clear();
      this.render();
    });
    q("#param-compare").addEventListener("click", () => {
      if (this.preset.value) void this.compare({ preset: this.preset.value }, `preset ${this.preset.value}`);
    });
    q("#param-open").addEventListener("click", () => this.file.click());
    this.file.addEventListener("change", async () => {
      const f = this.file.files?.[0];
      this.file.value = "";  // so the same file can be opened again
      if (f) await this.compare({ text: await f.text() }, f.name);
    });
    q("#param-save").addEventListener("click", () => void this.savePreset());
    q("#param-reboot").addEventListener("click", () => void this.reboot());
  }

  setFleet(fleet: VehicleInfo[]): void {
    const keep = this.vehicle.value;
    this.vehicle.replaceChildren(...fleet.map((v) => new Option(`${v.callsign} (sysid ${v.sysid})`, v.callsign)));
    if (fleet.some((v) => v.callsign === keep)) this.vehicle.value = keep;
    else this.switched();
  }

  show(): void {
    this.shown = true;
    void this.refresh(true);
    void this.loadPresets();
    this.search.focus();
  }
  hide(): void { this.shown = false; }

  /** Written parameters come back as ParamSet events, from any client of the core. */
  onEvent(e: RsEvent): void {
    if (e.type !== "ParamSet" && e.type !== "ParamsApplied") return;
    const d = JSON.parse(e.details_json || "{}") as { name: string; value: number; old_value?: number; applied: number; failed: Array<{ name: string; error: string }> };
    if (e.type === "ParamsApplied") {
      const why = d.failed.slice(0, 4).map((f) => `${f.name}: ${f.error}`).join(" | ");
      this.hooks.toast(e.message, d.failed.length ? "bad" : "ok", d.failed.length ? why : "some parameters need a restart of the autopilot");
      return;
    }
    const li = document.createElement("li");
    const old = d.old_value === undefined ? "?" : formatValue(d.old_value);
    li.textContent = `${new Date(e.ts_unix_ms).toTimeString().slice(0, 8)} ${e.vehicle} ${d.name} ${old} → ${formatValue(d.value)} (${e.actor})`;
    this.log.prepend(li);
    if (e.vehicle === this.vehicle.value) {
      this.edits.written(d.name, d.value);
      if (this.shown && !this.body.contains(document.activeElement)) this.render();
      else this.sync();
    }
  }
  /** The core replays its events after a reconnect. */
  resetLog(): void { this.log.replaceChildren(); }

  private switched(): void {
    this.edits.clear();
    this.edits.load([]);
    this.render();
    if (this.shown) void this.refresh(true);
  }

  private async read(): Promise<void> {
    const v = this.vehicle.value;
    await this.hooks.send(`${v} read parameters`, () => api.fetchParams(v), 180);
    await this.refresh(false);
  }

  /** Follow a running read, then take the values. */
  private async refresh(values: boolean): Promise<void> {
    if (this.polling) return;
    this.polling = true;
    try {
      for (;;) {
        const v = this.vehicle.value;
        if (!v) return;
        const l = await api.listParams(v, values);
        if (v !== this.vehicle.value) continue;
        if (!l.ok) { this.status.textContent = describeError(l.error); return; }
        this.readBtn.disabled = l.state === "LOADING";
        if (l.state === "LOADING") {
          this.status.textContent = `reading… ${l.received} of ${l.expected || "?"}`;
          values = false;
          await new Promise((r) => setTimeout(r, 500));
          continue;
        }
        if (l.state === "READY" && !values) { values = true; continue; }
        this.status.textContent = l.state === "NONE" ? l.last_error || "not read yet: press Read from drone"
          : `${l.received < l.expected ? `INCOMPLETE: ${l.received} of ${l.expected}` : `${l.received} parameters`} · read ${Math.round(l.age_s / 60)} min ago` +
            (l.last_error ? ` · last try: ${l.last_error}` : "");
        this.edits.load(l.params);
        this.render();
        return;
      }
    } catch (e) {
      this.status.textContent = String(e);
    } finally {
      this.polling = false;
    }
  }

  private async loadPresets(select = ""): Promise<void> {
    try {
      const names = await api.paramPresets();
      this.preset.replaceChildren(new Option(names.length ? "choose a preset" : "no presets saved", ""), ...names.map((n) => new Option(n, n)));
      this.preset.value = select;
    } catch (e) { this.hooks.toast("cannot list the presets", "bad", String(e)); }
  }

  private async compare(wanted: { text?: string; preset?: string }, name: string): Promise<void> {
    try {
      const r = await api.compareParams(this.vehicle.value, wanted);
      if (!r.ok) { this.hooks.toast(`compare with ${name}`, "bad", describeError(r.error)); return; }
      const { staged, skipped } = this.edits.stageDiffs(r.diffs);
      this.changed.checked = r.diffs.length > 0;
      this.render();
      this.hooks.toast(r.diffs.length ? `${name}: ${staged} differences staged${skipped ? `, ${skipped} shown only` : ""}` : `${name}: no differences`, "ok",
        `${r.compared} parameters compared; nothing is written yet`);
    } catch (e) { this.hooks.toast(`compare with ${name}`, "bad", String(e)); }
  }

  private async write(): Promise<void> {
    const v = this.vehicle.value;
    const changes = this.edits.changes;
    if (!changes.length) return;
    const some = changes.slice(0, 8).map((c) => `${c.name} = ${formatValue(c.value)}`).join(", ");
    if (!(await this.hooks.confirm(`Write ${changes.length} parameter(s) to ${v}? ${some}${changes.length > 8 ? ", …" : ""}`))) return;
    try {
      const ack = await api.setParams(v, changes, true);
      if (!ack.accepted) this.hooks.toast(`${v} write parameters: rejected`, "bad", describeError(ack.error));
    } catch (e) { this.hooks.toast(`${v} write parameters`, "bad", String(e)); }
  }

  private async savePreset(): Promise<void> {
    const v = this.vehicle.value;
    const name = await this.hooks.askName();
    if (!name) return;
    try {
      let ack = await api.saveParamPreset(v, name, false);
      if (!ack.accepted && ack.error?.code === "CONFLICT" && ack.error.context.name) {
        if (!(await this.hooks.confirm(`Preset ${name} exists. Replace it?`))) return;
        ack = await api.saveParamPreset(v, name, true);
      }
      this.hooks.toast(ack.accepted ? `preset ${name} saved` : `preset ${name}: not saved`, ack.accepted ? "ok" : "bad", ack.accepted ? "" : describeError(ack.error));
      await this.loadPresets(ack.accepted ? name : "");
    } catch (e) { this.hooks.toast(`preset ${name}`, "bad", String(e)); }
  }

  private async reboot(): Promise<void> {
    const v = this.vehicle.value;
    if (v && (await this.hooks.confirm(`Restart ${v}'s autopilot? The link drops for some seconds.`))) {
      await this.hooks.send(`${v} restart autopilot`, () => api.reboot(v, true));
    }
  }

  private sync(): void {
    const n = this.edits.changes.length;
    this.writeBtn.disabled = n === 0;
    this.writeBtn.textContent = n ? `Write ${n} change${n > 1 ? "s" : ""}` : "Write changes";
  }

  private render(): void {
    this.sync();
    const rows = this.edits.rows(this.search.value, this.changed.checked);
    const out: HTMLElement[] = rows.slice(0, MAX_ROWS).map((r) => {
      const tr = document.createElement("tr");
      const input = document.createElement("input");
      input.value = r.staged === null ? "" : formatValue(r.staged);
      input.placeholder = r.current === null ? "" : formatValue(r.current);
      input.disabled = r.current === null;
      input.spellcheck = false;
      input.setAttribute("aria-label", `new value of ${r.name}`);
      tr.classList.toggle("staged", r.staged !== null);
      input.addEventListener("input", () => {
        input.classList.toggle("invalid", !this.edits.stage(r.name, input.value));
        tr.classList.toggle("staged", this.edits.changes.some((c) => c.name === r.name));
        this.sync();
      });
      const td = document.createElement("td");
      td.append(input);
      tr.append(cell(r.name, "pname"), cell(r.current === null ? "–" : formatValue(r.current)), td, cell(r.note, "muted"));
      return tr;
    });
    if (rows.length === 0 || rows.length > MAX_ROWS) {
      const tr = document.createElement("tr");
      const td = cell(rows.length ? `${rows.length - MAX_ROWS} more: narrow the search` : this.edits.current.size ? "nothing matches" : "no parameters read yet", "muted");
      td.colSpan = 4;
      tr.append(td);
      out.push(tr);
    }
    this.body.replaceChildren(...out);
  }
}
