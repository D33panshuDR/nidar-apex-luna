// The parameter editor's state for one drone, without any DOM: what the drone has, what the operator staged, and what
// a comparison found. The core checks and verifies every write; this only decides what to show and send.

export interface ParamDiff { name: string; current: number | null; wanted: number; unit_specific: boolean }
export interface ParamRow { name: string; current: number | null; staged: number | null; note: string }

/** Values are 32-bit floats: seven digits show everything the drone stores and hide conversion noise. */
export const formatValue = (v: number): string => String(Number(v.toPrecision(7)));

export class ParamEdits {
  current = new Map<string, number>();
  private staged = new Map<string, number>();
  private notes = new Map<string, string>();

  load(values: Array<{ name: string; value: number }>): void {
    this.current = new Map(values.map((p) => [p.name, p.value]));
    for (const [name, v] of this.staged) if (this.same(name, v)) this.staged.delete(name);
  }

  clear(): void {
    this.staged.clear();
    this.notes.clear();
  }

  private same(name: string, v: number): boolean {
    const c = this.current.get(name);
    return c !== undefined && formatValue(c) === formatValue(Math.fround(v));
  }

  /** Stage the text of an input; empty or the drone's own value unstages. @returns false if it is not a number. */
  stage(name: string, text: string): boolean {
    const t = text.trim();
    const v = Number(t);
    if (t && !Number.isFinite(v)) return false;
    if (!t || this.same(name, v)) this.staged.delete(name);
    else this.staged.set(name, v);
    return true;
  }

  /** Stage a comparison. What belongs to one airframe or is missing on the drone is listed but not staged. */
  stageDiffs(diffs: ParamDiff[]): { staged: number; skipped: number } {
    this.clear();
    let staged = 0;
    for (const d of diffs) {
      const wanted = formatValue(d.wanted);
      if (d.current === null) this.notes.set(d.name, `file has ${wanted}; this drone has no such parameter`);
      else if (d.unit_specific) this.notes.set(d.name, `file has ${wanted}; belongs to one airframe, not staged`);
      else {
        this.staged.set(d.name, d.wanted);
        staged += 1;
      }
    }
    return { staged, skipped: diffs.length - staged };
  }

  /** The drone reported a value (ParamSet event). */
  written(name: string, value: number): void {
    if (this.current.has(name)) this.current.set(name, value);
    if (this.staged.has(name) && this.same(name, this.staged.get(name)!)) this.staged.delete(name);
  }

  get changes(): Array<{ name: string; value: number }> {
    return [...this.staged].map(([name, value]) => ({ name, value })).sort((a, b) => a.name.localeCompare(b.name));
  }

  /** Rows whose name contains every word of `search`; with `onlyChanged`, only staged ones and those with a note. */
  rows(search: string, onlyChanged: boolean): ParamRow[] {
    const words = search.toUpperCase().split(/\s+/).filter(Boolean);
    const names = new Set([...this.current.keys(), ...this.notes.keys()]);
    return [...names].sort()
      .filter((n) => words.every((w) => n.includes(w)) && (!onlyChanged || this.staged.has(n) || this.notes.has(n)))
      .map((name) => ({ name, current: this.current.get(name) ?? null, staged: this.staged.get(name) ?? null, note: this.notes.get(name) ?? "" }));
  }
}
