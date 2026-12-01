// Fit & optimal control: the discrete adjoint in the viewer (POST api/adjoint, freedyn2_adjoint).
// The cost is the deviation of the plotted channels (the active plot) from a target: the reference
// run (★ in the run strip) or a measurement file whose columns are named as the channels; each
// channel counts relative to its mean square. From the tuned values:
// - sensitivities: d cost / d value of the tuned values, all from one run forward and backward,
//   as bars of the change of the cost for +1 % of each value;
// - fit: the ticked values within their bounds that bring the plotted channels to the target; the
//   result is a run (label "fit") with them as its tuned values, and they go into Tune on a click;
// - optimal control: the ticked runtime inputs over time (linear between grid points, within their
//   bounds) that do it, optionally time-optimal (the cost ends where a channel first crosses a value,
//   a time weight counts that time); the result is a run driven by them.
// Progress (iteration, cost over the iterations) comes with api/state; stop ends the job.

const $ = (id) => document.getElementById(id);
const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
const fmt = (v) => (typeof v === "number" && Number.isFinite(v) ? String(+v.toPrecision(5)) : "–");

async function post(url, body) {
  const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  const out = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(out.error || `${url}: ${r.status}`);
  return out;
}

const num = (s) => (String(s).trim() === "" ? null : Number(s));

export class Fit {
  // v: {static, model(), values() (path -> value of the model file), tuned() (path -> value shown in
  //     Tune), label(path), channels() (plotted output channels), restore(values) (into Tune), reference()}
  constructor(v) {
    this.v = v;
    this.job = null;
    this.ticked = {};   // path -> bool (values) and input -> bool (controls)
    this.bounds = {};   // path or input -> [lower, upper] typed by the person
    if (v.static) { $("fit-section").style.display = "none"; return; }
    $("fit-target").addEventListener("change", () => { $("fit-file").hidden = $("fit-target").value !== "file"; });
    $("fit-sens").addEventListener("click", () => this.start("sensitivities"));
    $("fit-run").addEventListener("click", () => this.start("fit"));
    $("oc-run").addEventListener("click", () => this.start("control"));
    $("fit-stop").addEventListener("click", () => post("api/adjoint", { stop: true }).catch(() => {}));
    $("fit-clear").addEventListener("click", () => post("api/adjoint", { clear: true }).catch(() => {}));
    $("fit-details").addEventListener("toggle", () => this.render());
  }

  // ---------- called by the viewer ----------
  update() { this.render(); }

  serverState(s) {
    if (!this.v.static && $("fit-details").open) {  // plots changed: the channels of the cost
      const ch = this.v.channels().join(","), tuned = Object.keys(this.v.tuned()).join(",");
      if (ch !== this.lastChannels || tuned !== this.lastTuned) {
        this.lastChannels = ch, this.lastTuned = tuned;
        this.render();
      }
    }
    const job = s.adjoint || null, key = job ? `${job.id}.${job.status}.${job.iteration}.${(job.history || []).length}` : "";
    if (key === this.jobKey) return;
    this.jobKey = key;
    this.job = job;
    this.renderJob();
  }

  // ---------- the lists ----------
  defaultBounds(value) {
    if (value > 0) return [value / 10, value * 10];
    if (value < 0) return [value * 10, value / 10];
    return [null, null];
  }

  render() {
    if (this.v.static || !$("fit-details").open) return;
    const values = this.v.tuned(), base = this.v.values();
    const ch = this.v.channels();
    $("fit-channels").textContent = ch.length ? `${ch.length}: ${ch.join(", ")}` : "none: plot the channels to match (the active plot)";
    // values: those of Tune
    const box = $("fit-values");
    box.innerHTML = Object.keys(values).length ? "" : '<div class="muted small">nothing in Tune: the parameters of the model and the numbers picked in the 3D view (“tune”) appear there</div>';
    for (const [path, value] of Object.entries(values)) {
      const [lo, hi] = this.bounds[path] || this.defaultBounds(base.has(path) ? base.get(path) : value);
      const row = document.createElement("div");
      row.className = "fit-row";
      row.dataset.path = path;
      row.innerHTML = `<label class="name" title="${esc(path)}"><input type="checkbox"${this.ticked[path] ? " checked" : ""}> ${esc(this.v.label(path))}</label>` +
        `<input type="number" step="any" class="lo" value="${lo ?? ""}" placeholder="−∞" title="lower bound">` +
        `<input type="number" step="any" class="hi" value="${hi ?? ""}" placeholder="+∞" title="upper bound">` +
        '<span class="bar" title=""></span>';
      row.querySelector("input[type=checkbox]").addEventListener("change", (e) => { this.ticked[path] = e.target.checked; });
      for (const cls of ["lo", "hi"]) row.querySelector(`.${cls}`).addEventListener("change", () => {
        this.bounds[path] = [num(row.querySelector(".lo").value), num(row.querySelector(".hi").value)];
      });
      box.appendChild(row);
    }
    // controls: the runtime inputs of the model
    const model = this.v.model(), inputs = (model && model.inputs) || {};
    const cbox = $("oc-controls");
    cbox.innerHTML = Object.keys(inputs).length ? "" : '<div class="muted small">the model has no runtime inputs (inputs: in the model file): they are the controls</div>';
    for (const name of Object.keys(inputs)) {
      const [lo, hi] = this.bounds[`input:${name}`] || [null, null];
      const row = document.createElement("div");
      row.className = "fit-row";
      row.innerHTML = `<label class="name" title="runtime input ${esc(name)} (default ${fmt(inputs[name])})"><input type="checkbox"${this.ticked[`input:${name}`] ? " checked" : ""}> ${esc(name)}</label>` +
        `<input type="number" step="any" class="lo" value="${lo ?? ""}" placeholder="−∞" title="lower bound">` +
        `<input type="number" step="any" class="hi" value="${hi ?? ""}" placeholder="+∞" title="upper bound">`;
      row.querySelector("input[type=checkbox]").addEventListener("change", (e) => { this.ticked[`input:${name}`] = e.target.checked; });
      for (const cls of ["lo", "hi"]) row.querySelector(`.${cls}`).addEventListener("change", () => {
        this.bounds[`input:${name}`] = [num(row.querySelector(".lo").value), num(row.querySelector(".hi").value)];
      });
      cbox.appendChild(row);
    }
    const end = $("oc-end"), was = end.value;
    end.innerHTML = '<option value="">the end of the run</option>' + ch.map((c) => `<option>${esc(c)}</option>`).join("");
    end.value = ch.includes(was) ? was : "";
    this.renderJob();
  }

  // ---------- a job ----------
  spec(kind) {
    const target = $("fit-target").value === "file" ? $("fit-file").value.trim() : "reference";
    if (target === "") throw new Error("the measurement file: its path, relative to the model file");
    const spec = { kind, channels: this.v.channels(), target };
    if (kind === "control") {
      const model = this.v.model(), inputs = Object.keys((model && model.inputs) || {});
      spec.controls = {};
      for (const name of inputs) if (this.ticked[`input:${name}`]) {
        const [lo, hi] = this.bounds[`input:${name}`] || [null, null];
        spec.controls[name] = { ...(lo !== null ? { lower: lo } : {}), ...(hi !== null ? { upper: hi } : {}) };
      }
      spec.points = Math.max(2, Math.round(+$("oc-points").value || 31));
      if (!$("oc-match").checked) spec.channels = [];  // time-optimal only: no deviation from a target
      if ($("oc-end").value) spec.end = [$("oc-end").value, +$("oc-end-value").value];
      spec.time_weight = +$("oc-time").value || 0;
      if (!Object.keys(spec.controls).length) throw new Error("tick the runtime inputs to find (the controls)");
    } else {
      const base = this.v.values();
      spec.parameters = {};
      for (const [path, value] of Object.entries(this.v.tuned())) {
        if (kind === "fit" && !this.ticked[path]) continue;
        spec.parameters[path] = this.bounds[path] || this.defaultBounds(base.has(path) ? base.get(path) : value);
      }
      if (!Object.keys(spec.parameters).length) throw new Error(kind === "fit" ? "tick the values to fit" : "nothing in Tune to vary");
    }
    return spec;
  }

  async start(kind) {
    try {
      const s = await post("api/adjoint", this.spec(kind));
      this.serverState(s);
    } catch (e) {
      $("fit-error").textContent = e.message;
      $("fit-error").hidden = false;
    }
  }

  renderJob() {
    if (this.v.static) return;
    const job = this.job, running = job && job.status === "running";
    $("fit-stop").hidden = !running;
    $("fit-clear").hidden = !job || running;
    for (const id of ["fit-sens", "fit-run", "oc-run"]) $(id).disabled = !!running;
    $("fit-error").hidden = !(job && job.error);
    if (job && job.error) $("fit-error").textContent = job.error;
    const info = $("fit-info");
    if (!job) { info.textContent = ""; this.drawHistory([]); this.bars(null); $("fit-result").innerHTML = ""; return; }
    const what = { sensitivities: "sensitivities", fit: "fit", control: "optimal control" }[job.kind];
    info.textContent = running ? `${what}: iteration ${job.iteration}, cost ${fmt(job.cost)} …` :
      job.status === "done" ? `${what}: cost ${fmt(job.cost)}${job.start_cost ? ` (from ${fmt(job.start_cost)})` : ""}${job.result && job.result.message ? ` · ${job.result.message}` : ""}` :
      `${what}: ${job.status}`;
    this.drawHistory(job.history || []);
    this.bars(job.kind === "sensitivities" && job.result ? job : null);
    const res = $("fit-result");
    res.innerHTML = "";
    if (job.status !== "done" || !job.result) return;
    if (job.kind === "fit") {
      const v = job.result.values, s = job.result.start;
      res.innerHTML = '<table class="small"><tr><th></th><th>from</th><th>fitted</th></tr>' +
        Object.keys(v).map((p) => `<tr><td>${esc(this.v.label(p))}</td><td>${fmt(s[p])}</td><td><b>${fmt(v[p])}</b></td></tr>`).join("") + "</table>" +
        `<div class="row"><button id="fit-take" title="the fitted values into Tune (the model file stays)">→ Tune</button><span class="muted small">the run “fit” shows them</span></div>`;
      $("fit-take").addEventListener("click", () => this.v.restore({ ...this.v.tuned(), ...v }));
    } else if (job.kind === "control") {
      const r = job.result;
      res.innerHTML = `<div class="muted small">${r.end_time !== null && r.end_time !== undefined ? `end time ${fmt(r.end_time)} s · ` : ""}` +
        `the run “optimal control” is driven by them; inputs file: ${esc(r.inputs_file)}</div>`;
    }
  }

  bars(job) {
    // d cost / d value as the change of the cost for +1 % of each value, relative to the cost; the
    // length on a square-root scale (one value often dominates: the time of an event), to the right
    // where the cost grows with the value
    document.querySelectorAll("#fit-values .bar").forEach((b) => { b.innerHTML = ""; b.title = ""; });
    if (!job) return;
    const rows = job.result.rows, J = job.cost || 1;
    const big = Math.max(...rows.map((r) => Math.abs(r.effect)), 1e-300);
    for (const r of rows) {
      const bar = document.querySelector(`#fit-values .fit-row[data-path="${CSS.escape(r.path)}"] .bar`);
      if (!bar) continue;
      const w = 50 * Math.sqrt(Math.abs(r.effect) / big), pct = r.effect / J;
      bar.innerHTML = `<span class="fill" style="${r.effect >= 0 ? "left:50%" : `left:${50 - w}%`};width:${w}%"></span>`;
      bar.title = `+1 % of the value: cost ${pct >= 0 ? "+" : "−"}${fmt(Math.abs(pct))} %  (d cost / d value ${fmt(r.gradient)}; bar: square-root scale)`;
    }
  }

  drawHistory(h) {
    // the cost over the iterations, log scale
    const c = $("fit-history"), g = c.getContext("2d");
    const W = (c.width = c.clientWidth * devicePixelRatio || 1), H = (c.height = 40 * devicePixelRatio);
    g.clearRect(0, 0, W, H);
    c.hidden = h.length < 2;
    if (h.length < 2) return;
    const y = h.map((v) => Math.log10(Math.max(v, 1e-300))), lo = Math.min(...y), hi = Math.max(...y);
    const css = getComputedStyle(document.documentElement);
    g.strokeStyle = css.getPropertyValue("--accent").trim() || "#000";
    g.lineWidth = devicePixelRatio;
    g.beginPath();
    y.forEach((v, i) => {
      const px = (i / (y.length - 1)) * (W - 2) + 1, py = H - 2 - ((v - lo) / (hi - lo || 1)) * (H - 4);
      if (i) g.lineTo(px, py); else g.moveTo(px, py);
    });
    g.stroke();
    c.title = `cost over ${h.length} iterations: ${fmt(h[0])} → ${fmt(h[h.length - 1])} (log scale)`;
  }
}
