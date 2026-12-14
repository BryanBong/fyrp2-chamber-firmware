/* Chamber run dashboard: read-only. Subscribes to the bridge's topics on two public
   brokers and draws them. Nothing here can send anything to the rig. */
(() => {
  "use strict";

  const CFG = window.DASH_CONFIG;
  const params = new URLSearchParams(location.search);
  const ROOT = (params.get("root") || CFG.root).replace(/\/+$/, "");
  const V = 1;
  const MAX_SKEW_S = 120;
  const LIVE_KEEP_S = 2 * 3600 + 120;
  const LEVELS = Array.from({ length: 11 }, (_, i) => +(4 + 0.1 * i).toFixed(1));
  const STEP_ROWS = [15, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25];
  const SENSORS = [
    { key: "m1", hkey: "MOS1", name: "TGS2600", c: "--s1" },
    { key: "m2", hkey: "MOS2", name: "TGS2602", c: "--s2" },
    { key: "m3", hkey: "MOS3", name: "TGS2620", c: "--s3" },
    { key: "m4", hkey: "MOS4", name: "TGS2611", c: "--s4" },
  ];

  const S = {
    live: [], cur: null, status: null, events: null, ramp: null,
    hist: { climate: null, sensors: null },
    last: { live: 0, status: 0, events: 0, ramp: 0, climate: 0, sensors: 0 },
    brokers: {}, bridge: {}, ignored: 0, range: 7200,
    sound: false, audio: null, alarmKeys: new Set(), started: Date.now(),
  };

  const $ = (id) => document.getElementById(id);
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const now = () => Date.now() / 1000;
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const fmt = (v, d) => (v == null || !isFinite(v) ? "–" : (+v).toFixed(d));
  const hhmm = (t) => new Date(t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", hourCycle: "h23" });
  const hhmmss = (t) => new Date(t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23" });
  function dur(s) {
    if (s == null || !isFinite(s)) return "–";
    s = Math.max(0, Math.round(s));
    if (s < 90) return `${s} s`;
    const m = Math.round(s / 60);
    if (m < 90) return `${m} min`;
    return `${Math.floor(m / 60)} h ${String(m % 60).padStart(2, "0")} min`;
  }
  const isNum = (x) => typeof x === "number" && isFinite(x);

  // ------------------------------------------------------------------ MQTT
  function connect() {
    if (!window.mqtt || !mqtt.connect) {
      S.loadError = "The MQTT library did not load.";
      return;
    }
    S.clients = [];
    for (const b of CFG.brokers) {
      const st = (S.brokers[b.name] = { up: false, last: 0, err: null });
      const c = mqtt.connect(b.url, {
        clientId: "fyrp-dash-" + Math.random().toString(16).slice(2, 10),
        clean: true, keepalive: 30, reconnectPeriod: 5000, connectTimeout: 15000,
      });
      c.on("connect", () => { st.up = true; st.err = null; c.subscribe(ROOT + "/#", { qos: 0 }); paint(); });
      c.on("close", () => { st.up = false; paint(); });
      c.on("error", (e) => { st.err = String((e && e.message) || e); });
      c.on("message", (topic, buf) => onMessage(b.name, topic, buf));
      S.clients.push(c);
    }
  }

  function onMessage(broker, topic, buf) {
    if (!topic.startsWith(ROOT + "/")) return;
    const sub = topic.slice(ROOT.length + 1);
    if (!buf || !buf.length) return;                     // an empty retained message clears a topic
    let m;
    try { m = JSON.parse(new TextDecoder().decode(buf)); } catch { S.ignored++; return; }
    if (!m || m.v !== V) { S.ignored++; return; }
    S.brokers[broker].last = Date.now();
    const t = now();
    if (isNum(m.t) && m.t > t + MAX_SKEW_S) { S.ignored++; return; }       // from the future: not ours
    switch (sub) {
      case "live":
        if (!isNum(m.t) || m.t < t - MAX_SKEW_S || m.t <= S.last.live) return;
        S.last.live = m.t;
        addLive(m);
        break;
      case "status":
        if (!isNum(m.t) || m.t <= S.last.status) return;
        S.last.status = m.t; S.status = m;
        break;
      case "events":
        if (!isNum(m.t) || m.t <= S.last.events || !Array.isArray(m.list)) return;
        S.last.events = m.t; S.events = m.list;
        break;
      case "history/climate":
      case "history/sensors": {
        const key = sub.split("/")[1];
        if (!isNum(m.t0) || !isNum(m.dt) || !Array.isArray(m.t)) { S.ignored++; return; }
        const end = m.t0 + (m.t.length ? m.t[m.t.length - 1] * m.dt : 0);
        if (end < S.last[key]) return;
        S.last[key] = end; S.hist[key] = m;
        break;
      }
      case "ramp/last":
        if (!isNum(m.t) || m.t <= S.last.ramp || !Array.isArray(m.rows) || !Array.isArray(m.cols)) return;
        S.last.ramp = m.t; S.ramp = m; S.rampDirty = true;
        break;
      case "bridge":
        if (m.state === "online" || m.state === "offline") S.bridge[broker] = { state: m.state, t: m.t };
        break;
      case "ack":
        onAck(m);
        break;
      default:
        return;
    }
    paint();
  }

  function addLive(m) {
    const u = m.u || {}, c = m.m || {};
    S.cur = m;
    S.live.push({
      t: m.t, T: c.T, RH: c.RH, Ts: c.Ts, RHs: c.RHs != null && c.RHs < 0 ? null : c.RHs,
      m1: u.m1, m2: u.m2, m3: u.m3, m4: u.m4, hv: u.hv, hs: u.hs, settle: m.settle ? 1 : 0,
    });
    const cut = now() - LIVE_KEEP_S;
    let i = 0;
    while (i < S.live.length && S.live[i].t < cut) i++;
    if (i) S.live.splice(0, i);
  }

  // ------------------------------------------------------------------ data for the charts
  // History columns (60 s means) for the part before the live buffer starts, then live rows.
  const HMAP = { T: ["climate", "Temp"], RH: ["climate", "RH"], Ts: ["climate", "Ts"], RHs: ["climate", "RHs"],
    settle: ["climate", "settle"], m1: ["sensors", "MOS1"], m2: ["sensors", "MOS2"], m3: ["sensors", "MOS3"],
    m4: ["sensors", "MOS4"], hv: ["sensors", "hV"], hs: ["sensors", "hVs"] };

  function series(keys, range) {
    const tmax = now(), tmin = tmax - range;
    const out = { t: [] };
    keys.forEach((k) => (out[k] = []));
    const firstLive = S.live.length ? S.live[0].t : Infinity;
    const src = HMAP[keys[0]][0];
    const H = S.hist[src];
    if (H) {
      for (let i = 0; i < H.t.length; i++) {
        const t = H.t0 + H.t[i] * H.dt + H.dt / 2;
        if (t < tmin || t >= firstLive) continue;
        out.t.push(t);
        keys.forEach((k) => {
          let v = H[HMAP[k][1]] ? H[HMAP[k][1]][i] : null;
          if (k === "RHs" && v != null && v < 0) v = null;
          out[k].push(v);
        });
      }
    }
    // live rows, averaged into buckets when the window is long
    const bucket = range > 7200 ? 30 : 0;
    let acc = null;
    const flush = () => {
      if (!acc) return;
      out.t.push(acc.t / acc.n);
      keys.forEach((k) => out[k].push(acc.c[k] ? acc.s[k] / acc.c[k] : null));
      acc = null;
    };
    for (const p of S.live) {
      if (p.t < tmin) continue;
      if (!bucket) {
        out.t.push(p.t);
        keys.forEach((k) => out[k].push(p[k] ?? null));
        continue;
      }
      const b = Math.floor(p.t / bucket);
      if (acc && acc.b !== b) flush();
      if (!acc) acc = { b, t: 0, n: 0, s: {}, c: {} };
      acc.t += p.t; acc.n++;
      keys.forEach((k) => {
        const v = p[k];
        if (v != null && isFinite(v)) { acc.s[k] = (acc.s[k] || 0) + v; acc.c[k] = (acc.c[k] || 0) + 1; }
      });
    }
    flush();
    out.tmin = tmin; out.tmax = tmax;
    return out;
  }

  function spansFrom(t, flags) {
    const spans = [];
    let a = null;
    for (let i = 0; i < t.length; i++) {
      if (flags[i] && a == null) a = t[i];
      if (!flags[i] && a != null) { spans.push([a, t[i]]); a = null; }
    }
    if (a != null && t.length) spans.push([a, t[t.length - 1]]);
    return spans;
  }

  // ------------------------------------------------------------------ chart
  function niceStep(span, target) {
    const raw = span / Math.max(1, target);
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    const f = raw / p;
    return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
  }

  function plot(fig, opt) {
    const host = fig.querySelector(".plot");
    let cv = host.querySelector("canvas.base");
    if (!cv) {
      host.innerHTML = '<canvas class="base"></canvas><canvas class="over"></canvas><div class="tip" hidden></div><div class="empty" hidden></div>';
      cv = host.querySelector("canvas.base");
      const over = host.querySelector("canvas.over");
      const tip = host.querySelector(".tip");
      const move = (ev) => hover(host, ev.clientX);
      host.addEventListener("pointermove", move);
      host.addEventListener("pointerdown", move);
      host.addEventListener("pointerleave", () => { tip.hidden = true; over.getContext("2d").clearRect(0, 0, over.width, over.height); });
    }
    const empty = host.querySelector(".empty");
    const W = host.clientWidth, Hh = host.clientHeight, dpr = window.devicePixelRatio || 1;
    for (const c of host.querySelectorAll("canvas")) {
      if (c.width !== Math.round(W * dpr) || c.height !== Math.round(Hh * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(Hh * dpr); }
    }
    const ctx = cv.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, Hh);
    const xs = opt.x;
    const vals = [];
    opt.series.forEach((s) => s.y.forEach((v) => { if (v != null && isFinite(v)) vals.push(v); }));
    host._geo = null;
    if (!xs.length || !vals.length) {
      empty.hidden = false; empty.textContent = opt.empty || "No data yet";
      return;
    }
    empty.hidden = true;
    let lo = Math.min(...vals), hi = Math.max(...vals);
    const minSpan = opt.minSpan || 0;
    if (hi - lo < minSpan) { const mid = (hi + lo) / 2; lo = mid - minSpan / 2; hi = mid + minSpan / 2; }
    const padv = (hi - lo) * 0.08 || 0.5;
    lo -= padv; hi += padv;
    const ystep = niceStep(hi - lo, 4);
    lo = Math.floor(lo / ystep) * ystep; hi = Math.ceil(hi / ystep) * ystep;
    const xmin = opt.xmin ?? xs[0], xmax = opt.xmax ?? xs[xs.length - 1];
    const ydig = Math.max(0, -Math.floor(Math.log10(ystep) + 1e-9));
    ctx.font = "11px " + css("--font");
    const yLabW = Math.max(...[lo, hi].map((v) => ctx.measureText(v.toFixed(ydig)).width));
    const m = { l: Math.ceil(yLabW) + 12, r: opt.labels ? 64 : 12, t: 8, b: 22 };
    const X = (x) => m.l + ((x - xmin) / Math.max(1e-9, xmax - xmin)) * (W - m.l - m.r);
    const Y = (y) => m.t + (1 - (y - lo) / (hi - lo)) * (Hh - m.t - m.b);
    // settling shade
    ctx.fillStyle = css("--settle");
    (opt.spans || []).forEach(([a, b]) => {
      const x0 = Math.max(m.l, X(a)), x1 = Math.min(W - m.r, X(b));
      if (x1 > x0) ctx.fillRect(x0, m.t, x1 - x0, Hh - m.t - m.b);
    });
    // grid and y labels
    ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1; ctx.fillStyle = css("--muted");
    ctx.textAlign = "right"; ctx.textBaseline = "middle";
    for (let v = lo; v <= hi + ystep / 2; v += ystep) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(m.l, y); ctx.lineTo(W - m.r, y); ctx.stroke();
      ctx.fillText(v.toFixed(ydig), m.l - 6, y);
    }
    // x ticks
    ctx.textAlign = "center"; ctx.textBaseline = "top";
    const ticks = opt.time ? timeTicks(xmin, xmax, (W - m.l - m.r) / 90) : numTicks(xmin, xmax, (W - m.l - m.r) / 70);
    ticks.forEach((x) => {
      const px = X(x);
      if (px < m.l - 1 || px > W - m.r + 1) return;
      ctx.fillText(opt.time ? hhmm(x) : String(Math.round(x)), px, Hh - m.b + 6);
    });
    ctx.strokeStyle = css("--axis");
    ctx.beginPath(); ctx.moveTo(m.l, Hh - m.b + 0.5); ctx.lineTo(W - m.r, Hh - m.b + 0.5); ctx.stroke();
    // lines
    const gap = opt.gap || Infinity;
    opt.series.forEach((s) => {
      ctx.strokeStyle = css(s.c); ctx.lineWidth = s.w || 2; ctx.lineJoin = "round"; ctx.lineCap = "round";
      ctx.setLineDash(s.dash ? [5, 4] : []);
      ctx.beginPath();
      let pen = false, px = null;
      for (let i = 0; i < xs.length; i++) {
        const v = s.y[i];
        if (v == null || !isFinite(v) || (px != null && xs[i] - px > gap)) { pen = false; }
        if (v == null || !isFinite(v)) { px = xs[i]; continue; }
        const x = X(xs[i]), y = Y(v);
        if (!pen) { ctx.moveTo(x, y); pen = true; } else ctx.lineTo(x, y);
        px = xs[i];
      }
      ctx.stroke();
    });
    ctx.setLineDash([]);
    // direct labels at the right end (text in ink; a short swatch carries the colour)
    if (opt.labels) {
      const placed = [];
      opt.series.filter((s) => !s.dash).forEach((s) => {
        let i = s.y.length - 1;
        while (i >= 0 && (s.y[i] == null || !isFinite(s.y[i]))) i--;
        if (i < 0) return;
        let y = Y(s.y[i]);
        placed.forEach((p) => { if (Math.abs(p - y) < 12) y = p + (y >= p ? 12 : -12); });
        placed.push(y);
        const x = W - m.r + 6;
        ctx.fillStyle = css(s.c); ctx.fillRect(x, y - 1.5, 8, 3);
        ctx.fillStyle = css("--ink-2"); ctx.textAlign = "left"; ctx.textBaseline = "middle";
        ctx.fillText(s.short || s.name, x + 11, y);
      });
    }
    host._geo = { opt, X, Y, m, W, Hh, xmin, xmax, ydig };
  }

  function timeTicks(a, b, n) {
    const span = b - a, steps = [60, 300, 600, 900, 1800, 3600, 7200, 10800];
    const st = steps.find((s) => span / s <= Math.max(2, n)) || 21600;
    const out = [];
    for (let t = Math.ceil(a / st) * st; t <= b; t += st) out.push(t);
    return out;
  }
  function numTicks(a, b, n) {
    const st = niceStep(b - a, Math.max(2, n));
    const out = [];
    for (let x = Math.ceil(a / st) * st; x <= b; x += st) out.push(x);
    return out;
  }

  function hover(host, clientX) {
    const g = host._geo;
    const tip = host.querySelector(".tip"), over = host.querySelector("canvas.over");
    const ctx = over.getContext("2d");
    const dpr = window.devicePixelRatio || 1;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, over.width, over.height);
    if (!g) { tip.hidden = true; return; }
    const r = host.getBoundingClientRect();
    const px = clientX - r.left;
    const xs = g.opt.x;
    const xv = g.xmin + ((px - g.m.l) / (g.W - g.m.l - g.m.r)) * (g.xmax - g.xmin);
    let lo = 0, hi = xs.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (xs[mid] < xv) lo = mid; else hi = mid; }
    const i = Math.abs(xs[lo] - xv) <= Math.abs(xs[hi] - xv) ? lo : hi;
    const x = g.X(xs[i]);
    ctx.strokeStyle = css("--axis"); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(Math.round(x) + 0.5, g.m.t); ctx.lineTo(Math.round(x) + 0.5, g.Hh - g.m.b); ctx.stroke();
    const rows = [];
    g.opt.series.forEach((s) => {
      const v = s.y[i];
      if (v == null || !isFinite(v)) return;
      ctx.fillStyle = css(s.c); ctx.strokeStyle = css("--surface"); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(x, g.Y(v), 4, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      rows.push(`<div><span class="sw" style="background:${css(s.c)}"></span>${esc(s.name)} <b>${fmt(v, g.opt.digits ?? g.ydig + 1)}</b></div>`);
    });
    if (!rows.length) { tip.hidden = true; return; }
    const head = g.opt.time ? hhmmss(xs[i]) : (g.opt.xname || "row") + " " + Math.round(xs[i]);
    tip.innerHTML = `<div class="tt">${esc(head)}</div>${rows.join("")}`;
    tip.hidden = false;
    const tw = tip.offsetWidth;
    tip.style.left = (x + 12 + tw > g.W ? x - 12 - tw : x + 12) + "px";
    tip.style.top = g.m.t + 4 + "px";
  }

  // ------------------------------------------------------------------ painting
  let pending = false, lastCharts = 0;
  function paint() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => {
      pending = false;
      paintHeader();
      if (Date.now() - lastCharts > 1000 || S.rampDirty) { lastCharts = Date.now(); paintCharts(); }
    });
  }

  function clientAlarms() {
    const a = [];
    const ups = Object.values(S.brokers).filter((b) => b.up).length;
    const since = (Date.now() - S.started) / 1000;
    if (S.loadError) a.push({ k: "lib", l: "alarm", x: S.loadError });
    else if (!ups && since > 20) a.push({ k: "nobroker", l: "alarm", x: "Not connected to either broker. Check this device's network." });
    const states = Object.values(S.bridge).map((b) => b.state);
    if (states.length && states.every((s) => s === "offline")) {
      a.push({ k: "bridgeoff", l: "alarm", x: "Bridge offline: the lab laptop, its network or mqtt_bridge.py is down. Readings below are the last received." });
    } else if (S.last.live && now() - S.last.live > 60) {
      a.push({ k: "stale", l: "alarm", x: `No new readings for ${dur(now() - S.last.live)}.` });
    }
    return a;
  }

  function paintHeader() {
    const st = S.status, t = now();
    $("session").textContent = st && st.session ? "· " + st.session : "";
    // links
    const links = CFG.brokers.map((b) => {
      const s = S.brokers[b.name] || {};
      return `<span class="dot ${s.up ? "ok" : "bad"}"><i></i>${esc(b.name)} ${s.up ? "connected" : "not connected"}</span>`;
    });
    const bs = Object.values(S.bridge).map((b) => b.state);
    const bstate = bs.includes("online") ? "online" : bs.length ? "offline" : "unknown";
    links.push(`<span class="dot ${bstate === "online" ? "ok" : bstate === "offline" ? "bad" : "mid"}"><i></i>bridge ${bstate}</span>`);
    $("links").innerHTML = links.join("");

    // banner
    const alarms = [...clientAlarms(), ...((st && st.alarms) || [])];
    const banner = $("banner");
    if (alarms.length) {
      banner.hidden = false;
      banner.className = "banner" + (alarms.some((a) => a.l === "alarm") ? "" : " warn");
      banner.innerHTML = alarms.map((a) => `<div class="row"><span class="ic ${a.l === "alarm" ? "alarm" : "warn"}">${a.l === "alarm" ? "✕" : "!"}</span><span>${esc(a.x)}${a.needs ? " <b>· needs you</b>" : ""}</span></div>`).join("");
    } else banner.hidden = true;
    alert(alarms);

    // tiles
    const tiles = [];
    const tile = (k, v, d) => tiles.push(`<div class="tile"><div class="k">${k}</div><div class="v">${v}</div>${d ? `<div class="d">${d}</div>` : ""}</div>`);
    const cur = S.cur, u = cur && cur.u, mm = cur && cur.m;
    const off = u && u.hv != null && u.hv < 1;
    if (!st) tile("Status", "Waiting for the bridge", `topic ${esc(ROOT)}`);
    else {
      const stale = t - st.t > 60 ? ` · <span class="st bad">✕</span>status from ${hhmm(st.t)}` : "";
      tile("Sensors", off ? '<span class="st warn">!</span>Array off' : st.power_up ? "On for " + dur(st.t_power + (t - st.t)) : "On",
        st.power_up ? "since " + hhmm(st.power_up) + stale : (off ? "waiting for power-up" : "") + stale);
      if (st.power_up) {
        const left = st.warmup_left != null ? st.warmup_left - (t - st.t) : null;
        tile("Warm-up", left > 0 ? dur(left) + " left" : '<span class="st good">✓</span>Done', "40 min at 4.5 V after power-up");
      }
      const conds = st.conds || [];
      const c = conds.find((x) => x.state === "now");
      const n = conds.length;
      const target = c ? `${fmt(c.T, 1)} °C · ${c.free ? "RH free" : fmt(c.RH, 0) + " %"}` : st.cond === 0 ? "25 °C · 60 % (zero point)" : "–";
      tile("Condition", c ? `${c.i} of ${conds[conds.length - 1].i}: ${target}` : target,
        mm ? `now ${fmt(mm.T, 2)} °C · ${fmt(mm.RH, 1)} %RH · dew point ${fmt(mm.dp, 1)} °C` : "");
      const g = st.gate || {};
      if (g.state === "waiting") {
        const waited = (g.waited || 0) + (t - st.t);
        tile("Settling", `${dur(waited)} of 15 min`, g.waiting_for && g.waiting_for.length ? "waiting for " + g.waiting_for.join(", ") : "checking T, RH and sensors");
      } else if (g.state === "passed") tile("Settling", '<span class="st good">✓</span>Settled', "recording");
      else if (g.state === "timeout") tile("Settling", '<span class="st warn">!</span>Not settled at 15 min', "recording anyway" + (g.failed ? ` (${esc(g.failed)})` : ""));
      let act = st.kind ? esc(st.kind) : "–", actd = esc(st.seq || "");
      if (st.sweep && st.sweep.level != null) {
        act = `Settled sweep ${fmt(st.sweep.level, 1)} V`;
        actd = `level ${st.sweep.i}/11 · ${st.sweep.rows}/${st.sweep.of} rows`;
      } else if (u && (u.mode === "ramp" || u.mode === "clean")) {
        act = `Ramp ${esc(u.ramp || "")}`;
        actd = u.mode === "clean" ? "clean rows" : `row ${u.row ?? "–"} of 265 · ${fmt(u.hs, 1)} V`;
      }
      if (st.ramps && st.ramps.total) actd += ` · ramps ${st.ramps.done}/${st.ramps.total}`;
      tile("Activity", act, actd);
      const fs = st.fs || {};
      if (fs.state === "paused") {
        const left = 600 - (t - (fs.since || t));
        tile("Failsafe", '<span class="st bad">✕</span>Paused', fs.auto_used < 3 && left > 0 ? `resumes by itself if RH drops · ${dur(left)} left · ${fs.auto_used}/3 used` : "waiting for r at the laptop");
      } else if (fs.state === "heating") tile("Failsafe", '<span class="st bad">✕</span>Heating', "drying the chamber");
      else tile("Failsafe", '<span class="st good">✓</span>Idle', `${fs.auto_used || 0}/3 auto resumes used`);
      const am = mm && isNum(mm.t) ? t - mm.t : st.age_mega != null ? st.age_mega + (t - st.t) : null;
      const au = u && isNum(u.t) ? t - u.t : st.age_uno != null ? st.age_uno + (t - st.t) : null;
      const mark = (a) => (a == null ? "–" : a < 10 ? '<span class="st good">✓</span>' + dur(a) : a < 60 ? '<span class="st warn">!</span>' + dur(a) : '<span class="st bad">✕</span>' + dur(a));
      tile("Data age", `Mega ${mark(am)}`, `Uno ${mark(au)}${st.vcc ? ` · Vcc ${fmt(st.vcc / 1000, 3)} V` : ""}`);
    }
    $("tiles").innerHTML = tiles.join("");

    // conditions
    if (st && st.conds) {
      const rows = st.conds.map((c) => `<tr class="${c.state || ""}"><td>${c.i}${c.state === "now" ? " ◀" : ""}</td><td>${fmt(c.T, 1)} °C</td><td>${c.free ? "free" : fmt(c.RH, 0) + " %"}</td><td>${c.dp == null ? "–" : fmt(c.dp, 1) + " °C"}</td><td>${c.reach == null ? "–" : c.reach ? '<span class="st good">✓</span>yes' : '<span class="st warn">!</span>below room'}</td><td>${c.state || ""}</td></tr>`);
      $("conds").innerHTML = `<thead><tr><th>#</th><th>T</th><th>RH</th><th>Dew point</th><th>Reachable</th><th></th></tr></thead><tbody>${rows.join("")}</tbody>`;
      const z = st.zero;
      $("zero").innerHTML = (st.room_dp != null ? `Room dew point at the start: ${fmt(st.room_dp, 1)} °C. ` : "") +
        (z ? `Zero point: ${fmt(z.T, 2)} °C, ${fmt(z.RH, 1)} %RH over ${z.n} rows ${z.ok ? '<span class="st good">✓</span>in the reference cell' : '<span class="st warn">!</span>outside the reference cell (23.5–26.5 °C, 52–68 %RH)'}` : "");
    }
    // latest values (the table view of the charts)
    if (cur) {
      const row = (sw, k, v) => `<tr><td>${sw ? `<span class="sw" style="background:${css(sw)}"></span>` : ""}${k}</td><td>${v}</td></tr>`;
      $("latest").innerHTML = `<tbody>${[
        row("", "Time", hhmmss(cur.t)),
        row("", "Temperature", mm ? `${fmt(mm.T, 2)} °C (set ${fmt(mm.Ts, 1)})` : "–"),
        row("", "Humidity", mm ? `${fmt(mm.RH, 1)} %RH (set ${mm.RHs != null && mm.RHs < 0 ? "free" : fmt(mm.RHs, 0)})` : "–"),
        row("", "Dew point", mm ? `${fmt(mm.dp, 1)} °C` : "–"),
        ...SENSORS.map((s) => row(s.c, s.name, u ? `${fmt(u[s.key], 4)} V` : "–")),
        row("", "Sensor heater", u ? `${fmt(u.hv, 3)} V (set ${fmt(u.hs, 2)})` : "–"),
        row("", "Chamber heater duty", mm ? fmt(mm.hd, 2) : "–"),
      ].join("")}</tbody>`;
    }
    // events
    if (S.events) {
      $("events").innerHTML = [...S.events].reverse().map((e) => `<li class="${e.l}"><span class="tm">${hhmm(e.t)}</span><span class="bd">${esc(e.b)}</span><span class="x">${esc(e.x)}${e.n > 1 ? ` (×${e.n})` : ""}</span></li>`).join("");
    }
    opsState();
    $("foot").textContent = `Nothing on this page can control the rig. Topic ${ROOT} on ${CFG.brokers.map((b) => b.name).join(" and ")}. ${S.ignored ? S.ignored + " unexpected messages ignored." : ""}`;
  }

  function paintCharts() {
    const r = S.range;
    const c = series(["T", "Ts", "RH", "RHs", "settle"], r);
    const spans = spansFrom(c.t, c.settle);
    const gap = r > 7200 ? 200 : 20;
    plot($("c-temp"), { x: c.t, time: true, xmin: c.tmin, xmax: c.tmax, gap, spans, minSpan: 1, digits: 2,
      series: [{ name: "Temperature", y: c.T, c: "--s1" }, { name: "Setpoint", y: c.Ts, c: "--muted", dash: true, w: 1.5 }] });
    plot($("c-rh"), { x: c.t, time: true, xmin: c.tmin, xmax: c.tmax, gap, spans, minSpan: 4, digits: 1,
      series: [{ name: "RH", y: c.RH, c: "--s1" }, { name: "Setpoint", y: c.RHs, c: "--muted", dash: true, w: 1.5 }] });
    const s = series(["m1", "m2", "m3", "m4", "hv", "hs"], r);
    const off = S.cur && S.cur.u && S.cur.u.hv != null && S.cur.u.hv < 1;
    plot($("c-mos"), { x: s.t, time: true, xmin: s.tmin, xmax: s.tmax, gap, spans, minSpan: 0.05, digits: 3, labels: true,
      empty: off ? "Sensor array off" : "No data yet",
      series: SENSORS.map((q) => ({ name: q.name, short: q.name.slice(3), y: s[q.key], c: q.c })) });
    plot($("c-heat"), { x: s.t, time: true, xmin: s.tmin, xmax: s.tmax, gap, spans, minSpan: 0.2, digits: 2,
      series: [{ name: "Heater", y: s.hv, c: "--s1" }, { name: "Setpoint", y: s.hs, c: "--muted", dash: true, w: 1.5 }] });
    paintRamp();
  }

  function paintRamp() {
    const R = S.ramp;
    $("ramp-empty").hidden = !!R;
    if (!R) return;
    S.rampDirty = false;
    $("ramp-id").textContent = "· " + R.id + (R.dRH ? " (sample-mimic)" : "");
    $("ramp-when").textContent = "ended " + hhmm(R.t) + (R.cond != null ? ` · condition ${R.cond}` : "");
    const ci = Object.fromEntries(R.cols.map((c, i) => [c, i]));
    const rows = R.rows;
    const clean = rows.filter((r) => r[ci.row] === 0);
    const ramp = rows.filter((r) => r[ci.row] > 0);
    const xs = [...clean.map((_, i) => i - clean.length), ...ramp.map((r) => r[ci.row])];
    const all = [...clean, ...ramp];
    const target = xs.map((x) => (x <= 0 ? LEVELS[0] : levelAt(x)));
    plot($("c-ramp-hv"), { x: xs, xname: "row", minSpan: 0.3, digits: 2, gap: 3,
      series: [{ name: "Heater", y: all.map((r) => r[ci.hv]), c: "--s1" }, { name: "Target", y: target, c: "--muted", dash: true, w: 1.5 }] });
    const base = SENSORS.map((q) => mean(clean.map((r) => r[ci[q.key]])));
    plot($("c-ramp-mos"), { x: xs, xname: "row", minSpan: 0.05, digits: 2, gap: 3, labels: true,
      series: SENSORS.map((q, j) => ({ name: q.name, short: q.name.slice(3), c: q.c, y: all.map((r) => (base[j] ? r[ci[q.key]] / base[j] : null)) })) });
    const rhFig = $("c-ramp-rh");
    rhFig.hidden = !R.dRH;
    if (R.dRH) {
      const rh0 = ramp.length ? ramp[0][ci.RH] : null;
      plot(rhFig, { x: xs, xname: "row", minSpan: 4, digits: 1, gap: 3,
        series: [{ name: "RH", y: all.map((r) => r[ci.RH]), c: "--s1" },
          { name: "Planned", y: xs.map((x) => (rh0 == null || x <= 0 ? null : rh0 + (R.dRH * (1 - Math.exp(-x / 250))) / (1 - Math.exp(-265 / 250)))), c: "--muted", dash: true, w: 1.5 }] });
    }
    // step check: within ±0.02 V by the second row; mean within ±0.01 V (5.0 V: ±0.03 V and not at full scale)
    let start = 1;
    const chips = LEVELS.map((v, k) => {
      const n = STEP_ROWS[k];
      const seg = ramp.filter((r) => r[ci.row] >= start && r[ci.row] < start + n).map((r) => r[ci.hv]);
      start += n;
      if (seg.length < 2) return `<span class="step"><span class="st warn">?</span>${v.toFixed(1)} V</span>`;
      const avg = mean(seg);
      const top = k === 10;
      const ok = top ? Math.abs(avg - v) <= 0.03 && seg.every((x) => x < 4.999) : Math.abs(seg[1] - v) <= 0.02 && Math.abs(avg - v) <= 0.01;
      return `<span class="step" title="mean ${avg.toFixed(3)} V, row 2 ${seg[1].toFixed(3)} V"><span class="st ${ok ? "good" : "bad"}">${ok ? "✓" : "✕"}</span>${v.toFixed(1)} V · ${avg.toFixed(3)}</span>`;
    });
    $("steps").innerHTML = chips.join("");
  }

  function levelAt(row) {
    let end = 0;
    for (let k = 0; k < STEP_ROWS.length; k++) { end += STEP_ROWS[k]; if (row <= end) return LEVELS[k]; }
    return LEVELS[10];
  }
  function mean(a) {
    const v = a.filter((x) => x != null && isFinite(x));
    return v.length ? v.reduce((s, x) => s + x, 0) / v.length : null;
  }

  // ------------------------------------------------------------------ alarm sound and notifications
  function alert(alarms) {
    const keys = new Set(alarms.filter((a) => a.l === "alarm").map((a) => a.k));
    const fresh = [...keys].filter((k) => !S.alarmKeys.has(k));
    S.alarmKeys = keys;
    if (!fresh.length) return;
    if (S.sound && S.audio) beep();
    if (S.sound && "Notification" in window && Notification.permission === "granted") {
      const a = alarms.find((x) => x.k === fresh[0]);
      try { new Notification("Chamber run", { body: a ? a.x : "Alarm", tag: "chamber-" + fresh[0] }); } catch { /* not allowed here */ }
    }
  }
  function beep() {
    const ctx = S.audio;
    [0, 0.35].forEach((d) => {
      const o = ctx.createOscillator(), g = ctx.createGain();
      o.frequency.value = 880; g.gain.value = 0.15;
      o.connect(g); g.connect(ctx.destination);
      o.start(ctx.currentTime + d); o.stop(ctx.currentTime + d + 0.2);
    });
  }
  $("sound").addEventListener("click", async () => {
    S.sound = !S.sound;
    $("sound").setAttribute("aria-pressed", String(S.sound));
    $("sound").textContent = S.sound ? "Alarm sound on" : "Turn on alarm sound";
    if (S.sound) {
      S.audio = S.audio || new (window.AudioContext || window.webkitAudioContext)();
      if (S.audio.state === "suspended") await S.audio.resume();
      beep();
      if ("Notification" in window && Notification.permission === "default") { try { await Notification.requestPermission(); } catch { /* ignore */ } }
    }
  });

  // ------------------------------------------------------------------ operator buttons
  // A signed flag on <root>/cmd: HMAC-SHA256 over "id|t|cmd" with a PBKDF2 key from the
  // passphrase (salt = topic root). Only the derived key is kept, in this browser.
  const OPS = { key: null, pending: {} };
  const LABELS = { sensors_on: "Sensors switched on", sensors_off: "Sensors switched off", present: "At the lab", away: "Away" };
  const enc = new TextEncoder();
  const hex = (u8) => Array.from(u8, (b) => b.toString(16).padStart(2, "0")).join("");
  const KEY_STORE = "fyrp-op-key:" + ROOT;

  async function deriveKey(phrase) {
    const base = await crypto.subtle.importKey("raw", enc.encode(phrase), "PBKDF2", false, ["deriveBits"]);
    const bits = await crypto.subtle.deriveBits({ name: "PBKDF2", hash: "SHA-256", salt: enc.encode(ROOT), iterations: 200000 }, base, 256);
    return new Uint8Array(bits);
  }
  async function useKey(raw) {
    OPS.key = await crypto.subtle.importKey("raw", raw, { name: "HMAC", hash: "SHA-256" }, false, ["sign"]);
    opsUI();
  }
  function opsMsg(html) { $("ops-msg").innerHTML = html; }
  function opsUI() {
    document.querySelectorAll(".ops [data-cmd]").forEach((b) => (b.disabled = !OPS.key));
    $("ops-pass-row").hidden = !!OPS.key && !S.opsChangePass;
    if (!OPS.key) opsMsg("Enter the operator passphrase once to use these buttons on this device.");
  }
  async function sendCmd(cmd) {
    if (!OPS.key) return;
    if ((cmd === "sensors_on" || cmd === "sensors_off") &&
        !window.confirm(`Record "${LABELS[cmd]}" at ${hhmmss(now())}?`)) return;
    const up = (S.clients || []).filter((c) => c.connected);
    if (!up.length) { opsMsg('<span class="st bad">✕</span>Not connected to a broker; try again.'); return; }
    const id = hex(crypto.getRandomValues(new Uint8Array(8)));
    const t = Math.floor(Date.now() / 1000);
    const sig = hex(new Uint8Array(await crypto.subtle.sign("HMAC", OPS.key, enc.encode(`${id}|${t}|${cmd}`))));
    const payload = JSON.stringify({ v: V, id, t, cmd, sig });
    up.forEach((c) => c.publish(ROOT + "/cmd", payload, { qos: 1 }));
    OPS.pending[id] = cmd;
    opsMsg(`Sent “${esc(LABELS[cmd])}”, waiting for the lab laptop…`);
    setTimeout(() => {
      if (OPS.pending[id]) {
        delete OPS.pending[id];
        opsMsg('<span class="st warn">!</span>No answer from the lab laptop in 20 s: the bridge may be offline. Nothing was recorded.');
      }
    }, 20000);
  }
  function onAck(m) {
    if (!m || typeof m.id !== "string" || !OPS.pending[m.id]) return;
    const cmd = OPS.pending[m.id];
    delete OPS.pending[m.id];
    if (m.ok) opsMsg(`<span class="st good">✓</span>“${esc(LABELS[cmd])}” recorded by the lab laptop at ${hhmmss(m.at)}.`);
    else {
      opsMsg(`<span class="st bad">✕</span>Refused: ${esc(m.reason || "unknown reason")}.`);
      if (/passphrase/.test(m.reason || "")) { S.opsChangePass = true; opsUI(); }
    }
  }
  function opsState() {
    const o = S.status && S.status.operator;
    if (!o) { $("ops-sensors").textContent = ""; $("ops-present").textContent = ""; return; }
    const t = now();
    $("ops-sensors").innerHTML = o.sensors ? `${o.sensors === "on" ? "on" : "off"} since ${hhmm(o.sensors_t)} (${dur(t - o.sensors_t)})` +
      (o.sensors === "off" ? (t - o.sensors_t >= 3600 ? ' · <span class="st good">✓</span>off for 1 h or more' : " · not yet 1 h") : "") : "not recorded yet";
    $("ops-present").textContent = o.present == null ? "not recorded yet" : `${o.present ? "at the lab" : "away"} since ${hhmm(o.present_t)}`;
    if (o.pass_set === false) opsMsg('<span class="st warn">!</span>The lab laptop has no passphrase file yet (logger/operator_pass.txt).');
  }
  document.querySelectorAll(".ops [data-cmd]").forEach((b) => b.addEventListener("click", () => sendCmd(b.dataset.cmd)));
  $("ops-save").addEventListener("click", async () => {
    const phrase = $("ops-pass").value;
    if (phrase.length < 6) { opsMsg('<span class="st warn">!</span>Use at least 6 characters.'); return; }
    opsMsg("Saving…");
    const raw = await deriveKey(phrase);
    $("ops-pass").value = "";
    try { localStorage.setItem(KEY_STORE, hex(raw)); } catch { /* private window: kept for this visit only */ }
    S.opsChangePass = false;
    await useKey(raw);
    opsMsg('<span class="st good">✓</span>Saved on this device. The lab laptop checks it on the first button press.');
  });
  (async () => {
    let stored = null;
    try { stored = localStorage.getItem(KEY_STORE); } catch { /* no storage */ }
    if (stored && /^[0-9a-f]{64}$/.test(stored)) await useKey(new Uint8Array(stored.match(/../g).map((h) => parseInt(h, 16))));
    else opsUI();
  })();

  // ------------------------------------------------------------------ controls and start
  document.querySelectorAll(".range button").forEach((b) => b.addEventListener("click", () => {
    S.range = +b.dataset.r;
    document.querySelectorAll(".range button").forEach((x) => x.setAttribute("aria-pressed", String(x === b)));
    lastCharts = 0; paint();
  }));
  $("lg-mos").innerHTML = $("lg-ramp").innerHTML = SENSORS.map((s) => `<span><i style="background:var(${s.c})"></i>${s.name}</span>`).join("");
  window.addEventListener("resize", () => { lastCharts = 0; S.rampDirty = true; paint(); });
  setInterval(paint, 1000);
  connect();
  paint();
})();
