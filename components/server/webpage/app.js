// SkateSense web app - vanilla JS, no external dependencies (works fully offline).
//
// Skateboard features talk to the device over one WebSocket (/ws, protocol in
// components/server/skate_api.h). Wi-Fi configuration and OTA keep the REST
// endpoints of the reused server component. The export is a plain download
// (GET /api/export).

// When the device serves this page (its hotspot IP, skatesense.local or the
// SoftAP 192.168.111.1), talk to whichever address it was opened from. Only a
// locally opened copy (file://) falls back to the SoftAP default address.
const SERVED_BY_DEVICE = location.protocol.startsWith("http");
let API_URL = SERVED_BY_DEVICE ? location.origin : "http://192.168.111.1";

// Inline the icon sprite (icons.svg) into the DOM so <use href="#icon-..."> works.
fetch("icons.svg")
  .then(res => res.text())
  .then(svg => { document.getElementById("icon-sprite-container").innerHTML = svg; })
  .catch(e => console.error("Failed to load icon sprite:", e));

/** Renders a check/x icon + message as HTML, for status lines that report success/failure. */
function statusIcon(ok, message) {
  const icon = ok ? "icon-check" : "icon-x";
  return `<svg class="icon"><use href="#${icon}"></use></svg>${message}`;
}

import { Board3D, noseChoices } from "./board3d.js";

const $ = id => document.getElementById(id);

function esc(s) {
  return String(s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}

/** "pop_shove_it" -> "Pop shove it" */
function pretty(name) {
  const s = String(name).replace(/_/g, " ");
  return s.charAt(0).toUpperCase() + s.slice(1);
}

function fmtBytes(b) {
  if (b >= 1048576) return (b / 1048576).toFixed(2) + " MB";
  if (b >= 1024) return Math.round(b / 1024) + " KB";
  return b + " B";
}

// ======================================================================
// App state
// ======================================================================

const LS = {
  get: (k, d) => { try { const v = localStorage.getItem("ss_" + k); return v === null ? d : v; } catch (e) { return d; } },
  set: (k, v) => { try { localStorage.setItem("ss_" + k, v); } catch (e) { /* private mode */ } },
};

const app = {
  hello: null,           // firmware constants
  labels: { trick: [], quality: [], obstacle: [] },
  state: null,           // last "state" message
  previewSeq: 0,         // seq of the capture currently shown in the label panel
  noticeSeq: null,
  samplesRev: -1,        // dataset rev of the rendered sample list
  samples: [],
  compareSel: new Set(), // ids ticked for comparison in the dataset tab
  sampleDataReqs: new Map(), // id -> { resolve, reject }, awaiting a "sample_data" reply
  live: [],              // recent live samples [ax,ay,az,gx,gy,gz]
  liveDirty: false,
  preview: null,         // { d: [...], trig }
  trim: null,            // { start, end } indices into preview.d, end exclusive; null = no trim
  test: [],              // latest model test results, oldest first (see skate_api.h)
  testCapture: null,     // { id, d, trig } capture of the latest test result
  testLastId: 0,         // newest result id already shown (to flash new ones)
  testLoaded: false,     // a "test" message arrived since the page loaded
};
const LIVE_POINTS = 250;   // 10 s at 25 Hz

const QUALITY_CLASS = { clean: "q-clean", sketchy: "q-sketchy", fail: "q-fail", bail: "q-bail" };

// ======================================================================
// WebSocket with automatic reconnect
// ======================================================================

let ws = null;
let wsRetryMs = 1000;
let wsLastRx = 0;
let wsRetryTimer = null;

function wsUrl() {
  return API_URL.replace(/^http/, "ws") + "/ws";
}

function connect() {
  clearTimeout(wsRetryTimer);
  try { ws = new WebSocket(wsUrl()); } catch (e) { scheduleReconnect(); return; }

  ws.onopen = () => {
    wsRetryMs = 1000;
    wsLastRx = Date.now();
    setConnected(true);
    send({ cmd: "hello" });
  };
  ws.onmessage = ev => {
    wsLastRx = Date.now();
    let msg;
    try { msg = JSON.parse(ev.data); } catch (e) { console.warn("bad frame", e); return; }
    handleMessage(msg);
  };
  ws.onclose = () => { setConnected(false); scheduleReconnect(); };
  ws.onerror = () => { try { ws.close(); } catch (e) { /* ignore */ } };
}

function scheduleReconnect() {
  clearTimeout(wsRetryTimer);
  wsRetryTimer = setTimeout(connect, wsRetryMs);
  wsRetryMs = Math.min(wsRetryMs * 2, 5000);
}

// The device sends a state heartbeat every 2 s; silence means the link is
// gone (e.g. walked out of hotspot range) even if the socket looks open.
setInterval(() => {
  if (ws && ws.readyState === WebSocket.OPEN && Date.now() - wsLastRx > 6000) {
    console.log("WebSocket silent - reconnecting");
    try { ws.close(); } catch (e) { /* ignore */ }
    setConnected(false);
    scheduleReconnect();
  }
}, 2000);

// Phones suspend background tabs; reconnect immediately when back.
document.addEventListener("visibilitychange", () => {
  if (!document.hidden && (!ws || ws.readyState !== WebSocket.OPEN)) connect();
});

function send(obj) {
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    toast("Not connected - wait for reconnect", "warn");
    return false;
  }
  ws.send(JSON.stringify(obj));
  return true;
}

function setConnected(on) {
  const c = $("conn");
  c.className = "conn " + (on ? "on" : "off");
  c.textContent = on ? "connected" : "offline";
  document.querySelectorAll("[data-needs-ws]").forEach(el => { el.disabled = !on; });
  if (!on) { renderBanner(); renderTestBanner(); }
}

function handleMessage(m) {
  switch (m.t) {
    case "hello":   onHello(m); break;
    case "labels":  setLabels(m.labels); break;
    case "state":   onState(m); break;
    case "live":    onLive(m.d); break;
    case "capture": onCapture(m); break;
    case "samples": onSamples(m); break;
    case "sample_data": onSampleData(m); break;
    case "test":    onTestResults(m.results || []); break;
    case "test_capture": onTestCapture(m); break;
    case "info":    onInfo(m); break;
    case "error":   toast(m.msg, "error"); break;
    default: break;
  }
}

// ======================================================================
// Toast
// ======================================================================

let toastTimer = null;
function toast(msg, level = "info") {
  const t = $("toast");
  t.textContent = msg;
  t.className = "toast " + level;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add("hidden"), level === "error" ? 5000 : 3000);
}

// ======================================================================
// Labels (dropdowns, quality buttons, editor)
// ======================================================================

function onHello(m) {
  app.hello = m;
  setLabels(m.labels);
  const tl = m.thr_limits;
  if (tl) {
    $("thrGyro").min = tl.gyro[0]; $("thrGyro").max = tl.gyro[1];
    $("thrAcc").min = tl.acc[0];   $("thrAcc").max = tl.acc[1];
    if (tl.hold) { $("thrHold").min = tl.hold[0]; $("thrHold").max = tl.hold[1]; }
  }
  $("riderInput").maxLength = m.rider_max || 31;
  board3d.setScales(m.acc_lsb_per_g, m.gyro_lsb_per_dps, (m.live_decim || 8) / (m.rate || 200));
  renderTestModel();
  // Tab data requested before the socket was open (page load, reconnect).
  if (activeTab() === "test") send({ cmd: "get_test" });
  if (activeTab() === "settings") send({ cmd: "get_info" });
  if (activeTab() === "dataset") send({ cmd: "get_samples" });
}

function fillSelect(sel, names, preferred) {
  const current = preferred !== undefined ? preferred : sel.value;
  sel.innerHTML = names.map(n => `<option value="${esc(n)}">${esc(pretty(n))}</option>`).join("");
  if (names.includes(current)) sel.value = current;
}

function setLabels(labels) {
  app.labels = labels;
  const s = app.state;
  const session = s && s.session;
  fillSelect($("trickSelect"), labels.trick, session ? s.trick : LS.get("trick", $("trickSelect").value));
  fillSelect($("obstacleSelect"), labels.obstacle || [], session ? s.obstacle : LS.get("obstacle", $("obstacleSelect").value));
  renderQualityButtons();
  renderLabelsEditor();
  renderDatasetFilter();
  renderCounts();
}

function renderQualityButtons() {
  $("qualityButtons").innerHTML = app.labels.quality
    .map((q, i) => `<button class="btn ${QUALITY_CLASS[q] || ""}" data-quality="${esc(q)}" data-needs-ws>${esc(pretty(q))}` +
                    (i < 9 ? `<span class="kbd">${i + 1}</span>` : "") + `</button>`)
    .join("");
}

$("qualityButtons").addEventListener("click", ev => {
  const b = ev.target.closest("button[data-quality]");
  if (!b) return;
  // Apply the trick currently in the dropdown (may have been corrected after landing).
  const trick = $("trickSelect").value;
  if (app.state && trick !== app.state.trick) send({ cmd: "select_trick", trick });
  const cmd = { cmd: "label", quality: b.dataset.quality };
  // Only send a range when the user actually dragged a handle - the device
  // treats a missing/full range as "keep the whole capture".
  if (app.trim) Object.assign(cmd, { trim_start: app.trim.start, trim_end: app.trim.end });
  send(cmd);
});

/** Normalizes user input into a label name: lowercase, [a-z0-9_]. */
function toLabelName(s) {
  const max = (app.hello && app.hello.label_name_max) || 23;
  return s.trim().toLowerCase()
    .normalize("NFD").replace(/[̀-ͯ]/g, "")
    .replace(/[\s\-]+/g, "_").replace(/[^a-z0-9_]/g, "")
    .slice(0, max);
}

const LABEL_CATS = [
  { cat: "trick", title: "Tricks (Edge Impulse classes)" },
  { cat: "quality", title: "Landing qualities" },
  { cat: "obstacle", title: "Obstacles" },
];

function renderLabelsEditor() {
  if (drag.active) { drag.renderPending = true; return; }   // never rebuild under the finger
  $("labelsEditor").innerHTML = LABEL_CATS.map(({ cat, title }) => {
    const names = app.labels[cat] || [];
    const tiles = names.map(n => `
      <div class="tile" data-name="${esc(n)}" title="${esc(n)}">
        <span class="tile-grip" aria-hidden="true">&#x2807;</span>
        <span class="tile-name">${esc(pretty(n))}</span>
        <button class="tile-rm" data-op="remove" data-cat="${cat}" data-name="${esc(n)}"
                ${names.length <= 1 ? "disabled" : ""} aria-label="Remove ${esc(n)}">&times;</button>
      </div>`).join("");
    return `
      <div class="label-cat">
        <h3>${title}</h3>
        <div class="tiles" data-cat="${cat}">${tiles}</div>
        <div class="label-add">
          <input type="text" placeholder="New ${cat}" data-add-input="${cat}" autocomplete="off" autocapitalize="none">
          <button class="btn small" data-op="add" data-cat="${cat}" data-needs-ws>Add</button>
        </div>
        <button class="linklike" data-op="reset" data-cat="${cat}">Reset ${cat} list to defaults</button>
      </div>`;
  }).join("");
}

$("labelsEditor").addEventListener("click", ev => {
  const b = ev.target.closest("button[data-op]");
  if (!b) return;
  const { op, cat, name } = b.dataset;
  if (op === "add") {
    const input = document.querySelector(`[data-add-input="${cat}"]`);
    const n = toLabelName(input.value);
    if (!n) { toast("Use letters, digits or _", "warn"); return; }
    if (send({ cmd: "label_add", cat, name: n })) input.value = "";
  } else if (op === "remove") {
    if (confirm(`Remove ${cat} "${pretty(name)}"? Samples already recorded keep it.`)) send({ cmd: "label_remove", cat, name });
  } else if (op === "reset") {
    if (confirm(`Reset the ${cat} list to the firmware defaults?`)) send({ cmd: "label_reset", cat });
  }
});

// ---- Reordering label tiles by drag & drop --------------------------------
// Pointer Events cover mouse and touch with one code path (HTML5 drag & drop
// does not work on phones). Mouse: press and move. Touch: hold ~300 ms, then
// move; moving the finger earlier scrolls the page as usual. The tiles are
// re-ordered live in the DOM; on release the new order is sent once.

const drag = { tile: null, list: null, pointerId: null, startX: 0, startY: 0, timer: null,
               active: false, before: "", renderPending: false };

const tileOrder = list => [...list.querySelectorAll(".tile")].map(t => t.dataset.name);

$("labelsEditor").addEventListener("pointerdown", ev => {
  const tile = ev.target.closest(".tile");
  if (!tile || ev.target.closest("button") || (ev.pointerType === "mouse" && ev.button !== 0)) return;
  if (!ws || ws.readyState !== WebSocket.OPEN) return;
  cancelDrag();
  Object.assign(drag, { tile, list: tile.parentElement, pointerId: ev.pointerId,
                        startX: ev.clientX, startY: ev.clientY, before: tileOrder(tile.parentElement).join(",") });
  if (ev.pointerType !== "mouse") drag.timer = setTimeout(startDrag, 300);
});

function startDrag() {
  clearTimeout(drag.timer);
  if (!drag.tile) return;
  drag.active = true;
  drag.tile.classList.add("dragging");
  drag.list.classList.add("sorting");
  try { drag.tile.setPointerCapture(drag.pointerId); } catch (e) { /* pointer already gone */ }
  if (navigator.vibrate) navigator.vibrate(25);
}

function cancelDrag() {
  clearTimeout(drag.timer);
  if (drag.tile) drag.tile.classList.remove("dragging");
  if (drag.list) drag.list.classList.remove("sorting");
  const rerender = drag.renderPending;
  Object.assign(drag, { tile: null, list: null, pointerId: null, active: false, renderPending: false });
  if (rerender) renderLabelsEditor();
}

document.addEventListener("pointermove", ev => {
  if (!drag.tile || ev.pointerId !== drag.pointerId) return;
  if (!drag.active) {
    const moved = Math.hypot(ev.clientX - drag.startX, ev.clientY - drag.startY);
    if (ev.pointerType === "mouse") { if (moved > 5) startDrag(); else return; }
    else { if (moved > 10) cancelDrag(); return; }   // moved before the hold: it is a scroll
  }
  const el = document.elementFromPoint(ev.clientX, ev.clientY);
  const over = el && el.closest(".tile");
  if (!over || over === drag.tile || over.parentElement !== drag.list) return;
  const tiles = [...drag.list.children];
  if (tiles.indexOf(over) > tiles.indexOf(drag.tile)) over.after(drag.tile); else over.before(drag.tile);
});

document.addEventListener("pointerup", ev => {
  if (!drag.tile || ev.pointerId !== drag.pointerId) return;
  if (drag.active) {
    const cat = drag.list.dataset.cat;
    const names = tileOrder(drag.list);
    if (names.join(",") !== drag.before) {
      app.labels[cat] = names;            // show the new order right away
      send({ cmd: "label_reorder", cat, names });
    }
  }
  cancelDrag();
});
document.addEventListener("pointercancel", ev => { if (ev.pointerId === drag.pointerId) cancelDrag(); });

// While dragging on a touch screen, the finger must not scroll the page.
document.addEventListener("touchmove", ev => { if (drag.active) ev.preventDefault(); }, { passive: false });
// No long-press context menu / text selection on tiles.
$("labelsEditor").addEventListener("contextmenu", ev => { if (ev.target.closest(".tile")) ev.preventDefault(); });

$("labelsEditor").addEventListener("keydown", ev => {
  if (ev.key === "Enter" && ev.target.dataset.addInput) {
    document.querySelector(`button[data-op="add"][data-cat="${ev.target.dataset.addInput}"]`).click();
  }
});

// ======================================================================
// Record tab
// ======================================================================

$("riderInput").value = LS.get("rider", "");

// ---- Stance switch (regular / goofy), remembered per rider name ----------
function getStance() { return $("stanceSwitch").dataset.stance === "goofy" ? "goofy" : "regular"; }
function setStance(v) {
  const sw = $("stanceSwitch");
  sw.dataset.stance = v === "goofy" ? "goofy" : "regular";
  sw.setAttribute("aria-checked", String(v === "goofy"));
}
const riderKey = r => "stance_" + r.trim().toLowerCase();
setStance(LS.get(riderKey($("riderInput").value), LS.get("stance", "regular")));

function onStanceChanged() {
  rememberMeta();
  if (app.state && app.state.session && sessionMeta().rider) {
    send(Object.assign({ cmd: "session_start", unix_ms: Date.now() }, sessionMeta()));
  }
}
$("stanceSwitch").addEventListener("click", ev => {
  // Tapping one side selects it; tapping the selected side toggles.
  const opt = ev.target.closest("[data-opt]");
  const next = opt && opt.dataset.opt !== getStance() ? opt.dataset.opt : (getStance() === "goofy" ? "regular" : "goofy");
  setStance(next);
  onStanceChanged();
});
// A known rider brings back their stance.
$("riderInput").addEventListener("input", () => {
  const saved = LS.get(riderKey($("riderInput").value), null);
  if (saved && saved !== getStance()) setStance(saved);
});

function sessionMeta() {
  return {
    rider: $("riderInput").value.trim(),
    stance: getStance(),
    obstacle: $("obstacleSelect").value,
    trick: $("trickSelect").value,
  };
}

function rememberMeta() {
  const m = sessionMeta();
  LS.set("rider", m.rider); LS.set("obstacle", m.obstacle); LS.set("trick", m.trick);
  LS.set("stance", m.stance);
  if (m.rider) LS.set(riderKey(m.rider), m.stance);
}

$("btnSession").addEventListener("click", () => {
  const s = app.state;
  if (s && s.session) {
    if (s.pending && !confirm("A capture is waiting for a label. Stop anyway (it will be discarded)?")) return;
    send({ cmd: "session_stop" });
    return;
  }
  const m = sessionMeta();
  if (!m.rider) { toast("Enter the rider name", "warn"); $("riderInput").focus(); return; }
  rememberMeta();
  send(Object.assign({ cmd: "session_start", unix_ms: Date.now() }, m));
});

// Changing the rider, stance or obstacle during a session updates the session (same command).
for (const id of ["riderInput", "obstacleSelect"]) {
  $(id).addEventListener("change", () => {
    rememberMeta();
    if (app.state && app.state.session && sessionMeta().rider) {
      send(Object.assign({ cmd: "session_start", unix_ms: Date.now() }, sessionMeta()));
    }
  });
}

$("trickSelect").addEventListener("change", () => {
  rememberMeta();
  if (app.state && app.state.session) send({ cmd: "select_trick", trick: $("trickSelect").value });
  renderCounts();
});

$("btnSkip").addEventListener("click", () => send({ cmd: "skip" }));

// Keyboard shortcuts (PC layout): 1..9 = quality buttons in order, S = skip,
// U = undo last. Ignored while typing in a field or with modifier keys.
document.addEventListener("keydown", ev => {
  if (ev.ctrlKey || ev.metaKey || ev.altKey || ev.repeat) return;
  if (ev.target.closest("input, select, textarea") || activeTab() !== "record") return;
  const key = ev.key.toLowerCase();
  const pending = app.state && app.state.pending;
  if (/^[1-9]$/.test(key) && pending) {
    const b = $("qualityButtons").querySelectorAll("button[data-quality]")[Number(key) - 1];
    if (b && !b.disabled) { b.click(); ev.preventDefault(); }
  } else if (key === "s" && pending) {
    $("btnSkip").click(); ev.preventDefault();
  } else if (key === "u") {
    undo(); ev.preventDefault();
  }
});
function undo() {
  const s = app.state;
  if (!s || !s.last_id) { toast("Nothing to undo", "warn"); return; }
  if (confirm(`Undo the last saved sample (#${s.last_id})?`)) send({ cmd: "undo" });
}
$("btnUndo").addEventListener("click", undo);
$("btnUndoPanel").addEventListener("click", undo);

function onState(s) {
  const prev = app.state;
  app.state = s;

  // Notice -> toast (skip the one already shown before a reconnect)
  if (app.noticeSeq !== null && s.notice.seq !== app.noticeSeq && s.notice.msg) toast(s.notice.msg, s.notice.level);
  app.noticeSeq = s.notice.seq;

  // Keep the selects in sync with the device while a session runs
  // (another phone may have changed them).
  if (s.session) {
    if (document.activeElement !== $("trickSelect")) $("trickSelect").value = s.trick;
    if (document.activeElement !== $("obstacleSelect") && s.obstacle) $("obstacleSelect").value = s.obstacle;
    if (document.activeElement !== $("riderInput") && s.rider) $("riderInput").value = s.rider;
    if (s.stance) setStance(s.stance);
  }

  // Capture handling: request the preview if we have not seen this capture.
  if (s.pending) {
    if (app.previewSeq !== s.pending.seq) send({ cmd: "get_capture" });
  } else {
    app.previewSeq = 0;
    app.preview = null;
    board3d.clearReplay();
  }
  setMount(s.imu.mount || "");

  // Thresholds (do not overwrite while the user is typing)
  if (document.activeElement !== $("thrGyro")) $("thrGyro").value = s.thr.gyro_dps;
  if (document.activeElement !== $("thrAcc")) $("thrAcc").value = s.thr.acc_g;
  if (document.activeElement !== $("thrHold")) $("thrHold").value = s.thr.hold_ms;
  $("btnCalibrate").disabled = s.calibrating;
  if (s.imu.mount !== undefined) $("calibInfo").textContent = s.imu.mount ? `mount ${s.imu.mount}` : "not calibrated";
  $("btnCalibrate").textContent = s.calibrating ? "Calibrating... keep still" : "Calibrate";

  renderBanner();
  renderTestState();
  renderLabelPanel();
  if (!prev || prev.rev !== s.rev || prev.total !== s.total || JSON.stringify(prev.counts) !== JSON.stringify(s.counts)) renderCounts();
  renderDatasetStats();
  if (s.rev !== app.samplesRev && activeTab() === "dataset") send({ cmd: "get_samples" });
}

function renderBanner() {
  const b = $("statusBanner"), t = $("statusText"), sub = $("statusSub");
  const s = app.state;
  const online = ws && ws.readyState === WebSocket.OPEN;
  if (!online || !s) {
    b.className = "banner offline"; t.textContent = "OFFLINE";
    sub.textContent = "Reconnecting... captures are kept on the device";
    return;
  }
  if (s.calibrating) { b.className = "banner idle"; t.textContent = "CALIBRATING"; sub.textContent = "Keep the board flat and still"; }
  else if (!s.imu.ok) { b.className = "banner offline"; t.textContent = "NO IMU"; sub.textContent = "MPU6050 not found - check wiring (Settings > Device)"; }
  else if (s.state === "PENDING_LABEL") { b.className = "banner pending"; t.textContent = "CAPTURED"; sub.textContent = "Choose a label below"; }
  else if (s.state === "ARMED") { b.className = "banner armed"; t.textContent = "ARMED"; sub.textContent = `${pretty(s.trick)} - go!`; }
  else if (s.state === "TESTING") { b.className = "banner idle"; t.textContent = "MODEL TEST"; sub.textContent = "A model test is running (Test tab) - stop it to record"; }
  else { b.className = "banner idle"; t.textContent = "IDLE"; sub.textContent = "Start a session to arm the trigger"; }

  const btn = $("btnSession");
  btn.textContent = s.session ? "Stop session" : "Start session";
  btn.className = "btn big " + (s.session ? "stop" : "primary");
  btn.disabled = !s.session && s.state === "TESTING";
}

function renderLabelPanel() {
  const s = app.state;
  const panel = $("labelPanel");
  if (!s || !s.pending) { panel.classList.add("hidden"); return; }
  panel.classList.remove("hidden");
  const p = s.pending;
  $("captureInfo").textContent = `Capture #${p.seq} - peak ${p.peak_gyro} dps / ${p.peak_acc} g (${p.trigger})`;
  $("autoSkip").textContent = p.auto_skip_ms > 0 ? `auto-skip in ${Math.ceil(p.auto_skip_ms / 1000)} s` : "";
  if (app.preview) drawChart($("previewChart"), app.preview.d, { trigger: app.preview.trig });
  renderTrim();
}

function onCapture(m) {
  const isNew = m.seq !== app.previewSeq;
  app.previewSeq = m.seq;
  app.preview = { d: m.d, trig: m.trigger_index, decim: m.decim || 1 };
  app.trim = null; // each new capture starts untrimmed - trick length varies, so no fixed default
  board3d.setReplay(m.d, (m.decim || 1) / ((app.hello && app.hello.rate) || 200), m.trigger_index, m.seq);
  render3dButtons();
  renderLabelPanel();
  if (isNew) {
    if (navigator.vibrate) navigator.vibrate([150, 80, 150]);
    if (activeTab() === "record") $("labelPanel").scrollIntoView({ behavior: "smooth", block: "start" });
  }
}

function renderCounts() {
  const s = app.state;
  const counts = (s && s.counts) || [];
  const tricks = [...app.labels.trick];
  const quals = [...app.labels.quality];
  for (const [t, q] of counts) {
    if (!tricks.includes(t)) tricks.push(t);
    if (!quals.includes(q)) quals.push(q);
  }
  const map = {};
  for (const [t, q, n] of counts) map[t + "|" + q] = n;
  const cur = $("trickSelect").value;
  let html = `<table><thead><tr><th>Trick</th>${quals.map(q => `<th class="num">${esc(pretty(q))}</th>`).join("")}<th class="num">Total</th></tr></thead><tbody>`;
  for (const t of tricks) {
    let total = 0;
    const cells = quals.map(q => { const n = map[t + "|" + q] || 0; total += n; return `<td class="num ${n ? "" : "zero"}">${n}</td>`; }).join("");
    html += `<tr class="${t === cur ? "current" : ""}"><td>${esc(pretty(t))}</td>${cells}<td class="num"><b>${total}</b></td></tr>`;
  }
  html += "</tbody></table>";
  $("countsTable").innerHTML = html;
}

// ======================================================================
// Charts (canvas)
// ======================================================================

const AXIS_COLORS = ["#ff5c5c", "#4cff7a", "#4cb8ff"];

function onLive(rows) {
  board3d.pushLive(rows);
  for (const r of rows) app.live.push(r);
  if (app.live.length > LIVE_POINTS) app.live.splice(0, app.live.length - LIVE_POINTS);
  app.liveDirty = true;
}

// Live frames arrive ~5x per second, so a 10 Hz redraw is plenty (and,
// unlike requestAnimationFrame, also runs in headless test browsers).
setInterval(() => {
  const tab = activeTab();
  if (app.liveDirty && (tab === "record" || tab === "test") && !document.hidden) {
    drawChart($(tab === "test" ? "testLiveChart" : "liveChart"), app.live, { points: LIVE_POINTS });
    app.liveDirty = false;
  }
}, 100);

/**
 * Two stacked panels: acceleration (g) on top, angular rate (dps) below,
 * X/Y/Z colored. Ranges grow with the data (min +-2 g / +-250 dps).
 */
function drawChart(canvas, data, opts = {}) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const accLsb = (app.hello && app.hello.acc_lsb_per_g) || 2048;
  const gyrLsb = (app.hello && app.hello.gyro_lsb_per_dps) || 16.4;
  const n = opts.points || data.length;
  const panelH = (h - 6) / 2;
  const panels = [
    { off: 0, scale: accLsb, min: 2, unit: "g", y0: 0 },
    { off: 3, scale: gyrLsb, min: 250, unit: "dps", y0: panelH + 6 },
  ];

  ctx.font = "12px system-ui, sans-serif";
  for (const p of panels) {
    let peak = p.min;
    for (const r of data) for (let a = 0; a < 3; a++) peak = Math.max(peak, Math.abs(r[p.off + a] / p.scale));
    const range = niceRange(peak);
    const yOf = v => p.y0 + panelH / 2 - (v / range) * (panelH / 2 - 4);

    ctx.strokeStyle = "#333"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(0, yOf(0)); ctx.lineTo(w, yOf(0)); ctx.stroke();
    ctx.fillStyle = "#888";
    ctx.fillText(`+${range} ${p.unit}`, 4, p.y0 + 12);
    ctx.fillText(`-${range}`, 4, p.y0 + panelH - 4);

    for (let a = 0; a < 3; a++) {
      ctx.strokeStyle = AXIS_COLORS[a]; ctx.lineWidth = 2;
      ctx.beginPath();
      const start = n - data.length;
      data.forEach((r, i) => {
        const x = ((start + i) / Math.max(n - 1, 1)) * w;
        const y = yOf(r[p.off + a] / p.scale);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }

  if (opts.trigger !== undefined && data.length > 1) {
    const x = (opts.trigger / (data.length - 1)) * w;
    ctx.strokeStyle = "#ffd400"; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    ctx.setLineDash([]);
  }
}

function niceRange(v) {
  const steps = [1, 2, 4, 8, 16, 250, 500, 1000, 2000, 4000];
  for (const s of steps) if (v <= s) return s;
  return Math.ceil(v);
}

// ======================================================================
// Trim handles on the capture preview (shorten/lengthen the saved sample)
// ======================================================================

// Shade elements are rebuilt on every render; only the two handle divs are fixed in the DOM.
function clearTrimShades() {
  $("trimWrap").querySelectorAll(".trim-shade").forEach(el => el.remove());
}

function trimRange() {
  const n = app.preview ? app.preview.d.length : 0;
  return app.trim || { start: 0, end: n };
}

function renderTrim() {
  const wrap = $("trimWrap");
  clearTrimShades();
  if (!app.preview || app.preview.d.length < 2) {
    $("trimHandle0").classList.add("hidden");
    $("trimHandle1").classList.add("hidden");
    $("trimInfo").textContent = "";
    $("btnTrimReset").classList.add("hidden");
    return;
  }
  const n = app.preview.d.length;
  const { start, end } = trimRange();
  const w = wrap.clientWidth;
  const xOf = i => (i / (n - 1)) * w;

  $("trimHandle0").classList.remove("hidden");
  $("trimHandle1").classList.remove("hidden");
  $("trimHandle0").style.left = xOf(start) + "px";
  $("trimHandle1").style.left = xOf(end - 1) + "px";

  if (start > 0) {
    const shade = document.createElement("div");
    shade.className = "trim-shade";
    shade.style.left = "0"; shade.style.width = xOf(start) + "px";
    wrap.appendChild(shade);
  }
  if (end < n) {
    const shade = document.createElement("div");
    shade.className = "trim-shade";
    shade.style.left = xOf(end - 1) + "px"; shade.style.right = "0";
    wrap.appendChild(shade);
  }

  const trimmed = start > 0 || end < n;
  const rate = (app.hello && app.hello.rate) || 200;
  const decim = (app.preview && app.preview.decim) || 1;
  const ms = Math.round((end - start) * decim / rate * 1000);
  $("trimInfo").textContent = trimmed ? `Trimmed to ${ms} ms (drag the handles to adjust)` : `${ms} ms - drag the handles to trim`;
  $("btnTrimReset").classList.toggle("hidden", !trimmed);
}

// Pointer drag on either handle. Dragging past the other handle swaps which
// edge it controls, so the user can freely narrow the range from both sides.
let trimDrag = null; // { edge: 0|1, pointerId }

function trimPointerToIndex(clientX) {
  const wrap = $("trimWrap");
  const n = app.preview.d.length;
  const rect = wrap.getBoundingClientRect();
  const frac = Math.min(1, Math.max(0, (clientX - rect.left) / rect.width));
  return Math.round(frac * (n - 1));
}

function onTrimPointerDown(ev) {
  if (!app.preview) return;
  const handle = ev.currentTarget;
  trimDrag = { edge: Number(handle.dataset.edge), pointerId: ev.pointerId };
  handle.classList.add("dragging");
  try { handle.setPointerCapture(ev.pointerId); } catch (e) { /* pointer already gone */ }
  ev.preventDefault();
}

function onTrimPointerMove(ev) {
  if (!trimDrag || ev.pointerId !== trimDrag.pointerId || !app.preview) return;
  const n = app.preview.d.length;
  const idx = trimPointerToIndex(ev.clientX);
  let { start, end } = trimRange();
  if (trimDrag.edge === 0) start = idx; else end = idx + 1;
  // Crossing the other handle swaps roles instead of collapsing the range.
  if (start >= end) {
    if (trimDrag.edge === 0) { start = end - 1; end = idx + 1; trimDrag.edge = 1; }
    else { end = start + 1; start = idx; trimDrag.edge = 0; }
    $("trimHandle0").classList.toggle("dragging", trimDrag.edge === 0);
    $("trimHandle1").classList.toggle("dragging", trimDrag.edge === 1);
  }
  start = Math.max(0, Math.min(start, n - 2));
  end = Math.max(start + 1, Math.min(end, n));
  app.trim = { start, end };
  renderTrim();
}

function onTrimPointerUp(ev) {
  if (!trimDrag || ev.pointerId !== trimDrag.pointerId) return;
  $("trimHandle0").classList.remove("dragging");
  $("trimHandle1").classList.remove("dragging");
  trimDrag = null;
}

for (const id of ["trimHandle0", "trimHandle1"]) {
  $(id).addEventListener("pointerdown", onTrimPointerDown);
  $(id).addEventListener("pointermove", onTrimPointerMove);
  $(id).addEventListener("pointerup", onTrimPointerUp);
  $(id).addEventListener("pointercancel", onTrimPointerUp);
}
$("btnTrimReset").addEventListener("click", () => { app.trim = null; renderTrim(); });

window.addEventListener("resize", () => { app.liveDirty = true; renderLabelPanel(); });

// ======================================================================
// 3D board view (board3d.js): live orientation, replay of the pending capture
// ======================================================================

const board3d = new Board3D($("board3d"));
const SPEEDS = [0.5, 0.25, 1];
board3d.speed = Number(LS.get("3d_speed", "0.5")) || 0.5;
let mount3d = null;

function update3dActive() {
  board3d.active = LS.get("3d_show", "1") === "1" && activeTab() === "record" && !document.hidden;
}

function render3dButtons() {
  const shown = LS.get("3d_show", "1") === "1";
  $("board3d").classList.toggle("hidden", !shown);
  $("b3dReset").classList.toggle("hidden", !shown);
  $("b3dSpeed").classList.toggle("hidden", !shown || !board3d.replay);
  $("b3dSpeed").innerHTML = `${board3d.speed}&times;`;
  $("b3dToggle").textContent = shown ? "Hide" : "Show 3D";
  update3dActive();
}

/** Calibrated up axis from the device + the nose axis chosen in Settings. */
function setMount(mount) {
  if (mount === mount3d) return;
  mount3d = mount;
  const choices = noseChoices(mount || "+Z");
  const saved = LS.get("nose_axis", "+X");
  $("noseAxis").innerHTML = choices.map(c => `<option value="${c}">${c}</option>`).join("");
  $("noseAxis").value = choices.includes(saved) ? saved : choices[0];
  board3d.setAxes(mount, $("noseAxis").value);
}

$("noseAxis").addEventListener("change", () => {
  LS.set("nose_axis", $("noseAxis").value);
  board3d.setAxes(mount3d || "", $("noseAxis").value);
});
$("b3dToggle").addEventListener("click", () => { LS.set("3d_show", LS.get("3d_show", "1") === "1" ? "0" : "1"); render3dButtons(); });
$("b3dReset").addEventListener("click", () => board3d.resetView());
$("b3dSpeed").addEventListener("click", () => {
  board3d.speed = SPEEDS[(SPEEDS.indexOf(board3d.speed) + 1) % SPEEDS.length];
  LS.set("3d_speed", String(board3d.speed));
  render3dButtons();
});
document.addEventListener("visibilitychange", update3dActive);
setMount("");
render3dButtons();

// ======================================================================
// Test tab: the trick classifier running on the board
// ======================================================================

$("btnTestLog").href = `${API_URL}/api/test_log`;
$("testRider").value = LS.get("test_rider", LS.get("rider", ""));

/** Model labels from hello.model, in the order of the result scores. */
function modelLabels() {
  return (app.hello && app.hello.model && app.hello.model.labels) || [];
}

function renderTestModel() {
  const m = app.hello && app.hello.model;
  const sel = $("testExpected");
  const cur = sel.value || LS.get("test_expected", "");
  const labels = modelLabels();
  sel.innerHTML = `<option value="">Any (just detect)</option>` +
    labels.map(n => `<option value="${esc(n)}">${esc(pretty(n))}</option>`).join("");
  sel.value = labels.includes(cur) ? cur : "";
  $("testModelInfo").textContent = !m ? "" : m.ok
    ? `Model ${m.name} v${m.version}: ${labels.map(pretty).join(", ")}. Answers below ${Math.round(m.threshold * 100)} % are marked uncertain - the model has no "no trick" class, so it always names one of its tricks.`
    : `The model on the board does not match the capture format - tests are disabled (see the boot log).`;
}

function testMeta() {
  return {
    rider: $("testRider").value.trim(),
    stance: getStance(),               // the stance switch on the Record tab
    expected: $("testExpected").value,
  };
}

$("btnTest").addEventListener("click", () => {
  const s = app.state;
  if (s && s.state === "TESTING") { send({ cmd: "test_stop" }); return; }
  const m = testMeta();
  LS.set("test_rider", m.rider);
  LS.set("test_expected", m.expected);
  send(Object.assign({ cmd: "test_start", unix_ms: Date.now() }, m));
});

$("testExpected").addEventListener("change", () => {
  LS.set("test_expected", $("testExpected").value);
  if (app.state && app.state.state === "TESTING") send({ cmd: "test_expect", expected: $("testExpected").value });
});

$("testRider").addEventListener("change", () => {
  const m = testMeta();
  LS.set("test_rider", m.rider);
  if (app.state && app.state.state === "TESTING") send(Object.assign({ cmd: "test_start", unix_ms: Date.now() }, m));
});

$("btnTestGate").addEventListener("click", () => {
  const a = parseFloat($("testGateAcc").value), g = parseFloat($("testGateGyro").value);
  const max = (app.hello && app.hello.model && app.hello.model.gate_max) || { acc_g: 16, gyro_dps: 2000 };
  if (!(a >= 0 && a <= max.acc_g) || !(g >= 0 && g <= max.gyro_dps)) {
    toast(`Acc 0-${max.acc_g} g, gyro 0-${max.gyro_dps} dps`, "warn");
    return;
  }
  send({ cmd: "test_set_gate", min_acc_g: a, min_gyro_dps: g });
});

$("btnTestSave").addEventListener("click", () => send({ cmd: "test_save" }));

$("btnTestClear").addEventListener("click", () => {
  const t = (app.state && app.state.test) || {};
  const msg = t.unsaved
    ? `Clear the ${t.ram_n} results in RAM? ${t.unsaved} of them are NOT saved to flash and will be lost.`
    : `Clear the ${t.ram_n || 0} results in RAM? (All of them are saved on flash.)`;
  if (confirm(msg)) send({ cmd: "test_clear" });
});

$("btnTestLogClear").addEventListener("click", () => {
  const s = app.state;
  const rows = (s && s.test && s.test.log_rows) || 0;
  if (confirm(`Delete the test log on flash (${rows} rows)? Download it first if you need it. Results in RAM stay.`)) send({ cmd: "test_log_clear" });
});

function renderTestBanner() {
  const b = $("testBanner"), t = $("testStatusText"), sub = $("testStatusSub");
  const s = app.state;
  const online = ws && ws.readyState === WebSocket.OPEN;
  if (!online || !s) {
    b.className = "banner offline"; t.textContent = "OFFLINE"; sub.textContent = "Reconnecting...";
    return;
  }
  const exp = s.test && s.test.expected;
  if (s.calibrating) { b.className = "banner idle"; t.textContent = "CALIBRATING"; sub.textContent = "Keep the board flat and still"; }
  else if (!s.imu.ok) { b.className = "banner offline"; t.textContent = "NO IMU"; sub.textContent = "MPU6050 not found - check wiring (Settings > Device)"; }
  else if (s.test && !s.test.model_ok) { b.className = "banner offline"; t.textContent = "NO MODEL"; sub.textContent = "The model does not match the capture format"; }
  else if (s.state === "TESTING") {
    b.className = "banner armed"; t.textContent = "TESTING";
    sub.textContent = (exp ? `${pretty(exp)} - go!` : "Do any trick - go!") +
      (s.test.rejected ? ` (${s.test.rejected} weak ignored)` : "");
  }
  else if (s.session) { b.className = "banner idle"; t.textContent = "RECORDING"; sub.textContent = "A recording session is running (Record tab) - stop it to test"; }
  else { b.className = "banner idle"; t.textContent = "TEST IDLE"; sub.textContent = "Start a test to classify tricks on the board"; }
}

function renderTestState() {
  const s = app.state;
  if (!s || !s.test) return;
  const tst = s.test;
  const testing = s.state === "TESTING";
  renderTestBanner();

  const btn = $("btnTest");
  btn.textContent = testing ? "Stop test" : "Start test";
  btn.className = "btn big " + (testing ? "stop" : "primary");
  btn.disabled = !testing && (s.session || !tst.model_ok);

  // Keep the fields in sync with the device while a test runs (another phone may change them).
  if (testing) {
    if (document.activeElement !== $("testExpected")) {
      $("testExpected").value = modelLabels().includes(tst.expected) ? tst.expected : "";
    }
    if (document.activeElement !== $("testRider") && tst.rider) $("testRider").value = tst.rider;
  }

  // Detection threshold (do not overwrite while the user is typing)
  if (tst.gate) {
    if (document.activeElement !== $("testGateAcc")) $("testGateAcc").value = tst.gate.acc_g;
    if (document.activeElement !== $("testGateGyro")) $("testGateGyro").value = tst.gate.gyro_dps;
  }
  const lr = tst.last_reject;
  $("testGateInfo").textContent = lr
    ? `Ignored in this test: ${tst.rejected}. Last one: ${lr.acc_g} g / ${lr.gyro_dps} dps (capture #${lr.seq}).`
    : (testing ? "Nothing ignored yet in this test." : "");

  $("testRamN").textContent = tst.ram_max ? `${tst.ram_n}/${tst.ram_max}` : tst.ram_n;
  $("testUnsaved").textContent = tst.unsaved;
  $("testLogRows").textContent = tst.log_rows;
  const save = $("btnTestSave");
  save.textContent = tst.unsaved ? `Save all to flash (${tst.unsaved})` : "All saved to flash";
  save.disabled = !tst.unsaved;
  $("btnTestClear").disabled = !tst.ram_n;
  $("btnTestLogClear").disabled = !tst.log_rows;
  let hint = tst.unsaved
    ? `${tst.unsaved} result(s) only in RAM - lost when the board restarts. `
    : (tst.ram_n ? "Everything in RAM is also on flash. " : "Results are kept in RAM until you save them to flash. ");
  if (tst.dropped) hint += `RAM was full: ${tst.dropped} unsaved result(s) were dropped. `;
  if (tst.log_bytes) hint += `Flash log: ${fmtBytes(tst.log_bytes)}.`;
  $("testSaveHint").textContent = hint;
  $("testAccuracy").textContent = tst.n_expected
    ? `${tst.n_correct}/${tst.n_expected} correct (${Math.round((100 * tst.n_correct) / tst.n_expected)} %)`
    : (tst.n ? `${tst.n} in this test` : "");
}

function onTestResults(results) {
  const newest = results.length ? results[results.length - 1] : null;
  const isNew = !!newest && app.testLoaded && newest.id > app.testLastId;
  app.testLoaded = true;
  app.test = results;
  if (!newest) app.testCapture = null;
  app.testLastId = newest ? newest.id : 0;
  renderTestResult(isNew);
  renderTestTable();
}

function onTestCapture(m) {
  app.testCapture = { id: m.id, d: m.d, trig: m.trigger_index };
  renderTestResult();
}

function fmtClock(r) {
  if (r.t && r.t > 1e12) {
    const d = new Date(r.t);
    const p = n => String(n).padStart(2, "0");
    return `${fmtTime(r.t)}:${p(d.getSeconds())}`;
  }
  return `+${Math.round(r.up / 1000)} s`;   // no browser clock at test start: time since boot
}

function renderTestResult(flash = false) {
  const card = $("testResultCard");
  const r = app.test.length ? app.test[app.test.length - 1] : null;
  if (!r) { card.classList.add("hidden"); return; }
  card.classList.remove("hidden");
  card.classList.toggle("uncertain", !r.ok);

  $("testTop").textContent = pretty(r.top) + (r.ok ? "" : "?");
  let sub = `${Math.round(r.score * 100)} % confidence${r.ok ? "" : " - uncertain"}`;
  if (r.exp) sub += r.exp === r.top ? " - matches the expected trick" : ` - expected ${pretty(r.exp)}`;
  $("testTopSub").textContent = sub;
  $("testResultTime").textContent = `#${r.id} - ${fmtClock(r)}`;

  const labels = modelLabels();
  $("testBars").innerHTML = (r.p || []).map((p, i) => {
    const name = labels[i] || `#${i}`;
    const pct = Math.round(p * 100);
    return `<div class="test-bar ${name === r.top ? "top" : ""}"><span class="name">${esc(pretty(name))}</span>` +
      `<span class="track"><span class="fill" style="width:${pct}%;display:block"></span></span><span class="pct">${pct} %</span></div>`;
  }).join("");

  if (app.testCapture && app.testCapture.id === r.id && activeTab() === "test") {
    drawChart($("testChart"), app.testCapture.d, { trigger: app.testCapture.trig });
  }
  if (flash) {
    card.classList.remove("flash"); void card.offsetWidth; card.classList.add("flash");
    if (navigator.vibrate) navigator.vibrate(120);
  }
}

function renderTestTable() {
  const rows = [...app.test].reverse();
  $("testEmpty").classList.toggle("hidden", rows.length > 0);
  $("testTable").querySelector("tbody").innerHTML = rows.map(r => {
    const cls = r.exp ? (r.exp === r.top ? "hit" : "miss") : (r.ok ? "" : "unsure");
    return `<tr><td>${r.id}</td><td>${esc(fmtClock(r))}</td>` +
      `<td class="${cls}">${esc(pretty(r.top))}${r.ok ? "" : "?"}</td>` +
      `<td class="num">${Math.round(r.score * 100)} %</td>` +
      `<td>${r.exp ? esc(pretty(r.exp)) : "-"}</td>` +
      `<td class="num wide">${r.gyro}</td><td class="num wide">${r.acc} g</td>` +
      `<td>${r.saved ? '<span class="saved-mark" title="Saved to flash">&#10003;</span>' : ""}</td></tr>`;
  }).join("");
}

// ======================================================================
// Dataset tab
// ======================================================================

$("btnExport").href = `${API_URL}/api/export`;

function renderDatasetStats() {
  const s = app.state;
  if (!s) return;
  $("dsTotal").textContent = s.total;
  const pct = s.fs_total ? Math.round((s.fs_used / s.fs_total) * 100) : 0;
  $("dsUsed").textContent = s.fs_total ? `${pct}%` : "-";
  // Records have an almost fixed size (20 B header + ~260 B metadata + 6000 B
  // samples), so a constant estimate is accurate and cannot divide by zero.
  const BYTES_PER_SAMPLE = 6300;
  const left = s.fs_total ? Math.max(0, Math.floor((s.fs_total - s.fs_used - 16384) / BYTES_PER_SAMPLE)) : 0;
  $("dsLeft").textContent = s.fs_total ? left : "-";
  const bar = $("dsBar");
  bar.style.width = pct + "%";
  bar.className = pct >= 90 ? "full" : "";
  $("btnCompact").disabled = !s.dead;
  let hint = s.fs_total ? `${fmtBytes(s.fs_used)} of ${fmtBytes(s.fs_total)} used.` : "Storage not mounted!";
  if (s.dead) hint += ` ${s.dead} deleted line(s) can be reclaimed with Compact.`;
  if (left < 10 && s.fs_total) hint += " Almost full: export, then Clear all.";
  $("dsHint").textContent = hint;
}

function renderDatasetFilter() {
  const sel = $("dsFilter");
  const cur = sel.value || "";
  const tricks = new Set(app.labels.trick);
  for (const it of app.samples) tricks.add(it[1]);
  sel.innerHTML = `<option value="">All tricks</option>` + [...tricks].map(t => `<option value="${esc(t)}">${esc(pretty(t))}</option>`).join("");
  sel.value = [...tricks].includes(cur) ? cur : "";
}

function onSamples(m) {
  app.samplesRev = m.rev;
  app.samples = m.items;   // [id, trick, quality, rider, t_unix_ms, peak_gyro, peak_acc, obstacle, stance]
  renderDatasetFilter();
  renderSamples();
}

function fmtTime(ms) {
  if (!ms || ms < 1e12) return "-";   // no browser clock at session start
  const d = new Date(ms);
  const p = n => String(n).padStart(2, "0");
  const hm = `${p(d.getHours())}:${p(d.getMinutes())}`;
  return new Date().toDateString() === d.toDateString() ? hm : `${p(d.getDate())}.${p(d.getMonth() + 1)} ${hm}`;
}

/** Small obstacle hint next to the trick, only once more than one obstacle is in use. */
function obstacleNote(o) {
  const obs = app.labels.obstacle || [];
  if (!o || (obs.length <= 1 && obs.includes(o))) return "";
  return `<small class="obstacle-note">${esc(pretty(o))}</small>`;
}

function renderSamples() {
  const f = $("dsFilter").value;
  const rows = app.samples.filter(it => !f || it[1] === f).slice().reverse();
  const ids = new Set(rows.map(it => it[0]));
  // Drop selections for samples no longer shown (deleted, or filtered out).
  for (const id of [...app.compareSel]) if (!ids.has(id)) app.compareSel.delete(id);
  $("dsTable").querySelector("tbody").innerHTML = rows.length ? rows.map(it => `
    <tr>
      <td class="sel"><input type="checkbox" class="row-pick" data-pick="${it[0]}" aria-label="Select sample ${it[0]} for comparison" ${app.compareSel.has(it[0]) ? "checked" : ""}></td>
      <td>${it[0]}</td><td>${esc(pretty(it[1]))}${obstacleNote(it[7])}</td><td>${esc(pretty(it[2]))}</td>
      <td>${esc(it[3])}${it[8] ? `<small class="stance-note">${esc(pretty(it[8]))}</small>` : ""}</td><td>${fmtTime(it[4])}</td>
      <td class="num wide">${Math.round(it[5])} dps</td><td class="num wide">${Number(it[6]).toFixed(1)} g</td>
      <td><button class="view-btn" data-view="${it[0]}" aria-label="Preview trajectory of sample ${it[0]}">&#9654;</button></td>
      <td><button class="del" data-del="${it[0]}" aria-label="Delete sample ${it[0]}">&times;</button></td>
    </tr>`).join("") : `<tr><td colspan="9" class="muted">No samples yet</td></tr>`;
  $("compareBar").classList.toggle("hidden", rows.length === 0);
  renderCompareBar();
}

function renderCompareBar() {
  const n = app.compareSel.size;
  $("compareHint").textContent = n === 0 ? "Tick two rows to compare" : n === 1 ? "Tick one more row" : `${n} selected`;
  $("btnCompare").disabled = n !== 2;
}

$("dsFilter").addEventListener("change", renderSamples);

$("dsTable").addEventListener("click", ev => {
  const del = ev.target.closest("button[data-del]");
  if (del) { if (confirm(`Delete sample #${del.dataset.del}?`)) send({ cmd: "delete", id: Number(del.dataset.del) }); return; }
  const view = ev.target.closest("button[data-view]");
  if (view) { openPreview(Number(view.dataset.view)); return; }
});

$("dsTable").addEventListener("change", ev => {
  const pick = ev.target.closest("input[data-pick]");
  if (!pick) return;
  const id = Number(pick.dataset.pick);
  if (pick.checked) {
    if (app.compareSel.size >= 2) { pick.checked = false; toast("Only two samples can be compared at once", "warn"); return; }
    app.compareSel.add(id);
  } else {
    app.compareSel.delete(id);
  }
  renderCompareBar();
});

$("btnCompare").addEventListener("click", () => {
  const [a, b] = [...app.compareSel];
  if (a !== undefined && b !== undefined) openCompare(a, b);
});

// ----------------------------------------------------------------------
// Trajectory preview / comparison (fetches the full IMU samples of a
// *stored* record on demand - the live 3D view above only replays the
// capture pending a label).
// ----------------------------------------------------------------------

function sampleLabel(id) {
  const it = app.samples.find(s => s[0] === id);
  return it ? `#${id} ${pretty(it[1])} / ${pretty(it[2])}` : `#${id}`;
}

/** Resolves with {d, trigger_index} for a stored sample, fetched over the WebSocket.
 *  Keyed by id, so two samples (as fetched for the compare modal) can be in flight at once. */
function fetchSampleData(id) {
  return new Promise((resolve, reject) => {
    if (!send({ cmd: "get_sample_data", id })) { reject(new Error("offline")); return; }
    const prev = app.sampleDataReqs.get(id);
    if (prev) prev.reject(new Error("superseded"));
    const req = { resolve, reject };
    app.sampleDataReqs.set(id, req);
    setTimeout(() => {
      if (app.sampleDataReqs.get(id) !== req) return;   // already resolved or superseded
      app.sampleDataReqs.delete(id);
      reject(new Error("timeout"));
    }, 5000);
  });
}

function onSampleData(m) {
  const req = app.sampleDataReqs.get(m.id);
  if (!req) return;
  app.sampleDataReqs.delete(m.id);
  req.resolve(m);
}

function replayDt(decim) { return (decim || 1) / ((app.hello && app.hello.rate) || 200); }

let previewBoard3d = null, compareBoard3dA = null, compareBoard3dB = null;
const MODAL_SPEEDS = [0.5, 0.25, 1];

function syncModalAxes(b3d) {
  b3d.setScales(app.hello && app.hello.acc_lsb_per_g, app.hello && app.hello.gyro_lsb_per_dps, replayDt(1));
  b3d.setAxes(mount3d || "", $("noseAxis").value);
}

async function openPreview(id) {
  if (!previewBoard3d) previewBoard3d = new Board3D($("previewBoard3d"));
  $("previewTitle").textContent = `Trajectory - ${sampleLabel(id)}`;
  $("previewModal").classList.remove("hidden");
  syncModalAxes(previewBoard3d);
  previewBoard3d.speed = MODAL_SPEEDS[0];
  previewBoard3d.active = true;
  previewBoard3d.clearReplay();
  try {
    const m = await fetchSampleData(id);
    previewBoard3d.setReplay(m.d, replayDt(m.decim), m.trigger_index, `p${m.id}`);
  } catch (e) { toast("Could not load sample #" + id, "error"); closePreview(); }
}

function closePreview() {
  $("previewModal").classList.add("hidden");
  if (previewBoard3d) { previewBoard3d.active = false; previewBoard3d.clearReplay(); }
}

$("previewClose").addEventListener("click", closePreview);
$("previewReset").addEventListener("click", () => previewBoard3d && previewBoard3d.resetView());
$("previewSpeed").addEventListener("click", () => {
  if (!previewBoard3d) return;
  previewBoard3d.speed = MODAL_SPEEDS[(MODAL_SPEEDS.indexOf(previewBoard3d.speed) + 1) % MODAL_SPEEDS.length];
  $("previewSpeed").innerHTML = `${previewBoard3d.speed}&times;`;
});

async function openCompare(idA, idB) {
  if (!compareBoard3dA) compareBoard3dA = new Board3D($("compareBoard3dA"));
  if (!compareBoard3dB) compareBoard3dB = new Board3D($("compareBoard3dB"));
  $("compareTitleA").textContent = sampleLabel(idA);
  $("compareTitleB").textContent = sampleLabel(idB);
  $("compareModal").classList.remove("hidden");
  for (const b3d of [compareBoard3dA, compareBoard3dB]) {
    syncModalAxes(b3d);
    b3d.speed = MODAL_SPEEDS[0];
    b3d.active = true;
    b3d.clearReplay();
  }
  try {
    const [ma, mb] = await Promise.all([fetchSampleData(idA), fetchSampleData(idB)]);
    compareBoard3dA.setReplay(ma.d, replayDt(ma.decim), ma.trigger_index, `cA${ma.id}`);
    compareBoard3dB.setReplay(mb.d, replayDt(mb.decim), mb.trigger_index, `cB${mb.id}`);
  } catch (e) { toast("Could not load the samples to compare", "error"); closeCompare(); }
}

function closeCompare() {
  $("compareModal").classList.add("hidden");
  for (const b3d of [compareBoard3dA, compareBoard3dB]) {
    if (b3d) { b3d.active = false; b3d.clearReplay(); }
  }
}

$("compareClose").addEventListener("click", closeCompare);
$("compareReset").addEventListener("click", () => {
  if (compareBoard3dA) compareBoard3dA.resetView();
  if (compareBoard3dB) compareBoard3dB.resetView();
});
$("compareSpeed").addEventListener("click", () => {
  if (!compareBoard3dA) return;
  const speed = MODAL_SPEEDS[(MODAL_SPEEDS.indexOf(compareBoard3dA.speed) + 1) % MODAL_SPEEDS.length];
  compareBoard3dA.speed = speed;
  if (compareBoard3dB) compareBoard3dB.speed = speed;
  $("compareSpeed").innerHTML = `${speed}&times;`;
});

// Click outside the modal card, or Escape, closes whichever modal is open.
$("previewModal").addEventListener("click", ev => { if (ev.target === $("previewModal")) closePreview(); });
$("compareModal").addEventListener("click", ev => { if (ev.target === $("compareModal")) closeCompare(); });
document.addEventListener("keydown", ev => {
  if (ev.key !== "Escape") return;
  if (!$("previewModal").classList.contains("hidden")) closePreview();
  if (!$("compareModal").classList.contains("hidden")) closeCompare();
});

$("btnCompact").addEventListener("click", () => send({ cmd: "compact" }));
$("btnClear").addEventListener("click", () => {
  const n = app.state ? app.state.total : 0;
  if (!confirm(`Delete ALL ${n} samples from the device and restart ids at 1? Export first!`)) return;
  if (prompt('Type "delete" to confirm') !== "delete") return;
  send({ cmd: "clear_all" });
});

// ======================================================================
// Settings tab: thresholds, calibration, device info
// ======================================================================

$("btnThresholds").addEventListener("click", () => {
  const gyro_dps = parseFloat($("thrGyro").value);
  const acc_g = parseFloat($("thrAcc").value);
  const hold_ms = parseInt($("thrHold").value, 10);
  if (!isFinite(gyro_dps) || !isFinite(acc_g) || !isFinite(hold_ms)) { toast("Enter all three values", "warn"); return; }
  send({ cmd: "set_thresholds", gyro_dps, acc_g, hold_ms });
});

$("btnCalibrate").addEventListener("click", () => {
  if (send({ cmd: "calibrate" })) setTimeout(() => send({ cmd: "get_info" }), 2500);
});

$("btnInfo").addEventListener("click", () => send({ cmd: "get_info" }));

function onInfo(i) {
  const rows = [
    ["Firmware", `${i.fw} (${i.build})`],
    ["ESP-IDF", i.idf],
    ["Chip", i.chip],
    ["Uptime", `${Math.floor(i.uptime_s / 3600)} h ${Math.floor((i.uptime_s % 3600) / 60)} min`],
    ["Wi-Fi", i.wifi_connected ? `connected, ${i.sta_ip}` : "not connected"],
    ["Address", `http://${i.hostname}` + (i.wifi_connected ? ` / http://${i.sta_ip}` : "")],
    ["Setup AP", `${i.ap_ssid} (${i.ap_ip})`],
    ["Free RAM", `${fmtBytes(i.heap_internal_free)} (min ${fmtBytes(i.heap_internal_min)}, block ${fmtBytes(i.heap_internal_largest)})`],
    ["Free PSRAM", `${fmtBytes(i.psram_free)} of ${fmtBytes(i.psram_total)}`],
    ["Storage", `${fmtBytes(i.fs_total - i.fs_used)} free of ${fmtBytes(i.fs_total)} (dataset ${fmtBytes(i.file_bytes)})`],
    ["IMU", i.imu.present ? `MPU6050 0x${i.imu.who_am_i.slice(2)}, ${i.imu.pins}` : `not found (${i.imu.pins})`],
    ["IMU stats", `${i.imu.samples} samples, ${i.imu.captures} captures, ${i.imu.triggers_ignored} ignored triggers, ` +
                  `${i.imu.fifo_overflows} FIFO overflows, ${i.imu.i2c_errors} I2C errors, ${i.imu.capture_drops} dropped`],
    ["Calibration", i.calib.valid ? `mount ${i.calib.mount}, acc off ${i.calib.acc_off.join("/")}, gyro off ${i.calib.gyro_off.join("/")} LSB` : "not calibrated"],
  ];
  $("deviceInfo").innerHTML = rows.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("");
  $("calibInfo").textContent = i.calib.valid ? `mount ${i.calib.mount}` : "not calibrated";
}

async function restartDevice() {
  if (!confirm("Restart the device?")) return;
  try {
    await fetch(`${API_URL}/api/system/restart`, { method: "POST" });
    toast("Restarting... reconnect in ~10 s");
  } catch (e) { toast("Restart request failed", "error"); }
}
$("btnRestart").addEventListener("click", restartDevice);
$("btnRestartNet").addEventListener("click", restartDevice);

// ======================================================================
// Tabs
// ======================================================================

function activeTab() {
  const b = document.querySelector(".tab-btn.active");
  return b ? b.dataset.tab : "record";
}

function showTab(tab) {
  document.querySelectorAll(".tab").forEach(t => t.classList.toggle("active", t.id === tab));
  document.querySelectorAll(".tab-btn").forEach(b => b.classList.toggle("active", b.dataset.tab === tab));
  LS.set("tab", tab);
  update3dActive();
  loadTabData(tab);
}

document.querySelectorAll(".tab-btn").forEach(btn => btn.addEventListener("click", () => showTab(btn.dataset.tab)));

// Fill a tab's fields from the device whenever the tab is opened
function loadTabData(tab) {
  if (tab === "record") { app.liveDirty = true; renderLabelPanel(); }
  else if (tab === "test") {
    app.liveDirty = true;
    renderTestResult();
    if (ws && ws.readyState === WebSocket.OPEN) send({ cmd: "get_test" });
  }
  else if (tab === "dataset") { if (ws && ws.readyState === WebSocket.OPEN) send({ cmd: "get_samples" }); }
  else if (tab === "settings") {
    loadNetworkConfig();
    updateStaIpLink();
    if (ws && ws.readyState === WebSocket.OPEN) send({ cmd: "get_info" });
  }
}

// ======================================================================
// OTA UPDATE (reused from the server component's page)
// ======================================================================

const fileInput = $("selected_file");
const btnUpdate = $("btnUpdate");
const fileInfo = $("file_info");
const otaStatus = $("ota_update_status");
const otaProgress = $("ota_progress");
let seconds = null, otaTimerVar = null;

function updateProgress(event) {
  if (event.lengthComputable) {
    const percent = Math.round((event.loaded / event.total) * 100);
    otaProgress.style.display = "block";
    otaProgress.value = percent;
    otaStatus.textContent = `Uploading... ${percent}%`;
    if (percent === 100) otaStatus.textContent = "Upload complete. Verifying...";
    getUpdateStatus();
  }
}

fileInput.addEventListener("change", () => {
  if (fileInput.files.length > 0) {
    const file = fileInput.files[0];
    fileInfo.innerHTML = `File: ${esc(file.name)}<br>Size: ${file.size} bytes`;
  }
});

btnUpdate.addEventListener("click", () => {
  if (fileInput.files.length === 0) { alert("Select a firmware file first"); return; }
  const file = fileInput.files[0];
  const formData = new FormData();
  formData.set("file", file, file.name);

  otaStatus.textContent = `Uploading ${file.name}, firmware update in progress...`;
  const xhr = new XMLHttpRequest();
  xhr.upload.addEventListener("progress", updateProgress);
  xhr.open("POST", `${API_URL}/api/OTA/update`);
  xhr.responseType = "blob";
  xhr.send(formData);
});

function getUpdateStatus() {
  const xhr = new XMLHttpRequest();
  xhr.open("POST", `${API_URL}/api/OTA/status`);
  xhr.onload = () => {
    if (xhr.status === 200) {
      const resp = JSON.parse(xhr.responseText);
      if (resp.ota_update_status === 1) { seconds = 10; otaRebootTimer(); }
      else if (resp.ota_update_status === -1) { otaStatus.textContent = "!!! Upload Error !!!"; }
    }
  };
  xhr.send("ota_update_status");
}

function otaRebootTimer() {
  otaProgress.style.display = "none";
  otaStatus.textContent = `OTA firmware update complete. Rebooting in: ${seconds}`;
  if (--seconds === 0) { clearTimeout(otaTimerVar); window.location.reload(); }
  else { otaTimerVar = setTimeout(otaRebootTimer, 1000); }
}

// ======================================================================
// NETWORK CONFIG (reused from the server component's page)
// ======================================================================

const btnSaveNetwork = $("btnSaveNetwork");
const ssidInput = $("ssid");
const passwordInput = $("password");
const networkStatus = $("network_status");

const staIpContainer = document.createElement("div"); // container for STA IP
staIpContainer.id = "sta-ip-container";
document.querySelector(".network-section").prepend(staIpContainer);

async function loadNetworkConfig() {
  try {
    const res = await fetch(`${API_URL}/api/config/network`);
    if (res.ok) {
      const data = await res.json();
      ssidInput.value = data.ssid || "";
      passwordInput.value = data.password || "";
      networkStatus.innerHTML = "";
    } else networkStatus.innerHTML = statusIcon(false, "Could not load the saved configuration");
  } catch (e) { networkStatus.innerHTML = statusIcon(false, "Could not load the saved configuration"); console.error(e); }
}

btnSaveNetwork.addEventListener("click", async () => {
  const ssid = ssidInput.value;
  const password = passwordInput.value;
  try {
    const res = await fetch(`${API_URL}/api/config/network`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ssid, password })
    });
    if (res.ok) networkStatus.innerHTML = statusIcon(true, "Saved - restart the device to connect");
    else networkStatus.innerHTML = statusIcon(false, "Save failed");
  } catch (e) { networkStatus.innerHTML = statusIcon(false, "Save failed"); console.error(e); }
});

async function updateStaIpLink() {
  // Only show the STA IP link while we're browsing via the SoftAP.
  if (API_URL === "http://192.168.111.1") {
    try {
      const res = await fetch(`${API_URL}/api/config/ip_addr`);
      if (res.ok) {
        const data = await res.json();
        if (data.ip && data.ip !== "0.0.0.0") {
          staIpContainer.innerHTML = `Device address on the hotspot: <a href="http://${esc(data.ip)}" target="_blank">${esc(data.ip)}</a>`;
          return;
        }
      }
      staIpContainer.textContent = "Not connected to the hotspot yet";
    } catch (e) {
      staIpContainer.textContent = "";
      console.error(e);
    }
  } else {
    staIpContainer.innerHTML = "";
  }
}

// ======================================================================
// Start
// ======================================================================

// Buttons that only make sense with a live connection
for (const id of ["btnSession", "btnSkip", "btnUndo", "btnUndoPanel", "btnCompact", "btnClear", "btnThresholds", "btnCalibrate", "btnInfo"]) {
  $(id).setAttribute("data-needs-ws", "");
}
setConnected(false);
showTab(LS.get("tab", "record"));
connect();
