const $ = (id) => document.getElementById(id);
const dialog = document.querySelector("dialog");
let t = ru,
  state,
  message,
  editable,
  active,
  timer,
  request,
  latency;
try {
  if (localStorage.language === "en") t = en;
} catch {}
const fmt = (p) => (p ? p.map((x) => x.toFixed(1)).join(" / ") : "—");
const flag = (v) => (v == null ? "—" : t[v ? "yes" : "no"]);
const text = (id, value) => ($(id).textContent = value);
const statusKeys = [
  "pixels",
  "filtered",
  "joint45",
  "stream",
  "roll",
  "pitch",
  "yaw",
  "camera",
  "valid",
  "loop",
  "cal",
  "joints",
  "drives",
];
for (const k of statusKeys) {
  $("metrics").insertAdjacentHTML(
    "beforeend",
    '<header><span data-t="' +
      k +
      '"></span><strong id="m-' +
      k +
      '"></strong></header>',
  );
}
function translate(lang) {
  t = lang;
  document.documentElement.lang = t === ru ? "ru" : "en";
  document.title = t.title;
  for (const id of ["ru", "en"])
    $(id).classList.toggle("active", document.documentElement.lang === id);
  document
    .querySelectorAll("[data-t]")
    .forEach((n) => (n.textContent = t[n.dataset.t]));
  $("gear").ariaLabel = t.settings;
  $("close").ariaLabel = t.close;

  render();
}
for (const id of ["ru", "en"])
  $(id).onclick = () => {
    translate(id === "ru" ? ru : en);
    try {
      localStorage.language = id;
    } catch {}
  };
const names = ["KpX", "KiX", "KdX", "KpTh", "KiTh", "KdTh"];
let submitted;
const formatGain = (x) =>
  x == null
    ? "—"
    : Number(x.toPrecision(7)).toLocaleString("en-US", {
        useGrouping: false,
        minimumFractionDigits: 5,
        maximumFractionDigits: 15,
      });
names.forEach((name, i) => {
  if (i % 3 === 0)
    $("gains").insertAdjacentHTML(
      "beforeend",
      '<h3 data-t="' + (i ? "angular" : "linear") + '"></h3>',
    );
  $("gains").insertAdjacentHTML(
    "beforeend",
    "<label><span>" +
      name +
      " · " +
      "xyz"[i % 3] +
      '</span><output id="actual' +
      i +
      '"></output><input type="text" inputmode="decimal" autocomplete="off" id="' +
      name +
      '"></label>',
  );
});
function tab(pid) {
  $("general").hidden = pid;
  $("pidForm").hidden = !pid;
  $("connect").hidden = pid;
  $("generalTab").classList.toggle("active", !pid);
  $("pidTab").classList.toggle("active", pid);
  message = null;
  render();
}
$("generalTab").onclick = () => tab(false);
$("pidTab").onclick = () => tab(true);
$("pidForm").onsubmit = (e) => {
  e.preventDefault();
  const values = names.map((name) => {
    const v = $(name).value.trim().replace(",", ".");
    return /^[-+]?(?:[0-9]+[.]?[0-9]*|[.][0-9]+)$/.test(v) ? Number(v) : NaN;
  });
  if (!values.every(Number.isFinite)) {
    message = "invalid";
    render();
    return;
  }
  submitted = values;
  send("pid", { values });
};
function render() {
  const d = state || {},
    c = d.config || {},
    mode = d.mode;
  active = ["demo", "stabilizing"].includes(mode) && d.loop;
  editable = ["stopped", "error", "stabilizing"].includes(mode);
  const running = state && !["stopped", "error"].includes(mode);
  text("network", "● " + (state ? t.network : t.offline));
  $("network").className = state ? "ok" : "";
  text("ros", "ROS " + flag(d.ros));
  text("mode", t[mode === "error" ? mode : d.observation || mode] || "—");
  text(
    "alert",
    [
      d.mock ? t.mock : "",
      d.pending ? t.awaitZero : mode === "waiting" ? t.noFeedback : "",
      !state
        ? t.offline
        : !d.available
          ? t.missing
          : !running
            ? t[d.blocked]
            : "",
      d.available && !d.mock ? t.approx : "",
      t[d.error],
      t[message],
    ]
      .filter(Boolean)
      .join(" · "),
  );
  names.forEach((name, i) =>
    text("actual" + i, formatGain((d.mock ? d.actualPid : d.lastPid)?.[i])),
  );
  $("applyPid").disabled = !["waiting", "stabilizing"].includes(mode);
  if (
    d.mock &&
    message === "sent" &&
    submitted?.every((v, i) => Math.fround(v) === Math.fround(d.actualPid?.[i]))
  )
    message = "confirmed";
  text("notice", t[message] || "");
  text("power", running ? "□  " + t.stop : "▷  " + t.start);
  $("power").className = running ? "stop" : "";
  $("power").disabled =
    !d.available || mode === "stopping" || (!running && !!d.blocked);
  text(
    "calibrate",
    d.mock || !running ? t.calibrate : d.collecting ? t.finishCal : t.beginCal,
  );
  $("calibrate").disabled = !active || !!d.pending;
  $("demo").disabled =
    !active || !d.offset || (mode !== "demo" && !(d.valid || d.changing));
  $("calibrate").classList.toggle("active", mode === "calibrating");
  $("demo").classList.toggle("active", mode === "demo");
  text("demo", mode === "demo" ? t.end : t.demo);
  $("save").disabled = !editable;
  $("reset").hidden = !d.mock;
  $("reset").disabled = !editable || !d.offset;
  text(
    "zero",
    (d.mock
      ? t.zero + " · " + fmt(d.offset) + " " + t.mm
      : t.originPx + " · " + fmt(d.cameraZero)) +
      " · " +
      t.cal +
      " " +
      flag(!!d.offset),
  );
  text("radiusLabel", t.demo + " · " + (c.radius ?? 100) + " " + t.mm);
  $("demoRadius").setAttribute("r", c.radius ?? 100);
  // Keep the entire camera polygon visible when the native zero shifts.
  const extent = Math.max(
    136,
    ...(d.boundary || []).flat().map((x) => Math.abs(x) + 10),
  );
  const width = Math.max(145, extent);
  $("plot").setAttribute(
    "viewBox",
    [-width, -extent, width * 2, extent * 2].join(" "),
  );
  $("bounds").setAttribute(
    "points",
    (d.boundary || []).map(([x, y]) => [x, -y]).join(" "),
  );
  for (const [id, k] of [
    ["ball", "position"],
    ["cross", "target"],
  ]) {
    const p = d[k];
    $(id).setAttribute("visibility", p ? "visible" : "hidden");
    if (p)
      $(id).setAttribute("transform", "translate(" + p[0] + " " + -p[1] + ")");
    text(k, fmt(p) + " " + t.mm);
  }
  const dist =
    d.position && d.target
      ? Math.hypot(...d.position.map((v, i) => v - d.target[i]))
      : null;
  text(
    "delta",
    t.delta + " · " + (dist == null ? "—" : dist.toFixed(1) + " " + t.mm),
  );
  text(
    "reached",
    dist == null
      ? "—"
      : dist <= (mode === "calibrating" ? c.precision : c.tolerance)
        ? t.reached
        : t.moving,
  );
  for (const k of statusKeys) {
    const value = k === "cal" ? !!d.offset : d[k];
    document.getElementById("m-" + k).parentElement.style.display =
      value == null &&
      [
        "pixels",
        "filtered",
        "joint45",
        "stream",
        "yaw",
        "joints",
        "drives",
      ].includes(k)
        ? "none"
        : "flex";
    text(
      "m-" + k,
      Array.isArray(value)
        ? ["pixels", "filtered"].includes(k)
          ? fmt(value)
          : value.map((x) => x.toFixed(1) + "°").join(" ")
        : typeof value === "number"
          ? value.toFixed(1) + "°"
          : flag(value),
    );
  }
  const address =
    location.host + " · HTTP " + (state ? latency + " " + t.ms : t.offline);
  document.querySelector("footer").textContent = address;
  text("server", address);
}
async function poll() {
  clearTimeout(timer);
  request?.abort();
  const controller = (request = new AbortController());
  const timeout = setTimeout(() => controller.abort(), 2000);
  const start = performance.now();
  try {
    const response = await fetch("/state", { signal: controller.signal });
    const data = await response.json();
    if (controller === request) {
      state = data;
      latency = Math.round(performance.now() - start);
    }
  } catch {
    if (controller === request) state = null;
  } finally {
    clearTimeout(timeout);
    if (controller === request) {
      render();
      timer = setTimeout(poll, state ? 150 : 1200);
    }
  }
}
async function send(op, extra = {}) {
  if (!state) return;
  try {
    const res = await fetch("/command", {
      method: "POST",
      headers: {
        "Content-Type": "application/json",
      },
      body: JSON.stringify({ op, revision: state.revision, ...extra }),
      signal: AbortSignal.timeout(2500),
    });
    message =
      (await res.json()) ||
      (op === "save" ? "saved" : op === "pid" ? "sent" : null);
  } catch {
    message = "offline";
  }
  poll();
}
$("plot").onclick = (e) => {
  if (!active) return;
  const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(
    $("plot").getScreenCTM().inverse(),
  );
  send("manual", { point: Math.hypot(p.x, p.y) <= 3 ? [0, 0] : [p.x, -p.y] });
};
$("power").onclick = () =>
  send($("power").classList.contains("stop") ? "stop" : "start");
for (const k of ["calibrate", "demo", "reset"]) $(k).onclick = () => send(k);
$("connect").onclick = () => {
  message = null;
  poll();
};
$("close").onclick = () => dialog.close();
$("gear").onclick = () => {
  message = null;
  tab(false);
  names.forEach(
    (name, i) => ($(name).value = state?.pid ? formatGain(state.pid[i]) : ""),
  );
  $("fields").replaceChildren();
  for (const [k, v] of Object.entries(state?.config || {})) {
    if (!state.mock && ["duration", "precision", "limit"].includes(k)) continue;
    const unit = ["radius", "tolerance", "spacing", "precision"].includes(k)
      ? t.mm
      : k === "speed"
        ? t.mm + "/" + t.s
        : t.s;
    if (["radius", "precision"].includes(k))
      $("fields").insertAdjacentHTML(
        "beforeend",
        '<h3 data-t="' + (k === "radius" ? "demo" : "cal") + '"></h3>',
      );
    $("fields").insertAdjacentHTML(
      "beforeend",
      '<label><span><span data-t="' +
        k +
        '"></span> · ' +
        unit +
        '</span><input type="number" step="any" name="' +
        k +
        '" value="' +
        v +
        '"></label>',
    );
  }
  translate(t);
  dialog.showModal();
};
document.querySelector("form").onsubmit = (e) => {
  e.preventDefault();
  send("save", {
    config: {
      ...state.config,
      ...Object.fromEntries(
        [...new FormData(e.target)].map(([k, v]) => [k, Number(v)]),
      ),
    },
  });
};
translate(t);
poll();
