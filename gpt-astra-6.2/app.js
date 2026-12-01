(() => {
  "use strict";
  const el = id => document.getElementById(id);
  const client = crypto.randomUUID();
  const slider = el("slider");
  const entry = el("angle-entry");
  const axis = el("axis");
  const dial = el("dial");
  let state = {};
  let lease = null;
  let pending = null;
  let sending = false;
  let busy = false;
  let revision = 0;
  let autoAxis = true;
  let notice = "";
  let connectionMessage = "";
  let lastContact = performance.now();
  let lastReading = null;
  let drawFrame = 0;

  async function request(action, payload = {}) {
    const response = await fetch("/api/" + action, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({client, ...payload}),
      cache: "no-store",
      signal: AbortSignal.timeout(action === "status" ? 850 : 3000)
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || "The drive rejected the request.");
    return result;
  }

  function setTarget(value) {
    if (slider.value !== String(value)) slider.value = String(value);
    slider.style.setProperty("--fill", (value / 3.6) + "%");
    slider.setAttribute("aria-valuetext", value + " degrees");
    if (document.activeElement !== entry) entry.value = String(value);
  }

  function draw() {
    drawFrame = 0;
    const {width, height} = dial.getBoundingClientRect();
    if (!width || !height) return;
    const dpr = window.devicePixelRatio || 1;
    const pixelWidth = Math.round(width * dpr), pixelHeight = Math.round(height * dpr);
    if (dial.width !== pixelWidth) dial.width = pixelWidth;
    if (dial.height !== pixelHeight) dial.height = pixelHeight;
    const ctx = dial.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const x = width / 2, y = height / 2;
    const r = Math.min(width * .34, height * .35);
    // Positive motor commands rotate the output counterclockwise in the Osmo view.
    const at = degrees => (-degrees - 90) * Math.PI / 180;
    const point = (a, length) => [x + Math.cos(at(a)) * length, y + Math.sin(at(a)) * length];
    function line(a, from, to, color, weight) {
      ctx.beginPath(); ctx.moveTo(...point(a, from)); ctx.lineTo(...point(a, to));
      ctx.strokeStyle = color; ctx.lineWidth = weight; ctx.stroke();
    }
    ctx.beginPath(); ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.strokeStyle = "#51615c"; ctx.lineWidth = 1; ctx.stroke();
    for (let a = 0; a < 360; a += 5) {
      const major = a % 30 === 0;
      line(a, r - (major ? 8 : 4), r - 1, major ? "#a3b3aa" : "#617169", major ? 1.6 : 1);
    }
    ctx.fillStyle = "#bdc9c2"; ctx.font = "10px Consolas, monospace";
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    for (const angle of [0, 90, 180, 270]) {
      ctx.fillText(String(angle), ...point(angle, r + 13));
    }
    // The outside marker follows the target. The needle uses encoder feedback.
    const target = Number(slider.value);
    const [tx, ty] = point(target, r);
    ctx.beginPath(); ctx.arc(tx, ty, 3.7, 0, 2 * Math.PI);
    ctx.fillStyle = "#e4f3da"; ctx.fill();
    if (Number.isFinite(lastReading)) {
      line(lastReading, 0, r - 12, "#b9ed78", 2.5);
      ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI);
      ctx.fillStyle = "#b9ed78"; ctx.fill();
    } else {
      ctx.strokeStyle = "#7d9084"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x-5,y); ctx.lineTo(x+5,y); ctx.moveTo(x,y-5); ctx.lineTo(x,y+5); ctx.stroke();
    }
  }

  function queueDraw() {
    if (!drawFrame) drawFrame = requestAnimationFrame(draw);
  }

  function render(s) {
    const previousLease = lease;
    state = s;
    lease = s.armed && s.owned ? s.lease : null;
    const axes = s.axes || [];
    if (s.armed && s.axis != null) {
      axis.value = String(s.axis);
    } else if (autoAxis) {
      const firstReady = axes.find(item => item.ready);
      if (firstReady) axis.value = String(firstReady.axis);
    }
    const selected = axes.find(item => item.axis === Number(axis.value));
    const mine = Boolean(lease);
    const recoverable = !s.armed && !!selected?.recoverable;
    const responding = !connectionMessage || performance.now() - lastContact < 1700;
    const canMove = mine && !busy && responding;
    const online = !!s.connected;
    const indicator = el("connection");
    indicator.classList.toggle("online", online);
    indicator.lastElementChild.textContent = online ? (s.port || "USB") + " connected" : "Drive offline";
    el("controller").textContent = online ? "ODrive 3.6 · " + (s.port || "USB") : "Offline";
    el("drive-state").textContent = s.armed ? "Position hold" : selected?.ready ? "Ready" : "Standby";
    el("drive-state").classList.toggle("enabled", !!s.armed);
    el("encoder").textContent = !online ? "Offline" : selected?.ready || s.armed ? "Ready" : "See drive status";
    axis.disabled = !!s.armed || busy || !online;
    el("arm").hidden = recoverable;
    el("arm").disabled = busy || !!s.armed || !online || !selected?.ready || !responding;
    el("reset-fault").hidden = !recoverable;
    el("reset-fault").disabled = busy || !responding;
    el("release").disabled = !s.armed;
    slider.disabled = entry.disabled = !canMove;
    if (!s.armed) {
      pending = null;
      setTarget(0);
      entry.value = "0";
    } else if ((!mine || lease !== previousLease) && Number.isFinite(s.target)) {
      setTarget(Math.round(s.target));
    }
    el("minus").disabled = !canMove || Number(slider.value) <= 0;
    el("plus").disabled = !canMove || Number(slider.value) >= 360;
    el("arm-title").textContent = recoverable ? "Drive stopped" : mine ? "Position control enabled" : s.armed ? "Control active in another tab" : "Set the starting position";
    el("arm-note").textContent = recoverable ? "Reset the fault to enable control again." : mine ? "The target updates as you drag." : s.armed ? "Release the motor to end the active session." : "Enable control to drag the slider. The current angle becomes 0°.";
    el("arm").textContent = s.armed ? "Enabled" : "Enable control";
    lastReading = Number.isFinite(s.degrees) && s.armed ? s.degrees : null;
    const display = lastReading === null ? "—" : (Math.abs(lastReading) < .05 ? 0 : lastReading).toFixed(1);
    el("actual").replaceChildren(document.createTextNode(display), Object.assign(document.createElement("span"), {textContent:"°"}));
    const message = connectionMessage || (selected?.error && selected.message) || notice || (!online ? s.message || "Waiting for the ODrive." :
      (!s.armed && !selected?.ready ? selected?.message || selected?.reason || s.message || "Waiting for a calibrated motor and a ready encoder." : ""));
    el("notice").textContent = message;
    el("notice").hidden = !message;
    queueDraw();
  }

  function message(error) {
    return error instanceof TypeError || error?.name === "TimeoutError" ? "Lost contact with the local control panel." : error.message;
  }

  async function poll() {
    const before = revision;
    try {
      const s = await request("status", {lease});
      if (before === revision && !busy) {
        lastContact = performance.now();
        connectionMessage = "";
        render(s);
      }
    } catch (error) {
      if (before === revision && !busy) {
        connectionMessage = "Reconnecting to the local control panel…";
        render(state);
      }
    } finally { window.setTimeout(poll, connectionMessage ? 150 : lease ? 275 : 600); }
  }

  async function action(name, payload = {}) {
    if (busy && name !== "stop") return;
    const ticket = ++revision;
    busy = true;
    pending = null;
    notice = "";
    render(state);
    try {
      const result = await request(name, {...payload, lease});
      if (revision !== ticket) return;
      lastContact = performance.now();
      connectionMessage = "";
      busy = false;
      render(result);
    } catch (error) {
      if (revision !== ticket) return;
      busy = false;
      notice = message(error);
      try {
        const current = await request("status", {lease});
        if (revision === ticket) {
          lastContact = performance.now();
          connectionMessage = "";
          render(current);
        }
      } catch {
        if (revision === ticket) render(state);
      }
    }
  }

  async function sendTargets() {
    if (sending) return;
    sending = true;
    const ticket = revision;
    const moveLease = lease;
    try {
      while (pending !== null && lease === moveLease && !busy && revision === ticket) {
        const degrees = pending;
        pending = null;
        const result = await request("move", {degrees, lease:moveLease});
        if (ticket !== revision || lease !== moveLease) break;
        lastContact = performance.now();
        if (!result.armed || !result.owned) render(result);
        // Keep USB traffic bounded while the pointer crosses many degree steps.
        await new Promise(resolve => setTimeout(resolve, 45));
      }
    } catch (error) {
      if (ticket === revision && lease === moveLease) {
        notice = message(error);
        pending = null;
        await actionAfterFailure();
      }
    } finally {
      sending = false;
      if (pending !== null && lease && !busy) void sendTargets();
    }
  }
  async function actionAfterFailure() {
    const reason = notice;
    await action("stop", {onlyIfOwner:true});
    notice = reason;
    render(state);
  }
  function target(raw) {
    if (!lease || busy || !Number.isFinite(raw)) return;
    const value = Math.max(0, Math.min(360, Math.round(raw)));
    setTarget(value); entry.value = String(value);
    pending = value;
    el("minus").disabled = value === 0;
    el("plus").disabled = value === 360;
    queueDraw();
    void sendTargets();
  }
  axis.addEventListener("change", () => { autoAxis = false; notice = ""; render(state); });
  el("arm").addEventListener("click", () => action("arm", {axis:Number(axis.value), ratio:36}));
  el("reset-fault").addEventListener("click", () => action("reset-fault", {axis:Number(axis.value)}));
  el("release").addEventListener("click", () => action("stop"));
  slider.addEventListener("input", () => target(Number(slider.value)));
  entry.addEventListener("change", () => {
    if (entry.value.trim() && Number.isFinite(entry.valueAsNumber)) target(entry.valueAsNumber);
    else entry.value = slider.value;
  });
  entry.addEventListener("keydown", event => { if (event.key === "Enter") entry.blur(); });
  el("minus").addEventListener("click", () => target(Number(slider.value) - 1));
  el("plus").addEventListener("click", () => target(Number(slider.value) + 1));
  window.addEventListener("keydown", event => {
    if (event.key === "Escape" && state.armed) { event.preventDefault(); void action("stop"); }
  });
  window.addEventListener("pagehide", () => {
    if (lease) navigator.sendBeacon("/api/stop", new Blob([JSON.stringify({client, lease, onlyIfOwner:true})], {type:"application/json"}));
  });
  new ResizeObserver(queueDraw).observe(dial);
  void poll();
})();
