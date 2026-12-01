(() => {
  "use strict";

  const video = document.getElementById("camera-video");
  const toggle = document.getElementById("camera-toggle");
  const select = document.getElementById("camera-select");
  const status = document.getElementById("camera-status");
  const frame = document.getElementById("camera-frame");
  const media = navigator.mediaDevices;
  let stream = null;
  let generation = 0;
  let listing = 0;

  function showPreview(active) {
    video.hidden = !active;
    if (frame) frame.dataset.active = String(active);
    toggle.textContent = active ? "Disable camera" : "Enable camera";
    toggle.setAttribute("aria-pressed", String(active));
  }

  function releaseStream() {
    video.srcObject = null;
    if (stream) stream.getTracks().forEach(track => track.stop());
    stream = null;
    showPreview(false);
  }

  async function listCameras() {
    const request = ++listing;
    const devices = await media.enumerateDevices();
    const cameras = devices.filter(device => device.kind === "videoinput" && device.deviceId);
    if (request === listing) {
      const selection = select.value;
      select.replaceChildren(new Option("Automatic (prefer Osmo)", ""));
      cameras.forEach((camera, i) => {
        select.add(new Option(camera.label || `Camera ${i + 1}`, camera.deviceId));
      });
      if (cameras.some(camera => camera.deviceId === selection)) select.value = selection;
    }
    return cameras;
  }

  function preferredCamera(cameras) {
    return cameras.find(camera => /osmo/i.test(camera.label))?.deviceId;
  }

  async function openCamera(id, ticket) {
    const capture = await media.getUserMedia({
      video: id ? {deviceId: {exact: id}} : true,
      audio: false
    });
    if (ticket !== generation) {
      capture.getTracks().forEach(track => track.stop());
      return false;
    }
    stream = capture;
    return true;
  }

  function cameraError(error) {
    if (error.name === "NotAllowedError") return "Camera access was denied. Allow camera access in your browser to enable the preview.";
    if (error.name === "NotFoundError" || error.name === "OverconstrainedError") return "Camera unavailable. Reconnect it or select another camera.";
    if (error.name === "NotReadableError") return "Camera could not start. Close other apps using it and try again.";
    return "Camera preview could not start. Check the camera connection and try again.";
  }

  async function start() {
    const ticket = ++generation;
    const selection = select.value;
    releaseStream();
    select.disabled = true;
    toggle.disabled = true;
    status.textContent = "Opening camera…";
    try {
      const known = await listCameras();
      if (ticket !== generation) return;
      const firstId = selection || preferredCamera(known);
      if (!await openCamera(firstId, ticket)) return;

      // The browser may reveal camera names only after the first permission grant.
      const available = await listCameras();
      if (ticket !== generation) return;
      const osmo = preferredCamera(available);
      if (!selection && !firstId && osmo && stream.getVideoTracks()[0].getSettings().deviceId !== osmo) {
        releaseStream();
        if (!await openCamera(osmo, ticket)) return;
      }
      const activeTrack = stream.getVideoTracks()[0];
      activeTrack.addEventListener("ended", () => {
        if (ticket !== generation) return;
        stop();
        status.textContent = "Camera disconnected. Reconnect it to resume the preview.";
      }, {once: true});
      video.muted = true;
      video.playsInline = true;
      video.srcObject = stream;
      await video.play();
      if (ticket !== generation) return;
      showPreview(true);
      status.textContent = activeTrack.label || "Camera live";
    } catch (error) {
      if (ticket !== generation) return;
      releaseStream();
      status.textContent = cameraError(error);
    } finally {
      if (ticket === generation) {
        select.disabled = false;
        toggle.disabled = false;
      }
    }
  }

  function stop() {
    generation++;
    releaseStream();
    select.disabled = false;
    toggle.disabled = false;
    status.textContent = "Camera off";
  }

  select.replaceChildren(new Option("Automatic (prefer Osmo)", ""));
  showPreview(false);
  if (!media?.getUserMedia || !media.enumerateDevices) {
    toggle.disabled = true;
    select.disabled = true;
    status.textContent = "Open this panel on localhost or HTTPS to use the camera.";
    return;
  }
  status.textContent = "Camera off";
  toggle.addEventListener("click", () => stream ? stop() : start());
  select.addEventListener("change", () => { if (stream) start(); });
  window.addEventListener("pagehide", stop);
  // Browsers can hide the device inventory until the user enables the camera.
  const refresh = () => listCameras().catch(() => {});
  media.addEventListener("devicechange", refresh);
  refresh();
})();
