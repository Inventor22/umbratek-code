// Phase 8B J6 Tool-I/O (TGPIO RS-485 / 24 V) & Motorized Gripper UI (`FlxiE2`, `FlxiV`, `TGPIO`).
// Builds on window.jogPanel with fail-closed E-stop/halt safety feedback and live 3D jaw preview sync.

const P = window.jogPanel;
const {el, setText} = P;
const $ = (id) => document.getElementById(id);

const RUN_BUSY = ["running", "pausing", "stopping", "paused"];
const TIO_CFG = (P.config && P.config.toolIo) || {};
const PRESETS = TIO_CFG.presets || {
  open: {id: "open", name: "Open", width_mm: 85.0, force_a: 1.0},
  soft_pinch: {id: "soft_pinch", name: "Soft Pinch", width_mm: 12.0, force_a: 0.45},
  firm_grasp: {id: "firm_grasp", name: "Firm Grasp", width_mm: 0.0, force_a: 1.5},
  chess_piece: {id: "chess_piece", name: "Chess Piece", width_mm: 22.0, force_a: 0.65},
};

let latestStatus = null;
let selectedTool = "flxie2";
let widthDirty = false;
let forceDirty = false;
let busy = false;

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, Number(v) || 0));

function isArmEnergizeBlocked(s) {
  if (!s || !s.live) return "No live controller status.";
  if (s.stopAlarm) return "Stop not confirmed — release E-stop and hold Enable.";
  if (s.err) return `Fault / E-stop active (${s.errName || s.err}) — actuator energization blocked.`;
  if (s.state === 4) return "Arm session halted (STOP active) — hold Enable to energize. Safe Open / Release remains active.";
  return "";
}

async function sendToolIo(path, body, key) {
  busy = true;
  try {
    const res = await fetch(path, {
      method: "POST",
      headers: {"Content-Type": "application/json", "X-Panel-Token": P.token || ""},
      body: JSON.stringify(body || {}),
    });
    let reply = null;
    try {
      reply = await res.json();
    } catch (_) {
      reply = {ok: false, message: `HTTP ${res.status}`};
    }
    if (reply && reply.message) P.say(reply.message, reply.ok ? "ok" : "bad");
    if (!res.ok || !reply || !reply.ok) {
      if (key) P.refuse(key);
      return null;
    }
    if (reply.tool_io && P.applyToolIo) {
      P.applyToolIo(reply.tool_io);
    } else if (reply.tool_io && latestStatus) {
      latestStatus = {...latestStatus, tool_io: reply.tool_io};
      renderToolIo(latestStatus);
    }
    return reply;
  } catch (_) {
    P.say("The jog panel server is not answering.", "bad");
    if (key) P.refuse(key);
    return null;
  } finally {
    busy = false;
  }
}

// ---- Active Tool Selector ----
const toolButtons = [...$("toolIoSelect").querySelectorAll("button[data-tool]")];
toolButtons.forEach((btn) => {
  btn.addEventListener("click", async () => {
    const tool = btn.dataset.tool;
    selectedTool = tool;
    updateActivePane();
    await sendToolIo("/api/tool-io/select", {tool}, btn);
  });
});

function updateActivePane() {
  for (const btn of toolButtons) {
    btn.setAttribute("aria-pressed", String(btn.dataset.tool === selectedTool));
  }
  $("toolIoPaneFlxie2").hidden = selectedTool !== "flxie2";
  $("toolIoPaneFlxiv").hidden = selectedTool !== "flxiv";
  $("toolIoPaneTgpio").hidden = selectedTool !== "tgpio";
}

// ---- FlxiE2 Controls ----
$("flxie2WidthSlider").addEventListener("input", () => {
  widthDirty = true;
  const v = clamp($("flxie2WidthSlider").value, 0, 100);
  $("flxie2WidthInput").value = v.toFixed(1);
});
$("flxie2WidthInput").addEventListener("input", () => {
  widthDirty = true;
  const v = clamp($("flxie2WidthInput").value, 0, 100);
  $("flxie2WidthSlider").value = String(v);
});
$("flxie2ForceSlider").addEventListener("input", () => {
  forceDirty = true;
  const v = clamp($("flxie2ForceSlider").value, 0.1, 2.5);
  setText($("flxie2ForceVal"), `${v.toFixed(2)} A`);
});

$("flxie2MoveBtn").addEventListener("click", async (event) => {
  widthDirty = false;
  forceDirty = false;
  const widthMm = clamp($("flxie2WidthInput").value, 0, 100);
  const forceA = clamp($("flxie2ForceSlider").value, 0.1, 2.5);
  await sendToolIo("/api/tool-io/flxie2", {
    action: widthMm >= 80 ? "open" : "move",
    width_mm: widthMm,
    force_a: forceA,
  }, event.currentTarget);
});

for (const btn of $("flxie2Presets").querySelectorAll("button[data-preset]")) {
  btn.addEventListener("click", async () => {
    widthDirty = false;
    forceDirty = false;
    const pid = btn.dataset.preset;
    const preset = PRESETS[pid];
    if (preset) {
      $("flxie2WidthSlider").value = String(preset.width_mm);
      $("flxie2WidthInput").value = Number(preset.width_mm).toFixed(1);
      $("flxie2ForceSlider").value = String(preset.force_a);
      setText($("flxie2ForceVal"), `${Number(preset.force_a).toFixed(2)} A`);
    }
    await sendToolIo("/api/tool-io/preset", {preset: pid}, btn);
  });
}

$("flxie2UnlockBtn").addEventListener("click", async (event) => {
  const e2 = latestStatus && latestStatus.tool_io && latestStatus.tool_io.flxie2;
  const unlock = !(e2 && e2.unlocked);
  await sendToolIo("/api/tool-io/flxie2", {action: unlock ? "unlock" : "lock"}, event.currentTarget);
});

$("flxie2DisableBtn").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/flxie2", {action: "disable"}, event.currentTarget);
});

$("flxie2ResetErr").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/flxie2", {action: "reset_error"}, event.currentTarget);
});

// ---- FlxiV Controls ----
$("flxivSuctionBtn").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/flxiv", {action: "suction"}, event.currentTarget);
});
$("flxivReleaseBtn").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/flxiv", {action: "release"}, event.currentTarget);
});
$("flxivResetErr").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/flxiv", {action: "reset_error"}, event.currentTarget);
});

// ---- TGPIO Controls ----
$("tgpioRailToggle").addEventListener("click", async (event) => {
  const tg = latestStatus && latestStatus.tool_io && latestStatus.tool_io.tgpio;
  const next = !(tg && tg.rail24v);
  await sendToolIo("/api/tool-io/tgpio", {rail_24v: next}, event.currentTarget);
});

for (let i = 0; i < 4; i += 1) {
  const btn = $(`tgpioDo${i}`);
  if (btn) {
    btn.addEventListener("click", async () => {
      const tg = latestStatus && latestStatus.tool_io && latestStatus.tool_io.tgpio;
      const cur = tg && Array.isArray(tg.outputs) ? Number(tg.outputs[i]) : 0;
      await sendToolIo("/api/tool-io/tgpio", {pin: i, value: cur ? 0 : 1}, btn);
    });
  }
}

$("tgpioResetErr").addEventListener("click", async (event) => {
  await sendToolIo("/api/tool-io/tgpio", {reset_error: true}, event.currentTarget);
});

// ---- Render ----
function renderToolIo(s) {
  latestStatus = s;
  const tio = s && s.tool_io;
  const runBusy = Boolean(s && s.run && RUN_BUSY.includes(s.run.state));
  const blockWhy = isArmEnergizeBlocked(s);

  const banner = $("toolIoSafetyBanner");
  banner.hidden = !blockWhy;
  if (blockWhy) setText($("toolIoSafetyText"), blockWhy);

  if (!tio) {
    $("toolIoBadge").dataset.state = "standby";
    setText($("toolIoBadgeText"), "Standby");
    return;
  }
  if (!busy && tio.activeTool && tio.activeTool !== selectedTool && !document.activeElement?.closest("#toolIoSelect")) {
    selectedTool = tio.activeTool;
    updateActivePane();
  }

  const tg = tio.tgpio || {};
  const e2 = tio.flxie2 || {};
  const fv = tio.flxiv || {};
  const activeDev = selectedTool === "flxie2" ? e2 : selectedTool === "flxiv" ? fv : tg;
  const devState = activeDev.status || (activeDev.connected ? "connected" : "standby");
  $("toolIoBadge").dataset.state = devState;
  setText(
    $("toolIoBadgeText"),
    devState === "connected" ? "Connected" : devState === "unpowered" ? "24 V Off" : "Standby",
  );

  // --- FlxiE2 ---
  const curMm = clamp(e2.posCurrentMm ?? 85, 0, 100);
  const tgtMm = clamp(e2.posTargetMm ?? curMm, 0, 100);
  const currA = Math.abs(Number(e2.currActualA || 0));
  const limA = clamp(e2.currLimitA ?? 1.5, 0.1, 2.5);
  const forceN = Math.max(0, Number(e2.forceEstN || 0));
  const grasped = Boolean(e2.graspDetected);
  const moving = e2.graspState === 1;

  setText($("flxie2PosReadout"), `${curMm.toFixed(1)} mm`);
  setText($("flxie2TargetReadout"), `Target ${tgtMm.toFixed(1)} mm`);

  // Dual jaw graphic: 0 mm = closed center (left jaw ends at 46%, right jaw starts at 54%), 100 mm = full wide.
  const openFrac = curMm / 100;
  const jawWidthPct = 44 - openFrac * 36;
  $("flxie2JawLeft").style.width = `${jawWidthPct.toFixed(1)}%`;
  $("flxie2JawRight").style.width = `${jawWidthPct.toFixed(1)}%`;
  $("flxie2JawWell").dataset.state = grasped ? "grasped" : moving ? "moving" : e2.connected ? "open" : "standby";
  $("flxie2PartDot").hidden = !grasped;

  const gPill = $("flxie2GraspPill");
  gPill.dataset.state = grasped ? "grasped" : moving ? "moving" : e2.graspState === 3 ? "empty" : "idle";
  setText(
    $("flxie2GraspText"),
    grasped ? "Grasp Detected"
      : moving ? "Moving Jaws"
      : e2.graspState === 3 ? "Closed (No Part)"
      : e2.unlocked ? "Unlocked (0x22)"
      : "Open / Ready",
  );

  if (!widthDirty) {
    $("flxie2WidthSlider").value = curMm.toFixed(1);
    $("flxie2WidthInput").value = curMm.toFixed(1);
  }
  if (!forceDirty) {
    $("flxie2ForceSlider").value = limA.toFixed(2);
    setText($("flxie2ForceVal"), `${limA.toFixed(2)} A`);
  }

  const currPct = clamp((currA / 2.5) * 100, 0, 100);
  $("flxie2CurrBar").style.transform = `scaleX(${(currPct / 100).toFixed(3)})`;
  $("flxie2CurrTrack").setAttribute("aria-valuenow", currA.toFixed(2));
  $("flxie2CurrTrack").dataset.tone = grasped ? "grasped" : currA > limA * 0.8 ? "warn" : "ok";
  setText($("flxie2CurrReadout"), `${currA.toFixed(2)} A · ${forceN.toFixed(1)} N`);
  setText(
    $("flxie2MetaReadout"),
    `${Number(e2.busVolt || 0).toFixed(1)} V · Mode ${e2.motionMode === 3 ? "Current" : "Position"} · Err ${e2.errorCode || 0}`,
  );
  setText($("flxie2UnlockBtn"), e2.unlocked ? "Lock Jaws" : "Unlock Jaws");
  $("flxie2UnlockBtn").classList.toggle("active", Boolean(e2.unlocked));
  $("flxie2ResetErr").dataset.hasErr = e2.errorCode ? "true" : "false";

  // Energizing buttons reflect safety lock visually but remain clickable to report refusal reason clearly.
  $("flxie2MoveBtn").disabled = runBusy;
  for (const btn of $("flxie2Presets").querySelectorAll("button[data-preset]")) {
    btn.disabled = runBusy;
    const isSafe = btn.dataset.preset === "open";
    btn.setAttribute("aria-disabled", String(!isSafe && Boolean(blockWhy)));
  }

  // --- FlxiV ---
  const kpa = Number(fv.pressureKpa || 0);
  const vacPct = clamp(fv.vacuumPct ?? ((-kpa / 72) * 100), 0, 100);
  const hold = Boolean(fv.vacuumHold);
  const sucOn = Boolean(fv.suctionOn);
  $("flxivSuctionBtn").classList.toggle("active", sucOn);
  $("flxivSuctionBtn").setAttribute("aria-pressed", String(sucOn));
  $("flxivSuctionBtn").setAttribute("aria-disabled", String(Boolean(blockWhy)));
  $("flxivSuctionBtn").disabled = runBusy;
  $("flxivReleaseBtn").disabled = runBusy;
  $("flxivHoldPill").dataset.state = hold ? "hold" : sucOn ? "searching" : "released";
  setText($("flxivHoldText"), hold ? "Vacuum Hold" : sucOn ? "Searching Seal" : "Released");
  $("flxivVacBar").style.transform = `scaleX(${(vacPct / 100).toFixed(3)})`;
  $("flxivVacTrack").setAttribute("aria-valuenow", vacPct.toFixed(0));
  $("flxivVacTrack").dataset.tone = hold ? "hold" : sucOn ? "searching" : "idle";
  setText($("flxivPressureVal"), `${kpa.toFixed(1)} kPa · ${vacPct.toFixed(0)}%`);
  setText($("flxivMetaReadout"), `ID 102 · State ${fv.suctionLabel || "released"} · Err ${fv.errorCode || 0}`);

  // --- TGPIO ---
  const railOn = Boolean(tg.rail24v);
  $("tgpioRailToggle").classList.toggle("active", railOn);
  $("tgpioRailToggle").setAttribute("aria-pressed", String(railOn));
  $("tgpioRailToggle").disabled = runBusy;
  setText($("tgpioRailLabel"), railOn ? "24 V Rail ON" : "24 V Rail OFF");
  setText($("tgpioRailReadout"), `${Number(tg.busVolt || 0).toFixed(2)} V · ${Number(tg.busCurr || 0).toFixed(2)} A`);
  const outs = Array.isArray(tg.outputs) ? tg.outputs : [0, 0, 0, 0];
  const ins = Array.isArray(tg.inputs) ? tg.inputs : [0, 0, 0, 0];
  for (let i = 0; i < 4; i += 1) {
    const doBtn = $(`tgpioDo${i}`);
    if (doBtn) {
      const on = Boolean(outs[i]);
      doBtn.classList.toggle("active", on);
      doBtn.setAttribute("aria-pressed", String(on));
      doBtn.disabled = runBusy;
    }
    const diEl = $(`tgpioDi${i}`);
    if (diEl) {
      diEl.dataset.on = ins[i] ? "1" : "0";
    }
  }
  setText($("tgpioMetaReadout"), `IN 0x${(tg.digitIn || 0).toString(16).toUpperCase().padStart(2, "0")} · OUT 0x${(tg.digitOut || 0).toString(16).toUpperCase().padStart(2, "0")} · Err ${tg.errorCode || 0}`);
}

updateActivePane();
P.listeners.push(renderToolIo);
if (P.status()) renderToolIo(P.status());
