// Stage 7 Jog Panel UI: Automatic Payload Identification, Sealed Profile Verification,
// Cartesian Impedance Compliance Presets, Ferraguti-Secchi Virtual Energy Tank Gauge,
// and Live Deviation / Guard Readouts. Builds on window.jogPanel.

const P = window.jogPanel;
const {el, setText} = P;
const $ = (id) => document.getElementById(id);

const RUN_BUSY = ["running", "pausing", "stopping", "paused"];
const S7_CFG = (P.config && P.config.stage7) || {};

const FALLBACK_PRESETS = {
  peg_in_hole: {
    id: "peg_in_hole", name: "Peg-in-Hole", title: "Peg-in-Hole Insertion",
    k_cart: [120, 120, 400, 4, 4, 18], d_cart: [45, 45, 115, 1.5, 1.5, 4],
    f_ff_task: [0, 0, -6.0, 0, 0, 0], f_lin_max_n: 15.0, m_rot_max_nm: 1.5, power_max_w: 10.0,
    tank_init_j: 0.50, tank_max_j: 2.00, tank_soft_j: 0.20, tank_min_j: 0.05,
    max_dev_lin_mm: 20.0, max_dev_rot_deg: 12.0, v_slip_max_mm_s: 35.0,
  },
  pen_leaf_spring: {
    id: "pen_leaf_spring", name: "Leaf-Spring Pen", title: "Leaf-Spring Pen Contact",
    k_cart: [900, 900, 250, 25, 25, 15], d_cart: [180, 180, 65, 4.5, 4.5, 3.5],
    f_ff_task: [0, 0, -0.5, 0, 0, 0], f_lin_max_n: 4.5, m_rot_max_nm: 0.6, power_max_w: 5.0,
    tank_init_j: 0.50, tank_max_j: 2.00, tank_soft_j: 0.20, tank_min_j: 0.05,
    max_dev_lin_mm: 15.0, max_dev_rot_deg: 8.0, v_slip_max_mm_s: 35.0,
  },
  chess_placement: {
    id: "chess_placement", name: "Chess Placement", title: "Chess Gentle Placement",
    k_cart: [700, 700, 200, 18, 18, 12], d_cart: [150, 150, 50, 3.8, 3.8, 3.0],
    f_ff_task: [0, 0, 0.0, 0, 0, 0], f_lin_max_n: 6.0, m_rot_max_nm: 0.8, power_max_w: 5.0,
    tank_init_j: 0.50, tank_max_j: 2.00, tank_soft_j: 0.20, tank_min_j: 0.05,
    max_dev_lin_mm: 15.0, max_dev_rot_deg: 8.0, v_slip_max_mm_s: 35.0,
  },
};

const PRESETS = S7_CFG.presets || FALLBACK_PRESETS;
const TOOL_PROFILES = S7_CFG.toolProfiles || [];

let latestStatus = null;
let selectedPreset = "peg_in_hole";
let idMode = "8pose";
let stagedFffZ = PRESETS[selectedPreset].f_ff_task[2];
let stagedKz = PRESETS[selectedPreset].k_cart[2];
let lastImpActive = false;
let tuneDirty = false;
let busyRequest = false;

const signedNum = (v, digits = 1) => {
  const n = Number(v);
  if (!Number.isFinite(n)) return "\u2014";
  const abs = Math.abs(n).toFixed(digits);
  if (Number(abs) === 0) return `0.${"0".repeat(digits)}`.replace(/\.$/, "");
  return `${n >= 0 ? "+" : "\u2212"}${abs}`;
};

const fmt = (v, digits = 2) => (Number.isFinite(Number(v)) ? Number(v).toFixed(digits) : "\u2014");

async function sendStage7(path, body, key) {
  busyRequest = true;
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
    if (reply.stage7) {
      if (P.applyStage7) P.applyStage7(reply.stage7);
      else if (latestStatus) {
        latestStatus = {...latestStatus, stage7: reply.stage7};
        renderStage7(latestStatus);
      }
    }
    return reply;
  } catch (e) {
    P.say("The jog panel server isn't answering. Is jog_server.py still running?", "bad");
    if (key) P.refuse(key);
    return null;
  } finally {
    busyRequest = false;
  }
}

// ---- Tool profile quick selector ----
function initToolProfiles() {
  const sel = $("stageSevenToolSelect");
  sel.replaceChildren(...TOOL_PROFILES.map((p) => {
    const opt = el("option", "", `${p.name} (${p.mass_kg.toFixed(3)} kg)`);
    opt.value = p.id;
    return opt;
  }));
  if (TOOL_PROFILES.some((p) => p.id === "v5_utility_hook")) sel.value = "v5_utility_hook";
  updateToolCue();
}

function updateToolCue() {
  const prof = TOOL_PROFILES.find((p) => p.id === $("stageSevenToolSelect").value);
  if (!prof) {
    setText($("stageSevenToolTcpCue"), "");
    return;
  }
  const [cx, cy, cz] = prof.com_mm;
  const [tx, ty, tz] = prof.tcp_mm;
  setText(
    $("stageSevenToolTcpCue"),
    `CoM [${signedNum(cx, 2)}, ${signedNum(cy, 2)}, ${signedNum(cz, 1)}] mm · TCP [${signedNum(tx, 1)}, ${signedNum(ty, 1)}, ${signedNum(tz, 1)}] mm`,
  );
}

$("stageSevenToolSelect").addEventListener("change", updateToolCue);

$("stageSevenToolLoad").addEventListener("click", async (event) => {
  const pid = $("stageSevenToolSelect").value;
  if (!pid) return;
  await sendStage7("/api/stage7/payload/load", {profile_id: pid}, event.currentTarget);
});

$("stageSevenSealedLoad").addEventListener("click", async (event) => {
  const path = $("stageSevenSealedPath").value.trim();
  const sha256 = $("stageSevenSealedSha").value.trim();
  await sendStage7("/api/stage7/payload/load", {path, sha256}, event.currentTarget);
});

// ---- Auto Payload ID mode toggle & start ----
const idModeKeys = [...$("stageSevenIdMode").querySelectorAll("button[data-value]")];
idModeKeys.forEach((btn) => {
  btn.addEventListener("click", () => {
    idMode = btn.dataset.value;
    idModeKeys.forEach((k) => k.setAttribute("aria-pressed", String(k.dataset.value === idMode)));
  });
});

$("stageSevenSafetyCheck").addEventListener("change", () => renderStage7(latestStatus));

$("stageSevenIdStart").addEventListener("click", async (event) => {
  if (!$("stageSevenSafetyCheck").checked) {
    P.say("Confirm cart casters are locked and workspace is clear before starting Payload ID.", "bad");
    P.refuse(event.currentTarget);
    return;
  }
  const fast = idMode === "6pose";
  const body = {
    fast_6pose: fast,
    diagonal_2hold: fast,
    apply: true,
    holds: fast ? 2 : 4,
  };
  const s7 = latestStatus && latestStatus.stage7;
  if (s7 && s7.backend === "sim") {
    const chosen = $("stageSevenToolSelect").value;
    if (chosen) body.sim_profile_id = chosen;
  }
  await sendStage7("/api/stage7/payload/id", body, event.currentTarget);
});

// ---- Compliance presets & bounded inline tuning ----
const presetButtons = [...$("stageSevenPresets").querySelectorAll("button[data-preset]")];

function selectPreset(id, {syncInputs = true} = {}) {
  if (!PRESETS[id]) return;
  selectedPreset = id;
  const p = PRESETS[id];
  presetButtons.forEach((btn) => {
    const on = btn.dataset.preset === id;
    btn.classList.toggle("selected", on);
    btn.setAttribute("aria-pressed", String(on));
  });
  if (syncInputs) {
    stagedFffZ = p.f_ff_task[2];
    stagedKz = p.k_cart[2];
    const fffInput = $("stageSevenTuneFff");
    fffInput.min = String(-p.f_lin_max_n);
    fffInput.max = String(p.f_lin_max_n);
    fffInput.value = Number(stagedFffZ).toFixed(1);
    $("stageSevenTuneKz").value = String(Math.round(stagedKz));
    tuneDirty = false;
  }
  renderSpecStrip(null);
}

presetButtons.forEach((btn) => {
  btn.addEventListener("click", () => {
    selectPreset(btn.dataset.preset, {syncInputs: true});
    renderStage7(latestStatus);
  });
});

$("stageSevenTuneFff").addEventListener("input", () => { tuneDirty = true; });
$("stageSevenTuneKz").addEventListener("input", () => { tuneDirty = true; });

function readTuneInputs() {
  const p = PRESETS[selectedPreset] || PRESETS.peg_in_hole;
  const fffRaw = Number($("stageSevenTuneFff").value);
  const kzRaw = Number($("stageSevenTuneKz").value);
  const fffZ = Number.isFinite(fffRaw) ? fffRaw : p.f_ff_task[2];
  const kz = Number.isFinite(kzRaw) ? kzRaw : p.k_cart[2];
  return {fffZ, kz, p};
}

$("stageSevenTuneApply").addEventListener("click", async (event) => {
  const {fffZ, kz, p} = readTuneInputs();
  const s7 = latestStatus && latestStatus.stage7;
  const imp = s7 && s7.impedance;
  if (imp && imp.active) {
    const kCart = [...(imp.kCart || p.k_cart)];
    kCart[2] = kz;
    const fFf = [...(imp.fFfTask || p.f_ff_task)];
    fFf[2] = fffZ;
    const reply = await sendStage7("/api/stage7/impedance/target", {f_ff_task: fFf, k_cart: kCart}, event.currentTarget);
    if (reply) {
      stagedFffZ = fffZ;
      stagedKz = kz;
      tuneDirty = false;
    }
  } else {
    if (Math.abs(fffZ) > p.f_lin_max_n) {
      P.say(`F_ff Z (${fffZ} N) exceeds ${p.name} F_max (${p.f_lin_max_n} N).`, "bad");
      P.refuse(event.currentTarget);
      return;
    }
    if (kz < 0 || kz > 2000) {
      P.say(`K_z (${kz} N/m) must be between 0 and 2000 N/m.`, "bad");
      P.refuse(event.currentTarget);
      return;
    }
    stagedFffZ = fffZ;
    stagedKz = kz;
    tuneDirty = false;
    renderSpecStrip(imp);
    P.say(`Staged ${p.name} tuning: F_ff Z = ${signedNum(fffZ, 1)} N, K_z = ${Math.round(kz)} N/m.`, "ok");
  }
});

$("stageSevenImpToggle").addEventListener("click", async (event) => {
  const key = event.currentTarget;
  const s7 = latestStatus && latestStatus.stage7;
  const imp = s7 && s7.impedance;
  if (imp && imp.active) {
    await sendStage7("/api/stage7/impedance/exit", {reason: "impedance_operator_exit"}, key);
    return;
  }
  const {fffZ, kz, p} = readTuneInputs();
  const kCart = [...p.k_cart];
  kCart[2] = kz;
  const fFf = [...p.f_ff_task];
  fFf[2] = fffZ;
  const reply = await sendStage7("/api/stage7/impedance/enter", {
    preset: selectedPreset,
    k_cart: kCart,
    d_cart: [...p.d_cart],
    f_ff_task: fFf,
  }, key);
  if (reply) tuneDirty = false;
});

function renderSpecStrip(imp) {
  const active = Boolean(imp && imp.active);
  const p = PRESETS[(active && imp.preset) || selectedPreset] || PRESETS.peg_in_hole;
  const k = active && Array.isArray(imp.kCart) ? imp.kCart : [...p.k_cart.slice(0, 2), stagedKz, ...p.k_cart.slice(3)];
  const d = active && Array.isArray(imp.dCart) ? imp.dCart : p.d_cart;
  const f = active && Array.isArray(imp.fFfTask) ? imp.fFfTask : [0, 0, stagedFffZ, 0, 0, 0];
  const fMax = active ? imp.fLinMaxN : p.f_lin_max_n;
  const mMax = active ? imp.mRotMaxNm : p.m_rot_max_nm;
  const pMax = active ? imp.powerMaxW : p.power_max_w;
  const devLin = active ? imp.maxDevLinMm : p.max_dev_lin_mm;
  const devRot = active ? imp.maxDevRotDeg : p.max_dev_rot_deg;

  const strip = $("stageSevenSpecLine");
  strip.replaceChildren();
  const addItem = (label, val) => {
    const sp = el("span", "");
    sp.append(`${label} `, el("b", "", val));
    strip.append(sp);
  };
  addItem("K_lin", `[${Math.round(k[0])}, ${Math.round(k[1])}, ${Math.round(k[2])}] N/m`);
  addItem("K_rot", `[${k[3]}, ${k[4]}, ${k[5]}] Nm/rad`);
  addItem("D_lin", `[${Math.round(d[0])}, ${Math.round(d[1])}, ${Math.round(d[2])}] N·s/m`);
  addItem("F_ff Z", `${signedNum(f[2], 1)} N`);
  addItem("F_max", `${Number(fMax).toFixed(1)} N / ${Number(mMax).toFixed(1)} Nm`);
  addItem("P_max", `${Number(pMax).toFixed(0)} W`);
  addItem("Max Dev", `${Number(devLin).toFixed(0)} mm / ${Number(devRot).toFixed(0)}°`);
}

function exitReasonTone(reason) {
  if (!reason) return "idle";
  if (reason === "impedance_operator_exit") return "ok";
  if (reason === "impedance_operator_stop") return "warn";
  return "bad";
}

function renderStage7(s) {
  latestStatus = s;
  const live = Boolean(s && s.live);
  const s7 = s && s.stage7;
  const comm = (s7 && s7.commission) || {};
  const pay = (s7 && s7.payload) || {};
  const imp = (s7 && s7.impedance) || {};
  const admittedPay = Boolean(live && comm.stage7_payload_id_admitted);
  const admittedImp = Boolean(live && comm.stage7_impedance_admitted);
  const admittedAny = admittedPay || admittedImp;
  const verified = Boolean(admittedAny && pay.verified);
  const runState = s && s.run ? s.run.state : "idle";
  const armMoving = Boolean(live && (s.state === 1 || s.state === 3 || s.queued > 0 || s.goal || RUN_BUSY.includes(runState)));
  const armReady = Boolean(live && s.enabled && !s.err && !s.stopAlarm && [0, 2].includes(s.state)
    && !s.freedrive && !RUN_BUSY.includes(runState));

  // Header status pill
  const pill = $("stageSevenPayloadPill");
  if (!admittedAny) {
    pill.dataset.state = "unavailable";
    setText($("stageSevenPayloadPillText"), live ? "PRE-STAGE-7 · UNAVAILABLE" : "OFFLINE");
  } else if (verified) {
    pill.dataset.state = "verified";
    const shortSha = pay.sha256 ? ` · ${pay.sha256.slice(0, 8)}` : "";
    setText($("stageSevenPayloadPillText"), `VERIFIED SEALED${shortSha}`);
  } else {
    pill.dataset.state = "unverified";
    setText($("stageSevenPayloadPillText"), "UNVERIFIED — 0x20=3 LOCKED");
  }

  // Graceful degradation notice & unverified fail-closed lockout banner
  $("stageSevenUnavailable").hidden = admittedAny;
  if (!admittedAny) {
    setText(
      $("stageSevenUnavailableText"),
      (s7 && s7.capabilityNote)
        || "Stage 7 payload identification and Cartesian impedance are not admitted on this controller.",
    );
  }
  const showLockBanner = admittedAny && !verified;
  $("stageSevenLockBanner").hidden = !showLockBanner;

  // Flange-frame payload telemetry
  setText($("stageSevenProfileName"), admittedAny ? (pay.profileName || pay.source || "Active payload") : "Not admitted");
  setText($("stageSevenMass"), admittedAny ? `${fmt(pay.massKg, 3)} kg` : "\u2014");
  const com = Array.isArray(pay.comMm) && pay.comMm.length === 3 ? pay.comMm : null;
  setText(
    $("stageSevenCom"),
    admittedAny && com ? `[${signedNum(com[0], 2)}, ${signedNum(com[1], 2)}, ${signedNum(com[2], 1)}] mm` : "\u2014",
  );
  setText($("stageSevenSource"), admittedAny ? (pay.source || "unknown") : "\u2014");
  const shaNode = $("stageSevenShaBadge");
  if (!admittedAny) {
    setText(shaNode, "\u2014");
    shaNode.title = "";
    shaNode.classList.remove("verified", "locked");
  } else if (verified && pay.sha256) {
    setText(shaNode, `sha256:${pay.sha256.slice(0, 10)}`);
    shaNode.title = pay.sha256;
    shaNode.classList.add("verified");
    shaNode.classList.remove("locked");
  } else if (verified) {
    setText(shaNode, "verified");
    shaNode.title = "";
    shaNode.classList.add("verified");
    shaNode.classList.remove("locked");
  } else {
    setText(shaNode, "UNSEALED");
    shaNode.title = "Payload profile is unverified; torque mode and impedance are locked.";
    shaNode.classList.add("locked");
    shaNode.classList.remove("verified");
  }

  // Payload loader & Auto-ID controls
  const sweep = pay.idSweep || {};
  const sweepRunning = Boolean(sweep.running);
  const impActive = Boolean(admittedImp && imp.active);
  const canLoadProfile = admittedAny && !impActive && !sweepRunning && !RUN_BUSY.includes(runState);
  $("stageSevenToolSelect").disabled = !admittedAny;
  $("stageSevenToolLoad").disabled = !canLoadProfile || (s7 && s7.backend !== "sim");
  $("stageSevenToolLoad").title = !admittedAny
    ? "Stage 7 not admitted on this controller"
    : (s7 && s7.backend !== "sim")
      ? "Quick tool loader is available in offline --sim mode; use path + SHA-256 on live controllers"
      : impActive ? "Exit Cartesian impedance first" : "Load verified sealed payload profile";
  $("stageSevenSealedPath").disabled = !canLoadProfile;
  $("stageSevenSealedSha").disabled = !canLoadProfile;
  $("stageSevenSealedLoad").disabled = !canLoadProfile;

  const safetyChecked = $("stageSevenSafetyCheck").checked;
  const canStartId = admittedPay && armReady && !armMoving && !impActive && !sweepRunning && safetyChecked;
  $("stageSevenIdStart").disabled = !canStartId;
  $("stageSevenIdStart").title = !admittedPay ? "Stage 7 Payload ID is not admitted on this controller"
    : sweepRunning ? "Payload ID sweep in progress"
    : impActive ? "Exit Cartesian impedance first"
    : !armReady ? "Hold Enable so motors are on and arm is idle"
    : !safetyChecked ? "Confirm cart casters are locked and workspace is clear"
    : "Start automatic flange payload identification sweep";
  setText($("stageSevenIdStart"), sweepRunning ? "Identifying…" : "Start Payload ID");

  // Progress bar
  const progBox = $("stageSevenIdProgress");
  if (sweepRunning || (sweep.poseTotal > 0 && sweep.progressPct > 0)) {
    progBox.hidden = false;
    const pct = Math.max(0, Math.min(100, Number(sweep.progressPct) || 0));
    progBox.dataset.done = (!sweepRunning && pct >= 100) ? "1" : "0";
    setText(
      $("stageSevenIdProgressText"),
      sweepRunning
        ? `Running ${sweep.mode === "6pose_2hold" ? "6-pose fast" : "8-pose diagnostic"} sweep · Pose ${sweep.poseIndex} / ${sweep.poseTotal}`
        : `Completed ${sweep.mode === "6pose_2hold" ? "6-pose" : "8-pose"} sweep · ${sweep.poseTotal} / ${sweep.poseTotal} poses`,
    );
    setText($("stageSevenIdEta"), sweepRunning ? `ETA ${fmt(sweep.etaS, 1)} s` : "Verified");
    $("stageSevenIdProgressFill").style.transform = `scaleX(${(pct / 100).toFixed(4)})`;
    $("stageSevenIdProgressBar").setAttribute("aria-valuenow", pct.toFixed(0));
  } else {
    progBox.hidden = true;
  }

  // Diagnostic result strip
  const res = sweep.lastResult;
  const resBox = $("stageSevenIdResult");
  if (admittedAny && res) {
    resBox.hidden = false;
    setText($("stageSevenIdMass"), `${fmt(res.mHatKg, 3)} ± ${fmt(res.sigmaMKg, 4)} kg`);
    const rc = res.comMm || [0, 0, 0];
    setText($("stageSevenIdCom"), `[${signedNum(rc[0], 2)}, ${signedNum(rc[1], 2)}, ${signedNum(rc[2], 1)}] mm`);
    setText($("stageSevenIdCond"), fmt(res.condScaled, 2));
    setText($("stageSevenIdRms"), `${fmt(res.weightedRmsNm, 3)} Nm`);
  } else {
    resBox.hidden = true;
  }

  // Sync preset & live tuning inputs when impedance becomes active
  if (impActive && imp.preset && PRESETS[imp.preset]) {
    if (selectedPreset !== imp.preset || (!lastImpActive && !tuneDirty)) {
      selectPreset(imp.preset, {syncInputs: false});
      if (!tuneDirty) {
        const fff = Array.isArray(imp.fFfTask) ? imp.fFfTask[2] : PRESETS[imp.preset].f_ff_task[2];
        const kz = Array.isArray(imp.kCart) ? imp.kCart[2] : PRESETS[imp.preset].k_cart[2];
        stagedFffZ = fff;
        stagedKz = kz;
        $("stageSevenTuneFff").min = String(-(imp.fLinMaxN || PRESETS[imp.preset].f_lin_max_n));
        $("stageSevenTuneFff").max = String(imp.fLinMaxN || PRESETS[imp.preset].f_lin_max_n);
        $("stageSevenTuneFff").value = Number(fff).toFixed(1);
        $("stageSevenTuneKz").value = String(Math.round(kz));
      }
    }
  }
  lastImpActive = impActive;

  presetButtons.forEach((btn) => { btn.disabled = impActive; });
  renderSpecStrip(impActive ? imp : null);

  // Inline tuning controls
  $("stageSevenTuneFff").disabled = !admittedImp;
  $("stageSevenTuneKz").disabled = !admittedImp;
  $("stageSevenTuneApply").disabled = !admittedImp || busyRequest;
  setText($("stageSevenTuneApply"), impActive ? "Apply Live" : "Stage Tuning");

  // Enter / Exit Impedance button (strict fail-closed gating + descriptive tooltip)
  const impBtn = $("stageSevenImpToggle");
  let lockWhy = "";
  if (!live) lockWhy = "Locked: no live controller status";
  else if (!admittedImp) lockWhy = "Locked: Stage 7 impedance not admitted";
  else if (s.stopAlarm) lockWhy = "Locked: use the hardware E-stop";
  else if (s.err) lockWhy = "Locked: clear controller fault first";
  else if (!s.enabled || s.state === 4) lockWhy = "Locked: hold Enable to arm motors";
  else if (RUN_BUSY.includes(runState)) lockWhy = "Locked: a program is running";
  else if (s.freedrive) lockWhy = "Locked: leave freedrive first";
  else if (sweepRunning) lockWhy = "Locked: Payload ID sweep running";
  else if (!verified) lockWhy = "Locked: payload unverified (load sealed or run ID)";
  else if (armMoving) lockWhy = "Locked: wait for arm to settle";

  impBtn.classList.toggle("active", impActive);
  impBtn.disabled = impActive ? false : Boolean(lockWhy);
  setText($("stageSevenImpLabel"), impActive ? "Exit Impedance" : "Enter Impedance");
  setText(
    $("stageSevenImpSub"),
    impActive ? "Return cleanly to Position Hold" : (lockWhy || `${PRESETS[selectedPreset].name} · verified`),
  );
  impBtn.title = impActive ? "Exit Cartesian impedance cleanly to armed-hold" : (lockWhy || "Enter Cartesian impedance mode");

  setText(
    $("stageSevenImpStatusCue"),
    !admittedImp ? "Not admitted"
      : impActive ? `ACTIVE · ${PRESETS[imp.preset]?.title || imp.preset}`
      : verified ? "Ready · Sealed payload verified"
      : "Blocked · Unverified payload",
  );

  // Ferraguti-Secchi Virtual Energy Tank Gauge
  const tMax = Number(imp.tankMaxJ || PRESETS[selectedPreset].tank_max_j || 2.0);
  const tSoft = Number(imp.tankSoftJ || PRESETS[selectedPreset].tank_soft_j || 0.2);
  const tMin = Number(imp.tankMinJ || PRESETS[selectedPreset].tank_min_j || 0.05);
  const tCur = admittedImp ? Math.max(0, Math.min(tMax, Number(imp.tankEnergyJ) || 0)) : 0;
  const alpha = admittedImp ? Math.max(0, Math.min(1, Number(imp.alphaTank) || 0)) : 0;
  const tankZone = !admittedImp ? "ok" : (tCur <= tMin ? "min" : tCur <= tSoft ? "soft" : "ok");

  const tankCard = $("stageSevenTankCard");
  tankCard.dataset.zone = tankZone;
  setText($("stageSevenTankValue"), admittedImp ? `${tCur.toFixed(2)} / ${tMax.toFixed(2)} J` : "\u2014");
  const alphaPct = Math.round(alpha * 100);
  setText($("stageSevenAlphaValue"), admittedImp ? `α_tank ${alphaPct}%` : "α_tank \u2014");
  setText($("stageSevenAlphaPct"), admittedImp ? `${alphaPct}%` : "\u2014");

  const minPct = (tMin / tMax) * 100;
  const softPct = (tSoft / tMax) * 100;
  $("stageSevenTankZoneMin").style.width = `${minPct.toFixed(2)}%`;
  $("stageSevenTankZoneSoft").style.left = `${minPct.toFixed(2)}%`;
  $("stageSevenTankZoneSoft").style.width = `${Math.max(0, softPct - minPct).toFixed(2)}%`;
  $("stageSevenTankFill").style.transform = `scaleX(${(tMax > 0 ? tCur / tMax : 0).toFixed(4)})`;
  $("stageSevenAlphaFill").style.transform = `scaleX(${alpha.toFixed(4)})`;
  setText($("stageSevenMarkMin"), `T_min ${tMin.toFixed(2)} J`);
  setText($("stageSevenMarkSoft"), `T_soft ${tSoft.toFixed(2)} J`);
  setText($("stageSevenMarkMax"), `${tMax.toFixed(2)} J`);

  const tankTrack = $("stageSevenTankTrack");
  tankTrack.setAttribute("aria-valuemax", tMax.toFixed(2));
  tankTrack.setAttribute("aria-valuenow", tCur.toFixed(3));
  tankTrack.setAttribute("aria-valuetext", `${tCur.toFixed(2)} of ${tMax.toFixed(2)} joules, alpha ${alphaPct}%`);
  $("stageSevenAlphaTrack").setAttribute("aria-valuenow", String(alphaPct));

  // Deviation & Guard Meters
  const maxLin = Number(imp.maxDevLinMm || PRESETS[selectedPreset].max_dev_lin_mm || 20);
  const maxRot = Number(imp.maxDevRotDeg || PRESETS[selectedPreset].max_dev_rot_deg || 12);
  const curLin = admittedImp ? Math.max(0, Number(imp.devLinMm) || 0) : 0;
  const curRot = admittedImp ? Math.max(0, Number(imp.devRotDeg) || 0) : 0;
  const linRatio = maxLin > 0 ? Math.min(1, curLin / maxLin) : 0;
  const rotRatio = maxRot > 0 ? Math.min(1, curRot / maxRot) : 0;

  setText($("stageSevenDevLinValue"), admittedImp ? `${curLin.toFixed(1)} / ${maxLin.toFixed(1)} mm` : "\u2014");
  $("stageSevenDevLinFill").style.transform = `scaleX(${linRatio.toFixed(4)})`;
  $("stageSevenDevLinTrack").setAttribute("aria-valuemax", maxLin.toFixed(1));
  $("stageSevenDevLinTrack").setAttribute("aria-valuenow", curLin.toFixed(1));
  $("stageSevenDevLinCard").classList.toggle("high", linRatio >= 0.85);
  $("stageSevenDevLinCard").classList.toggle("warn", linRatio >= 0.65 && linRatio < 0.85);

  setText($("stageSevenDevRotValue"), admittedImp ? `${curRot.toFixed(1)} / ${maxRot.toFixed(1)}°` : "\u2014");
  $("stageSevenDevRotFill").style.transform = `scaleX(${rotRatio.toFixed(4)})`;
  $("stageSevenDevRotTrack").setAttribute("aria-valuemax", maxRot.toFixed(1));
  $("stageSevenDevRotTrack").setAttribute("aria-valuenow", curRot.toFixed(1));
  $("stageSevenDevRotCard").classList.toggle("high", rotRatio >= 0.85);
  $("stageSevenDevRotCard").classList.toggle("warn", rotRatio >= 0.65 && rotRatio < 0.85);

  // Guard footer: contact Fz, entries/exits, last exit reason
  const cf = Array.isArray(imp.contactForceN) ? imp.contactForceN : [0, 0, 0];
  setText($("stageSevenContactForce"), admittedImp ? `${signedNum(cf[2], 1)} N` : "\u2014");
  setText($("stageSevenCycleCounts"), admittedImp ? `${imp.entries || 0} / ${imp.exits || 0}` : "0 / 0");
  const reason = imp.lastExitReason || "";
  const exitBadge = $("stageSevenExitReason");
  setText(exitBadge, reason || "none");
  exitBadge.dataset.tone = exitReasonTone(reason);
}

initToolProfiles();
selectPreset("peg_in_hole", {syncInputs: true});
P.listeners.push(renderStage7);
renderStage7(P.status());
