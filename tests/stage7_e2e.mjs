// Live Chromium end-to-end tests for the Stage 7 Jog Panel UI.
// Runs against a running Jog Panel server (passed as process.argv[2], e.g. http://127.0.0.1:PORT)
// and panel token (process.argv[3]) using either Playwright (if installed) or Chromium's native
// DevTools Protocol over Node 22's built-in WebSocket — zero external network contact.
//
// Optional argv[4] = "prestage7" runs the graceful degradation browser assertions instead.
import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";

const BASE = process.argv[2];
const TOKEN = process.argv[3] || "";
const MODE = process.argv[4] || "stage7";
if (!BASE) {
  console.error("Usage: node tests/stage7_e2e.mjs <base-url> [panel-token] [stage7|prestage7]");
  process.exit(2);
}

function findChromium() {
  const candidates = [];
  const localAppData = process.env.LOCALAPPDATA || "";
  if (localAppData) {
    const pwRoot = path.join(localAppData, "ms-playwright");
    if (fs.existsSync(pwRoot)) {
      const dirs = fs.readdirSync(pwRoot)
        .filter((d) => d.startsWith("chromium-") || d.startsWith("chromium_headless_shell-"))
        .sort()
        .reverse();
      for (const d of dirs) {
        candidates.push(path.join(pwRoot, d, "chrome-win64", "chrome.exe"));
        candidates.push(path.join(pwRoot, d, "chrome-win", "chrome.exe"));
        candidates.push(path.join(pwRoot, d, "chrome-headless-shell-win64", "chrome-headless-shell.exe"));
      }
    }
  }
  candidates.push(
    "C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe",
    "C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe",
    "C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe",
    "/usr/bin/chromium",
    "/usr/bin/chromium-browser",
    "/usr/bin/google-chrome",
  );
  return candidates.find((p) => fs.existsSync(p)) || null;
}

class CdpPage {
  constructor(ws, proc, userDir) {
    this.ws = ws;
    this.proc = proc;
    this.userDir = userDir;
    this.seq = 0;
    this.pending = new Map();
    this.consoleErrors = [];
    this.pageErrors = [];
    ws.addEventListener("message", (ev) => {
      const msg = JSON.parse(String(ev.data));
      if (msg.id && this.pending.has(msg.id)) {
        const { resolve, reject } = this.pending.get(msg.id);
        this.pending.delete(msg.id);
        if (msg.error) reject(new Error(msg.error.message || JSON.stringify(msg.error)));
        else resolve(msg.result);
      } else if (msg.method === "Runtime.consoleAPICalled" && msg.params.type === "error") {
        this.consoleErrors.push(msg.params.args.map((a) => a.value ?? a.description ?? "").join(" "));
      } else if (msg.method === "Runtime.exceptionThrown") {
        const det = msg.params.exceptionDetails || {};
        this.pageErrors.push(det.text || (det.exception && det.exception.description) || "exception");
      }
    });
  }

  send(method, params = {}) {
    const id = ++this.seq;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.ws.send(JSON.stringify({ id, method, params }));
    });
  }

  async eval(expr) {
    const res = await this.send("Runtime.evaluate", {
      expression: `(${expr})`,
      awaitPromise: true,
      returnByValue: true,
    });
    if (res.exceptionDetails) {
      throw new Error(res.exceptionDetails.text || JSON.stringify(res.exceptionDetails));
    }
    return res.result ? res.result.value : undefined;
  }

  async waitFor(fnExpr, timeoutMs = 8000, label = "condition") {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const ok = await this.eval(fnExpr);
      if (ok) return ok;
      await new Promise((r) => setTimeout(r, 80));
    }
    throw new Error(`Timed out waiting for ${label}`);
  }

  async click(selector) {
    const rect = await this.eval(`(() => {
      const el = document.querySelector(${JSON.stringify(selector)});
      if (!el) return { err: "missing" };
      if (el.disabled) return { err: "disabled" };
      el.scrollIntoView({block: "center"});
      const r = el.getBoundingClientRect();
      return { x: r.left + r.width / 2, y: r.top + r.height / 2 };
    })()`);
    if (rect.err) throw new Error(`Click ${selector} failed: ${rect.err}`);
    await this.send("Input.dispatchMouseEvent", { type: "mouseMoved", x: rect.x, y: rect.y });
    await this.send("Input.dispatchMouseEvent", { type: "mousePressed", x: rect.x, y: rect.y, button: "left", clickCount: 1 });
    await this.send("Input.dispatchMouseEvent", { type: "mouseReleased", x: rect.x, y: rect.y, button: "left", clickCount: 1 });
  }

  async setValue(selector, val) {
    const ok = await this.eval(`(() => {
      const el = document.querySelector(${JSON.stringify(selector)});
      if (!el) return false;
      el.value = ${JSON.stringify(String(val))};
      el.dispatchEvent(new Event("input", {bubbles: true}));
      el.dispatchEvent(new Event("change", {bubbles: true}));
      return true;
    })()`);
    if (!ok) throw new Error(`setValue ${selector} failed`);
  }

  async setChecked(selector, checked) {
    const ok = await this.eval(`(() => {
      const el = document.querySelector(${JSON.stringify(selector)});
      if (!el) return false;
      el.checked = ${Boolean(checked)};
      el.dispatchEvent(new Event("change", {bubbles: true}));
      return true;
    })()`);
    if (!ok) throw new Error(`setChecked ${selector} failed`);
  }

  async close() {
    try { this.ws.close(); } catch (_) {}
    try { this.proc.kill(); } catch (_) {}
    try { fs.rmSync(this.userDir, { recursive: true, force: true }); } catch (_) {}
  }
}

async function launchBrowser() {
  const exe = findChromium();
  if (!exe) throw new Error("No Chromium/Chrome/Edge executable found for browser E2E test");
  const userDir = fs.mkdtempSync(path.join(os.tmpdir(), "stage7-cdp-"));
  const proc = spawn(exe, [
    "--headless=new",
    "--disable-gpu",
    "--no-sandbox",
    "--disable-dev-shm-usage",
    "--remote-debugging-port=0",
    "--window-size=1440,900",
    `--user-data-dir=${userDir}`,
    "about:blank",
  ], { stdio: ["ignore", "pipe", "pipe"] });

  let wsBrowserUrl = null;
  let stderrBuf = "";
  await new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error(`Chromium startup timeout: ${stderrBuf.slice(-400)}`)), 15000);
    proc.stderr.on("data", (chunk) => {
      stderrBuf += chunk.toString();
      const m = /DevTools listening on (ws:\/\/[^\s]+)/.exec(stderrBuf);
      if (m) {
        wsBrowserUrl = m[1];
        clearTimeout(timer);
        resolve();
      }
    });
    proc.on("exit", (code) => {
      if (!wsBrowserUrl) {
        clearTimeout(timer);
        reject(new Error(`Chromium exited ${code}: ${stderrBuf.slice(-400)}`));
      }
    });
  });

  const debugOrigin = wsBrowserUrl.replace(/^ws:/, "http:").replace(/\/devtools\/.*$/, "");
  const listRes = await fetch(`${debugOrigin}/json/list`);
  const targets = await listRes.json();
  const pageTarget = targets.find((t) => t.type === "page") || targets[0];
  if (!pageTarget || !pageTarget.webSocketDebuggerUrl) {
    throw new Error("Could not find Chromium page debug target");
  }
  const ws = new WebSocket(pageTarget.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {
    ws.addEventListener("open", resolve, { once: true });
    ws.addEventListener("error", reject, { once: true });
  });
  const page = new CdpPage(ws, proc, userDir);
  await page.send("Page.enable");
  await page.send("Runtime.enable");
  await page.send("Emulation.setDeviceMetricsOverride", {
    width: 1440, height: 900, deviceScaleFactor: 1, mobile: false,
  });
  return page;
}

async function apiPost(endpoint, body = {}) {
  const res = await fetch(`${BASE}${endpoint}`, {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-Panel-Token": TOKEN },
    body: JSON.stringify(body),
  });
  return { status: res.status, json: await res.json() };
}

const failures = [];
function check(name, cond, detail = "") {
  if (!cond) failures.push(`${name}: ${detail}`);
  console.log(`  ${cond ? "PASS" : "FAIL"} [Chromium E2E] ${name}${cond ? "" : ` <-- ${detail}`}`);
}

async function runStage7Suite(page) {
  await page.send("Page.navigate", { url: `${BASE}/` });
  await page.waitFor(`(() => {
    const p = document.getElementById("stageSevenPayloadPill");
    return p && p.dataset.state === "verified";
  })()`, 8000, "Stage 7 verified initial render");

  // 1. Trigger unverified raw 0x45 payload lockout and verify UI banner + disabled impedance & torque freedrive
  await apiPost("/api/stage7/sim/event", { event: "raw_payload", mass_kg: 0.42, com_mm: [0, 0, 45] });
  await page.waitFor(`(() => document.getElementById("stageSevenPayloadPill").dataset.state === "unverified")()`, 5000, "unverified pill");
  const lockState = await page.eval(`(() => ({
    pill: document.getElementById("stageSevenPayloadPillText").textContent,
    bannerHidden: document.getElementById("stageSevenLockBanner").hidden,
    impDisabled: document.getElementById("stageSevenImpToggle").disabled,
    fdDisabled: document.getElementById("freedriveKey").disabled,
    fdSub: document.getElementById("freedriveSub").textContent,
    source: document.getElementById("stageSevenSource").textContent,
  }))()`);
  check("raw 0x45 lockout shows UNVERIFIED pill, fail-closed banner, and disables impedance & freedrive",
    lockState.pill.includes("UNVERIFIED") && !lockState.bannerHidden
    && lockState.impDisabled && lockState.fdDisabled
    && lockState.fdSub.toLowerCase().includes("unverified") && lockState.source === "unverified-0x45",
    JSON.stringify(lockState));

  // 2. Run 8-pose Auto Payload ID sweep from UI (safety checkbox required!)
  const startDisabledBeforeCheck = await page.eval(`document.getElementById("stageSevenIdStart").disabled`);
  check("Start Payload ID is disabled until safety checklist is confirmed", startDisabledBeforeCheck === true);
  await page.setValue("#stageSevenToolSelect", "v5_utility_hook");
  await page.setChecked("#stageSevenSafetyCheck", true);
  await page.waitFor(`!document.getElementById("stageSevenIdStart").disabled`, 3000, "Start Payload ID enabled");
  await page.click("#stageSevenIdStart");
  await page.waitFor(`(() => {
    return document.getElementById("stageSevenPayloadPill").dataset.state === "verified"
      && !document.getElementById("stageSevenIdResult").hidden;
  })()`, 8000, "8-pose Payload ID completion");
  const id8 = await page.eval(`(() => ({
    mass: document.getElementById("stageSevenMass").textContent,
    source: document.getElementById("stageSevenSource").textContent,
    idMass: document.getElementById("stageSevenIdMass").textContent,
    cond: document.getElementById("stageSevenIdCond").textContent,
    rms: document.getElementById("stageSevenIdRms").textContent,
    bannerHidden: document.getElementById("stageSevenLockBanner").hidden,
    impDisabled: document.getElementById("stageSevenImpToggle").disabled,
  }))()`);
  check("8-pose Auto Payload ID verifies profile, populates diagnostics, and unlocks impedance",
    id8.mass.includes("0.205") && id8.source === "auto-id-8pose"
    && id8.idMass.includes("±") && id8.bannerHidden && !id8.impDisabled,
    JSON.stringify(id8));

  // Also test 6-pose fast sweep toggle
  await page.click('#stageSevenIdMode button[data-value="6pose"]');
  await page.setValue("#stageSevenToolSelect", "v5_pen_holder");
  await page.click("#stageSevenIdStart");
  await page.waitFor(`document.getElementById("stageSevenSource").textContent === "auto-id-6pose"`, 8000, "6-pose Payload ID completion");
  const id6Mass = await page.eval(`document.getElementById("stageSevenMass").textContent`);
  check("6-pose fast Payload ID updates source to auto-id-6pose and identifies v5 Pen Holder (0.210 kg)",
    id6Mass.includes("0.210"), id6Mass);

  // 3. Switch all 3 compliance presets and verify K / D / F_ff / F_max / max_dev readouts
  await page.click("#stageSevenPresetPen");
  const penSpec = await page.eval(`document.getElementById("stageSevenSpecLine").textContent`);
  check("Leaf-Spring Pen preset displays exact K/D/F_ff/F_max/Max Dev readouts",
    penSpec.includes("[900, 900, 250]") && penSpec.includes("[180, 180, 65]")
    && penSpec.includes("0.5 N") && penSpec.includes("4.5 N") && penSpec.includes("15 mm / 8°"),
    penSpec);

  await page.click("#stageSevenPresetChess");
  const chessSpec = await page.eval(`document.getElementById("stageSevenSpecLine").textContent`);
  check("Chess Placement preset displays exact K/D/F_ff/F_max/Max Dev readouts",
    chessSpec.includes("[700, 700, 200]") && chessSpec.includes("[150, 150, 50]")
    && chessSpec.includes("0.0 N") && chessSpec.includes("6.0 N") && chessSpec.includes("15 mm / 8°"),
    chessSpec);

  await page.click("#stageSevenPresetPeg");
  const pegSpec = await page.eval(`document.getElementById("stageSevenSpecLine").textContent`);
  check("Peg-in-Hole preset displays exact K/D/F_ff/F_max/Max Dev readouts",
    pegSpec.includes("[120, 120, 400]") && pegSpec.includes("[45, 45, 115]")
    && pegSpec.includes("6.0 N") && pegSpec.includes("15.0 N") && pegSpec.includes("20 mm / 12°"),
    pegSpec);

  // 4. Enter impedance, live update F_ff / K_z, verify tank gauge & deviation bars, trip slip guard, then STOP 0x25=4
  await page.click("#stageSevenImpToggle");
  await page.waitFor(`document.getElementById("stageSevenImpToggle").classList.contains("active")`, 5000, "impedance active");
  const stateWord = await page.eval(`document.getElementById("stateName").textContent`);
  check("entering Cartesian impedance lights bridge state IMPEDANCE and toggles button to Exit Impedance",
    stateWord === "IMPEDANCE", stateWord);

  await page.setValue("#stageSevenTuneFff", "-8.5");
  await page.setValue("#stageSevenTuneKz", "480");
  await page.click("#stageSevenTuneApply");
  await page.waitFor(`document.getElementById("stageSevenSpecLine").textContent.includes("480")`, 4000, "live Kz update");
  const liveSpec = await page.eval(`document.getElementById("stageSevenSpecLine").textContent`);
  check("live target update changes F_ff Z (-8.5 N) and K_z (480 N/m) while impedance active",
    liveSpec.includes("8.5 N") && liveSpec.includes("480"), liveSpec);

  // Inject simulated contact & soft-zone tank drain -> verify amber tank zone + alpha scaling + deviation bars
  await apiPost("/api/stage7/sim/event", { event: "contact", force_n: [0, 0, -7.2], dev_lin_mm: 11.4, dev_rot_deg: 4.8 });
  await apiPost("/api/stage7/sim/event", { event: "drain_tank", energy_j: 0.13 });
  await page.waitFor(`document.getElementById("stageSevenTankCard").dataset.zone === "soft"`, 4000, "soft tank zone");
  const meters = await page.eval(`(() => ({
    zone: document.getElementById("stageSevenTankCard").dataset.zone,
    tank: document.getElementById("stageSevenTankValue").textContent,
    alpha: document.getElementById("stageSevenAlphaPct").textContent,
    devLin: document.getElementById("stageSevenDevLinValue").textContent,
    devRot: document.getElementById("stageSevenDevRotValue").textContent,
  }))()`);
  check("virtual energy tank enters amber soft zone with scaled alpha_tank and live deviation bars",
    meters.zone === "soft" && meters.tank.includes("0.13") && !meters.alpha.startsWith("100")
    && meters.devLin.includes("11.4") && meters.devRot.includes("4.8"),
    JSON.stringify(meters));

  // Trip slip guard -> clean exit to armed-hold with exit reason displayed
  await apiPost("/api/stage7/sim/event", { event: "trip_slip" });
  await page.waitFor(`document.getElementById("stageSevenExitReason").textContent === "impedance_contact_loss_slip"`, 4000, "slip guard exit");
  const afterSlip = await page.eval(`(() => ({
    active: document.getElementById("stageSevenImpToggle").classList.contains("active"),
    reason: document.getElementById("stageSevenExitReason").textContent,
    tone: document.getElementById("stageSevenExitReason").dataset.tone,
    state: document.getElementById("stateName").textContent,
  }))()`);
  check("slip guard exits cleanly to READY armed-hold and displays impedance_contact_loss_slip badge",
    !afterSlip.active && afterSlip.reason === "impedance_contact_loss_slip"
    && afterSlip.tone === "bad" && afterSlip.state === "READY",
    JSON.stringify(afterSlip));

  // Re-enter impedance and verify Instant STOP (0x25=4) exits cleanly
  await page.click("#stageSevenImpToggle");
  await page.waitFor(`document.getElementById("stageSevenImpToggle").classList.contains("active")`, 5000, "re-enter impedance");
  await page.click("#stopKey");
  await page.waitFor(`!document.getElementById("stageSevenImpToggle").classList.contains("active")`, 5000, "STOP exits impedance");
  const afterStopReason = await page.eval(`document.getElementById("stageSevenExitReason").textContent`);
  check("bridge STOP (0x25=4) exits active impedance cleanly with exit reason recorded",
    afterStopReason === "impedance_operator_stop", afterStopReason);

  // Verify zero console errors or page exceptions
  check("zero browser console errors or uncaught page exceptions",
    page.consoleErrors.length === 0 && page.pageErrors.length === 0,
    JSON.stringify({ consoleErrors: page.consoleErrors, pageErrors: page.pageErrors }));
}

async function runPreStage7Suite(page) {
  await page.send("Page.navigate", { url: `${BASE}/` });
  await page.waitFor(`(() => {
    const el = document.getElementById("linkText");
    return Boolean(el && el.textContent && el.textContent.startsWith("Live"));
  })()`, 8000, "live pre-Stage-7 render");
  const state = await page.eval(`(() => ({
    pillState: document.getElementById("stageSevenPayloadPill").dataset.state,
    pillText: document.getElementById("stageSevenPayloadPillText").textContent,
    unavailHidden: document.getElementById("stageSevenUnavailable").hidden,
    lockHidden: document.getElementById("stageSevenLockBanner").hidden,
    impDisabled: document.getElementById("stageSevenImpToggle").disabled,
    idDisabled: document.getElementById("stageSevenIdStart").disabled,
    fdDisabled: document.getElementById("freedriveKey").disabled,
  }))()`);
  check("pre-Stage-7 controller shows UNAVAILABLE notice, disables Stage 7 actions, keeps Freedrive working, zero errors",
    state.pillState === "unavailable" && state.pillText.includes("PRE-STAGE-7")
    && !state.unavailHidden && state.lockHidden
    && state.impDisabled && state.idDisabled && !state.fdDisabled
    && page.consoleErrors.length === 0 && page.pageErrors.length === 0,
    JSON.stringify({ state, consoleErrors: page.consoleErrors, pageErrors: page.pageErrors }));
}

const page = await launchBrowser();
try {
  if (MODE === "prestage7") await runPreStage7Suite(page);
  else await runStage7Suite(page);
} finally {
  await page.close();
}

console.log(`\nChromium E2E (${MODE}): ${failures.length} failure(s).`);
process.exit(failures.length ? 1 : 0);
