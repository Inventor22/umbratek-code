// Live Chromium end-to-end tests for Phase 8A:
// Continuous Freedrive Path Recording, 3D Path Ribbon Preview, follow_path + Stage 7 compliant
// Program Editor (inside a Retry block), Dry Run, Live Run, and mid-step STOP.
//
// Usage:
//   node tests/phase8a_e2e.mjs <base-url> <panel-token> <sim-host> <sim-control-port> [screenshot-dir]
//
// Uses Chromium's native DevTools Protocol over Node 22's built-in WebSocket (zero npm deps).
import { spawn } from "node:child_process";
import fs from "node:fs";
import net from "node:net";
import os from "node:os";
import path from "node:path";

const BASE = process.argv[2];
const TOKEN = process.argv[3] || "";
const SIM_HOST = process.argv[4] || "127.0.0.1";
const SIM_CTRL_PORT = Number(process.argv[5] || "30099");
const SHOT_DIR = process.argv[6] || process.env.PHASE8A_SCREENSHOT_DIR || "";

if (!BASE) {
  console.error("Usage: node tests/phase8a_e2e.mjs <base-url> <panel-token> <sim-host> <sim-ctrl-port> [shot-dir]");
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

function simControl(cmdObj) {
  return new Promise((resolve, reject) => {
    const sock = net.createConnection({ host: SIM_HOST, port: SIM_CTRL_PORT }, () => {
      sock.write(`${JSON.stringify(cmdObj)}\n`);
    });
    let buf = "";
    sock.setTimeout(4000, () => {
      sock.destroy();
      reject(new Error("sim control timeout"));
    });
    sock.on("data", (chunk) => {
      buf += chunk.toString("utf-8");
      if (buf.includes("\n")) {
        sock.end();
        try {
          resolve(JSON.parse(buf.split("\n")[0]));
        } catch (e) {
          reject(e);
        }
      }
    });
    sock.on("error", reject);
  });
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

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

  async waitFor(fnExpr, timeoutMs = 15000, label = "condition") {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const ok = await this.eval(fnExpr);
      if (ok) return ok;
      await sleep(80);
    }
    throw new Error(`Timed out waiting for ${label}`);
  }

  async click(selector) {
    const rect = await this.eval(`(async () => {
      const el = document.querySelector(${JSON.stringify(selector)});
      if (!el) return { err: "missing" };
      if (el.disabled) return { err: "disabled" };
      el.scrollIntoView({block: "center", behavior: "instant"});
      await new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r)));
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

  async screenshot(outPath) {
    fs.mkdirSync(path.dirname(outPath), { recursive: true });
    const res = await this.send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(outPath, Buffer.from(res.data, "base64"));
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
  const userDir = fs.mkdtempSync(path.join(os.tmpdir(), "phase8a-cdp-"));
  const proc = spawn(exe, [
    "--headless=new",
    "--enable-webgl",
    "--use-gl=angle",
    "--use-angle=swiftshader",
    "--enable-unsafe-swiftshader",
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
  console.log(`  ${cond ? "PASS" : "FAIL"} [Phase 8A Chromium E2E] ${name}${cond ? "" : ` <-- ${detail}`}`);
}

const page = await launchBrowser();
try {
  await page.send("Page.navigate", { url: `${BASE}/` });
  await page.waitFor(`(() => {
    const s = window.jogPanel && window.jogPanel.status();
    return Boolean(s && s.live && s.enabled && s.stage7 && s.stage7.payload && s.stage7.payload.verified);
  })()`, 10000, "live Stage 7 panel ready");

  // Wait briefly if 3D Three.js view is enabled so meshes load cleanly before screenshots.
  const hasThree = await page.eval(`Boolean(window.jogPanel && window.jogPanel.config && window.jogPanel.config.three)`);
  if (hasThree) {
    await page.waitFor(`Boolean(window.jogPanel && window.jogPanel.view())`, 12000, "Three.js 3D view init");
    await sleep(450);
  }

  // 1. Enter freedrive, click Record Path, guide simulated arm along a smooth 3-segment arc
  const fdRes = await apiPost("/api/freedrive", { on: true, sensitivity: 100 });
  check("entered simulator freedrive for continuous path recording", fdRes.json.ok === true, JSON.stringify(fdRes.json));
  await page.waitFor(`!document.getElementById("pathRecToggle").disabled`, 5000, "Record Path enabled in freedrive");

  await page.click("#pathRecToggle");
  await page.waitFor(`document.getElementById("pathRecPill").dataset.state === "recording"`, 4000, "recording active");

  // Drive smooth hand-guided sweep via utra_sim control port (well clear of cart/links at workbench height)
  const r1 = await simControl({ cmd: "hand", joints: [-16, -24, 58, -6, 86, 8], seconds: 0.35 });
  await sleep(400);
  const r2 = await simControl({ cmd: "hand", joints: [4, -18, 52, -12, 92, -6], seconds: 0.35 });
  await sleep(400);
  const r3 = await simControl({ cmd: "hand", joints: [22, -26, 62, -6, 84, 12], seconds: 0.35 });
  await sleep(450);
  check("guided arm along 3-leg curved sweep in simulator freedrive",
    Boolean(r1.ok && r2.ok && r3.ok), JSON.stringify([r1, r2, r3]));

  const livePill = await page.eval(`document.getElementById("pathRecPillText").textContent`);
  check("live recording pill reports sample count, elapsed time, and TCP distance",
    livePill.startsWith("REC ·") && livePill.includes("samples") && livePill.includes("mm"), livePill);

  // 2. Stop Recording, check draft metrics, adjust simplify tolerance, save path
  await page.click("#pathRecToggle");
  await page.waitFor(`!document.getElementById("pathDraftBar").hidden`, 10000, "conditioned path draft bar");
  const draftBefore = await page.eval(`document.getElementById("pathDraftText").textContent`);
  check("Stop Recording conditions path and displays sample->knot and TCP arc metrics",
    draftBefore.includes("samples →") && draftBefore.includes("knots") && draftBefore.includes("mm TCP"),
    draftBefore);

  await page.setValue("#pathTolMm", "2.0");
  await sleep(400);
  await page.setValue("#pathName", "yoke_sweep");
  await page.click("#pathSaveKey");
  await page.waitFor(`document.getElementById("savedPaths").textContent.includes("yoke_sweep")`, 10000, "saved path in list");

  // 3. Verify 3D preview toggle works cleanly (already auto-previewed on save; toggle off then back on)
  const prevBtnSel = '#savedPaths button[aria-label="Preview path yoke_sweep in 3D view"]';
  const isPrevOn1 = await page.eval(`document.querySelector(${JSON.stringify(prevBtnSel)}).classList.contains("preview-on")`);
  check("saved path appears in Saved Paths list with active 3D path ribbon preview", isPrevOn1 === true);
  if (!isPrevOn1) {
    await page.click(prevBtnSel);
    await sleep(200);
  }

  // Capture Screenshot 1: 3D Path Ribbon Preview + Teach Continuous Path Controls (1440x900)
  if (SHOT_DIR) {
    await page.eval(`(() => {
      const sec = document.querySelector("section.teach");
      if (sec) sec.scrollIntoView({block: "start"});
      const el = document.getElementById("teachPathsHeading");
      if (el) el.scrollIntoView({block: "center"});
    })()`);
    await sleep(500);
    await page.screenshot(path.join(SHOT_DIR, "phase8a-path-preview-3d.png"));
    console.log(`  CAPTURED ${path.join(SHOT_DIR, "phase8a-path-preview-3d.png")}`);
  }

  // Leave freedrive cleanly before building & running the program
  await page.click("#freedriveKey");
  await page.waitFor(`(() => {
    const s = window.jogPanel && window.jogPanel.status();
    return Boolean(s && !s.freedrive && s.enabled && [0, 2].includes(s.state));
  })()`, 6000, "freedrive exited cleanly to armed-hold");

  // 4. Create program combining follow_path + Retry { Stage 7 compliant(Peg-in-Hole) }
  await page.setValue("#programName", "peg_assembly");
  await page.click("#programCreate");
  await page.waitFor(`document.getElementById("programSelect").value === "peg_assembly"`, 4000, "program created");

  // Add follow_path via quick button
  await page.click("#quickFollowPath");
  await page.setValue("#stepPath", "yoke_sweep");
  await page.setValue("#stepPathTcp", "180");
  await page.click("#stepAdd");
  await page.waitFor(`document.querySelectorAll("#steps .badge-path").length === 1`, 4000, "follow_path added");

  // Add Retry block (3 tries) — automatically selects inside the Retry block!
  await page.setValue("#stepType", "retry");
  await page.setValue("#stepTries", "3");
  await page.click("#stepAdd");
  await page.waitFor(`document.getElementById("steps").textContent.includes("Retry: up to 3 tries")`, 4000, "Retry added");

  // Add Stage 7 compliant (Peg-in-Hole) inside the Retry block via quick button!
  await page.click("#quickCompliant");
  await page.click('#stepCompPreset button[data-value="peg_in_hole"]');
  await page.setValue("#stepCompDz", "-8");
  await page.setValue("#stepCompFffZ", "-6.0");
  await page.setValue("#stepCompKz", "400");
  await page.setValue("#stepCompTime", "2.0");
  await page.setValue("#stepCompCond", "contact_settle");
  await page.click('#stepCompGuard button[data-value="fail"]');
  await page.click("#stepAdd");
  await page.waitFor(`document.querySelectorAll("#steps .badge-compliant").length === 1`, 4000, "compliant added inside Retry");

  const badges = await page.eval(`(() => {
    const pathBadge = document.querySelector("#steps .badge-path");
    const compBadge = document.querySelector("#steps .badge-compliant");
    const compRow = compBadge ? compBadge.closest("li.row") : null;
    return {
      pathText: pathBadge ? pathBadge.textContent : "",
      compText: compBadge ? compBadge.textContent : "",
      compDepth: compRow ? compRow.dataset.depth : "",
    };
  })()`);
  check("Program list renders crisp PATH and COMPLIANT badges with compliant nested inside Retry",
    badges.pathText.startsWith("PATH ·") && badges.pathText.includes("knots") && badges.pathText.includes("mm")
    && badges.compText.includes("COMPLIANT · Peg-in-Hole") && badges.compText.includes("6 N Z")
    && badges.compDepth === "1",
    JSON.stringify(badges));

  // 5. Run Dry Run via UI
  await page.click("#runDry");
  await page.waitFor(`document.getElementById("runWord").textContent === "PLANNED"`, 8000, "Dry run PLANNED");
  const drySentence = await page.eval(`document.getElementById("runSentence").textContent`);
  check("Dry run plans follow_path + compliant program cleanly without moving",
    drySentence.includes("peg_assembly") && drySentence.includes("Nothing moved"), drySentence);

  // Capture Screenshot 2: Program combining follow_path + Retry { compliant(Peg-in-Hole) } + PLANNED run window
  if (SHOT_DIR) {
    await page.eval(`(() => {
      const sec = document.querySelector("section.program");
      if (sec) sec.scrollIntoView({block: "start"});
    })()`);
    await sleep(500);
    await page.screenshot(path.join(SHOT_DIR, "phase8a-compliant-program.png"));
    console.log(`  CAPTURED ${path.join(SHOT_DIR, "phase8a-compliant-program.png")}`);
  }

  // 6. Run live program to completion!
  await page.click("#runStart");
  await page.waitFor(`document.getElementById("runWord").textContent === "DONE"`, 45000, "Live run DONE");
  const runSummary = await page.eval(`({
    word: document.getElementById("runWord").textContent,
    sentence: document.getElementById("runSentence").textContent,
    impActive: Boolean(window.jogPanel.status().stage7.impedance.active),
  })`);
  check("Live Run executes follow_path and Stage 7 compliant step cleanly to DONE with impedance exited",
    runSummary.word === "DONE" && !runSummary.impActive, JSON.stringify(runSummary));

  // 7. Test Instant STOP mid-compliant-step!
  await page.setValue("#programName", "stop_mid_compliant");
  await page.click("#programCreate");
  await page.waitFor(`document.getElementById("programSelect").value === "stop_mid_compliant"`, 4000, "stop program created");
  await page.click("#quickCompliant");
  await page.setValue("#stepCompDz", "0");
  await page.setValue("#stepCompTime", "8.0");
  await page.setValue("#stepCompCond", "duration");
  await page.click("#stepAdd");
  await page.waitFor(`document.querySelectorAll("#steps .badge-compliant").length === 1`, 4000, "duration compliant added");
  await page.click("#runStart");
  await page.waitFor(`Boolean(window.jogPanel.status().stage7.impedance.active)`, 5000, "impedance active mid-step");
  await page.click("#stopKey");
  await page.waitFor(`(() => {
    const s = window.jogPanel.status();
    return document.getElementById("runWord").textContent === "STOPPED" && !s.stage7.impedance.active;
  })()`, 6000, "STOP exits compliant step cleanly");
  check("STOP mid-compliant-step stops the run and guarantees clean exit from Stage 7 impedance", true);

  // 8. Zero browser console errors or uncaught page exceptions
  check("zero browser console errors or uncaught page exceptions",
    page.consoleErrors.length === 0 && page.pageErrors.length === 0,
    JSON.stringify({ consoleErrors: page.consoleErrors, pageErrors: page.pageErrors }));
} finally {
  await page.close();
}

console.log(`\nPhase 8A Chromium E2E: ${failures.length} failure(s).`);
process.exit(failures.length ? 1 : 0);
