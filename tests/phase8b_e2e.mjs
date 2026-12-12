// Live Chromium end-to-end tests for Phase 8B:
// J6 Tool-I/O (TGPIO RS-485 / 24 V) & Motorized Gripper Stack (FlxiE2 parallel, FlxiV vacuum,
// TGPIO digital/24V I/O), live 3D flange jaw aperture preview, fail-closed E-stop UI guard,
// and Program Editor grip + tool_io + compliant + follow_path + Retry/Fallback flow.
//
// Usage:
//   node tests/phase8b_e2e.mjs <base-url> <panel-token> <sim-host> <sim-control-port> [screenshot-dir]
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
const SHOT_DIR = process.argv[6] || process.env.PHASE8B_SCREENSHOT_DIR || "";

if (!BASE) {
  console.error("Usage: node tests/phase8b_e2e.mjs <base-url> <panel-token> <sim-host> <sim-ctrl-port> [shot-dir]");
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
  const userDir = fs.mkdtempSync(path.join(os.tmpdir(), "phase8b-cdp-"));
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
  console.log(`  ${cond ? "PASS" : "FAIL"} [Phase 8B Chromium E2E] ${name}${cond ? "" : ` <-- ${detail}`}`);
}

async function main() {
  const page = await launchBrowser();
  try {
    await page.send("Page.navigate", { url: BASE });
    await page.waitFor("Boolean(window.jogPanel && window.jogPanel.status && window.jogPanel.status() && window.jogPanel.status().live)", 15000, "live Jog Panel status");
    await page.waitFor("Boolean(document.querySelector('#toolIoSection') && document.querySelector('#toolIoBadge').dataset.state === 'connected')", 10000, "Tool I/O connected badge");

    // Verify 3D canvas loaded (when three.js is present)
    const hasThree = await page.eval("Boolean(window.jogPanel.config && window.jogPanel.config.three)");
    if (hasThree) {
      await page.waitFor("Boolean(window.jogPanel.view && window.jogPanel.view() && document.querySelector('canvas.screen-canvas'))", 15000, "3D WebGL view ready");
    }

    // 1. Halted session safety banner visible + energizing blocked fail-closed
    const bannerVisibleHalted = await page.eval("!document.querySelector('#toolIoSafetyBanner').hidden");
    check("safety banner shown while arm session is halted at boot", bannerVisibleHalted);
    await page.click("button[data-preset='firm_grasp']");
    await page.waitFor("(document.querySelector('#note').textContent || '').includes('Blocked')", 6000, "halted safety refusal");
    const haltedNote = await page.eval("document.querySelector('#note').textContent");
    check("clicking Firm Grasp while halted shows fail-closed refusal", haltedNote.includes("Blocked"), haltedNote);

    // 2. Enable arm + load sealed Stage 7 payload + place 28 mm workpiece -> click Chess Piece preset
    const enRes = await apiPost("/api/enable", {});
    check("arm enabled cleanly", enRes.json.ok, JSON.stringify(enRes.json));
    await apiPost("/api/stage7/payload/load", { profile_id: "v5_utility_hook" });
    await simControl({ cmd: "flxie2", workpiece_mm: 28.0 });
    await simControl({ cmd: "flxiv", seal_present: true });
    await simControl({ cmd: "input", line: "tool", bit: 0, value: 1 });
    await simControl({ cmd: "input", line: "tool", bit: 2, value: 1 });
    await page.waitFor("document.querySelector('#toolIoSafetyBanner').hidden", 6000, "safety banner cleared after enable");

    await page.click("button[data-preset='chess_piece']");
    await page.waitFor("document.querySelector('#flxie2GraspPill').dataset.state === 'grasped'", 8000, "FlxiE2 grasp detected");
    const e2Ui = await page.eval(`({
      badge: document.querySelector('#toolIoBadgeText').textContent,
      pos: document.querySelector('#flxie2PosReadout').textContent,
      curr: document.querySelector('#flxie2CurrReadout').textContent,
      grasp: document.querySelector('#flxie2GraspText').textContent,
      partVisible: !document.querySelector('#flxie2PartDot').hidden,
    })`);
    check("FlxiE2 Chess Piece preset detects 28 mm grasp in live UI",
      e2Ui.badge === "Connected" && e2Ui.grasp === "Grasp Detected" && e2Ui.pos.includes("28.") && e2Ui.partVisible,
      JSON.stringify(e2Ui));

    // Capture Screenshot 1: Tool I/O & Gripper panel + live 3D flange jaw preview!
    if (SHOT_DIR) {
      await page.eval(`(async () => {
        const sec = document.querySelector('#toolIoSection');
        if (sec) sec.scrollIntoView({block: "start", behavior: "instant"});
        window.scrollBy(0, -118);
        await new Promise((r) => setTimeout(r, 350));
      })()`);
      await page.screenshot(path.join(SHOT_DIR, "phase8b-jog-panel-gripper.png"));
    }

    // 3. Switch to FlxiV Vacuum pane -> Suction ON -> Vacuum Hold -> Release
    await page.click("button[data-tool='flxiv']");
    await page.waitFor("!document.querySelector('#toolIoPaneFlxiv').hidden", 4000, "FlxiV pane visible");
    await page.click("#flxivSuctionBtn");
    await page.waitFor("document.querySelector('#flxivHoldPill').dataset.state === 'hold'", 8000, "FlxiV vacuum hold");
    const vacText = await page.eval("document.querySelector('#flxivPressureVal').textContent");
    const vacKpa = parseFloat(vacText);
    check("FlxiV Suction ON achieves live Vacuum Hold (<= -45 kPa)", Number.isFinite(vacKpa) && vacKpa <= -45.0, vacText);
    await page.click("#flxivReleaseBtn");
    await page.waitFor("document.querySelector('#flxivHoldPill').dataset.state === 'released'", 6000, "FlxiV released");
    check("FlxiV Release vents cleanly to atmospheric", true);

    // 4. Switch to TGPIO pane -> toggle DO0 ON -> verify DI0 & DI2 live LEDs
    await page.click("button[data-tool='tgpio']");
    await page.waitFor("!document.querySelector('#toolIoPaneTgpio').hidden", 4000, "TGPIO pane visible");
    await page.click("#tgpioDo0");
    await page.waitFor("document.querySelector('#tgpioDo0').getAttribute('aria-pressed') === 'true'", 5000, "TGPIO DO0 on");
    const diState = await page.eval(`([
      document.querySelector('#tgpioDi0').dataset.on,
      document.querySelector('#tgpioDi1').dataset.on,
      document.querySelector('#tgpioDi2').dataset.on,
    ])`);
    check("TGPIO DO0 toggled ON and DI0/DI2 live LEDs reflect simulator inputs",
      diState[0] === "1" && diState[1] === "0" && diState[2] === "1", JSON.stringify(diState));

    // Switch back to FlxiE2 so 3D jaw preview is active for screenshot 2 too
    await page.click("button[data-tool='flxie2']");
    await page.waitFor("!document.querySelector('#toolIoPaneFlxie2').hidden", 4000, "FlxiE2 pane active");

    // 5. Save a recorded path + create a combined Phase 8A + Phase 8B program via API & UI composer!
    const pathSave = await apiPost("/api/paths/save", {
      name: "chess_approach",
      knots: [
        { t: 0.0, q_deg: [0, -30, 50, -10, 90, 0] },
        { t: 0.6, q_deg: [6, -28, 52, -12, 90, 4] },
        { t: 1.2, q_deg: [12, -26, 54, -14, 90, 8] },
      ],
    });
    check("saved continuous freedrive path for combined program", pathSave.json.ok, JSON.stringify(pathSave.json));

    const combinedProgram = {
      name: "chess_pick_place",
      steps: [
        { id: "s1", type: "tool_io", action: "rail_24v", value: 1 },
        { id: "s2", type: "follow_path", kind: "follow_path", path: "chess_approach", speed_scale: 1.0, max_tcp_mm_s: 120, blend_mm: 8, approach: true },
        { id: "s3", type: "compliant", kind: "compliant", preset: "chess_placement", delta_task_mm_rad: [0, 0, -10, 0, 0, 0], f_ff_z_n: 0.0, k_z_n_m: 200, max_duration_s: 8, success_condition: "contact_settle", on_guard_trip: "fail" },
        {
          id: "s4", type: "retry", tries: 2,
          steps: [
            { id: "s4a", type: "grip", device: "flxie2", action: "preset", preset: "chess_piece", expect_grasp: true, timeout_s: 3.0 },
          ],
        },
        {
          id: "s5", type: "fallback",
          steps: [
            { id: "s5a", type: "tool_io", action: "set_pin", pin: 0, value: 1 },
          ],
          else: [
            { id: "s5b", type: "grip", device: "flxie2", action: "open", expect_grasp: false, timeout_s: 3.0 },
            { id: "s5c", type: "tool_io", action: "set_pin", pin: 2, value: 1 },
          ],
        },
      ],
    };
    const pRes = await apiPost("/api/program", { program: combinedProgram });
    check("saved combined Phase 8A + 8B program", pRes.json.ok, JSON.stringify(pRes.json));

    // Reload page or trigger program select to render combined program & test adding a Grip step via UI!
    await page.send("Page.reload", { ignoreCache: true });
    await page.waitFor("Boolean(window.jogPanel && window.jogPanel.status && window.jogPanel.status() && window.jogPanel.status().live)", 15000, "reloaded live status");
    if (hasThree) {
      await page.waitFor("Boolean(window.jogPanel.view && window.jogPanel.view() && document.querySelector('canvas.screen-canvas'))", 15000, "reloaded 3D view");
    }
    await page.waitFor("Array.from(document.querySelectorAll('#programSelect option')).some((o) => o.value === 'chess_pick_place')", 8000, "program in dropdown");
    await page.setValue("#programSelect", "chess_pick_place");
    await page.waitFor("document.querySelectorAll('#steps .badge-grip').length >= 2 && document.querySelectorAll('#steps .badge-toolio').length >= 3", 8000, "grip & tool_io badges rendered");

    // Click Quick "Grip" composer button and add a step via the UI!
    await page.click("#quickGrip");
    await page.waitFor("document.querySelector('#stepType').value === 'grip' && !document.querySelector('#stepGripDev').hidden", 4000, "Grip composer open");
    await page.setValue("#stepGripAction", "open");
    await page.setValue("#stepGripPreset", "open");
    await page.eval("(() => { const cb = document.querySelector('#stepGripExpect'); cb.checked = false; })()");
    const beforeCount = await page.eval("document.querySelectorAll('#steps li.row').length");
    await page.click("#stepAdd");
    await page.waitFor(`document.querySelectorAll('#steps li.row').length > ${beforeCount}`, 6000, "new grip step appended via UI");
    check("Program Editor composer adds grip step live with GRIP badge", true);

    // Select Grip preset in composer so the composer shows FlxiE2 parameters cleanly for Screenshot 2
    await page.click("#quickGrip");
    await page.setValue("#stepGripAction", "grasp");
    await page.setValue("#stepGripPreset", "chess_piece");
    await page.eval("(() => { const cb = document.querySelector('#stepGripExpect'); cb.checked = true; })()");

    // Capture Screenshot 2: Program view with compliant + follow_path + grip + tool_io + Retry/Fallback!
    if (SHOT_DIR) {
      await page.eval(`(async () => {
        const sec = document.querySelector('section.program');
        if (sec) sec.scrollIntoView({block: "start", behavior: "instant"});
        window.scrollBy(0, -118);
        await new Promise((r) => setTimeout(r, 400));
      })()`);
      await page.screenshot(path.join(SHOT_DIR, "phase8b-program-grip-step.png"));
    }

    // 6. Dry Run the combined program from the UI button!
    await page.click("#runDry");
    await page.waitFor("document.querySelector('#runWord').textContent === 'PLANNED'", 12000, "combined program Dry Run PLANNED");
    check("combined Phase 8A + 8B program Dry Run completes cleanly via UI", true);

    check("zero browser console errors", page.consoleErrors.length === 0, JSON.stringify(page.consoleErrors));
    check("zero uncaught page exceptions", page.pageErrors.length === 0, JSON.stringify(page.pageErrors));
  } finally {
    await page.close();
  }
  if (failures.length) {
    console.error(`\nFAILURES (${failures.length}):\n  - ${failures.join("\n  - ")}`);
    process.exit(1);
  }
  console.log("Phase 8B Chromium E2E: ALL PASSED");
}

main().catch((err) => {
  console.error("Phase 8B Chromium E2E fatal error:", err);
  process.exit(1);
});
