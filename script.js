// Viewer for arrayScanner.ino
//   SCAN <dist mm> <angle in tenths of a degree, -999 = unknown> <echo us> <spread in tenths of a degree> <s0,s1,...>
//   MSG <text>        status line
//   # ...             debug, ignored ("# set <name> <value>" is the sketch confirming a setting)
// The angle is recomputed here from the per-angle scores (same method as the sketch), so the
// "minimum hits" slider and the "best guess" button work instantly on the last scan.
const baud = 115200;
const PITCH_MM = 10;            // same values as in the sketch
const WAVELENGTH_MM = 8.6;

// light fan (default): found objects are drawn dark. Dark fan: classic sonar look, white marks.
const THEMES = {
	light: { bg: "#f7f8fc", grid: "#d3d8e6", label: "#7b849b", mark: "#111827", unc: "#cfd6f0", ticks: "#3a66c8", dim: "#b4bcd4" },
	dark:  { bg: "#000010", grid: "#232b48", label: "#6a7391", mark: "#ffffff", unc: "#2a3560", ticks: "#3a66c8", dim: "#3a4468" }
};
let theme = THEMES.light;

// ---------------------------------------------------------------- settings
// where: "arduino" = sent to the sketch, "page" = only used here, "both" = used here and sent
const PARAMS = [
	{ key: "passes",   label: "Passes",                  min: 1,     max: 6,    step: 1,  def: 2,  where: "arduino",
	  help: "Whole scans added up. More = surer, slower." },
	{ key: "levels",   label: "Burst levels",            min: 2,     max: 6,    step: 1,  def: 4,  where: "arduino",
	  help: "Burst lengths tried per angle. More = sharper peak." },
	{ key: "maxburst", label: "Longest burst (periods)", min: 8,     max: 48,   step: 1,  def: 48, where: "arduino",
	  help: "40 kHz periods. Longer helps far objects (it is limited automatically for near ones)." },
	{ key: "aim",      label: "Aim point (%)",           min: 20,    max: 70,   step: 1,  def: 40, where: "arduino",
	  help: "Where in the module's echo time the array's echo should arrive." },
	{ key: "hitmin",   label: "Hit window start (%)",    min: 2,     max: 40,   step: 1,  def: 10, where: "arduino",
	  help: "Echo ending earlier than this is not counted as a hit." },
	{ key: "hitmax",   label: "Hit window end (%)",      min: 50,    max: 95,   step: 1,  def: 80, where: "arduino",
	  help: "Echo ending later than this is the module's own echo, not a hit." },
	{ key: "offset",   label: "Timing offset (µs)",      min: -1500, max: 1500, step: 50, def: 0,  where: "arduino",
	  help: "Shifts the array's timing to compensate for the module." },
	{ key: "group",    label: "Minimum hits",            min: 1,     max: 30,   step: 1,  def: 3,  where: "both",
	  help: "The best 3 neighbouring angles must add up to this before the angle is called sure." }
];
const WHERE_TEXT = { arduino: "Arduino", page: "Page", both: "Arduino + Page" };

let settings = {};
for(const p of PARAMS) settings[p.key] = p.def;
try
{
	const saved = JSON.parse(localStorage.getItem("scannerSettings") || "{}");
	for(const p of PARAMS)
		if(typeof saved[p.key] === "number") settings[p.key] = Math.min(p.max, Math.max(p.min, saved[p.key]));
}
catch(e) { /* no storage available: defaults are used */ }

function saveSettings()
{
	try { localStorage.setItem("scannerSettings", JSON.stringify(settings)); } catch(e) { /* ignore */ }
}

// ---------------------------------------------------------------- state
const canvas = document.getElementById("scan");
const ctx = canvas.getContext("2d");
const W = canvas.width, H = canvas.height;
const CX = W / 2, CY = H - 30, R = H - 110;      // apex and radius of the fan in pixels

let port = null;
let flip = false;               // false: first steering step (last channel side) on the left
let mode = "both";              // "both" | "angle" | "dist"
let guessOn = false;            // show the most likely angle even when it is unsure
let last = null;                // last scan, to redraw after a change
let demoTimer = null;

// ---------------------------------------------------------------- geometry
// Steering angle (radians) of step j out of n, same math as the sketch (j may be fractional).
function stepAngle(j, n)
{
	let s = ((n / 2 - 1 - j) / n) * WAVELENGTH_MM / PITCH_MM;
	s = Math.max(-1, Math.min(1, s));
	return Math.asin(s);
}

// Canvas arc angle for a steering angle theta (radians).
function arcAngle(theta)
{
	const s = flip ? 1 : -1;
	return Math.atan2(-Math.cos(theta), s * Math.sin(theta));
}

// Ring sector between radii r1 and r2 and steering angles t1 and t2, filled or as a dashed outline.
function sector(r1, r2, t1, t2, outline)
{
	const a = arcAngle(t1), b = arcAngle(t2);
	const lo = Math.min(a, b), hi = Math.max(a, b);
	ctx.beginPath();
	ctx.arc(CX, CY, r2, lo, hi);
	ctx.arc(CX, CY, Math.max(r1, 0), hi, lo, true);
	ctx.closePath();
	if(outline)
	{
		ctx.strokeStyle = theme.mark;
		ctx.lineWidth = 2;
		ctx.setLineDash([5, 4]);
		ctx.stroke();
		ctx.setLineDash([]);
	}
	else ctx.fill();
}

// ---------------------------------------------------------------- angle estimate
// Same method as estimateAngle() in the sketch: best group of 3 neighbouring steps,
// centre of gravity of the scores (squared) within 3 steps of it, and their spread.
// Returns null when there is no hit at all (nothing to guess from).
function estimateAngle(scores, minGroup)
{
	const n = scores.length;
	let bestSum = 0, bestC = -1;
	for(let c = 0; c < n; c++)
	{
		const sum = scores[c] + (c > 0 ? scores[c - 1] : 0) + (c < n - 1 ? scores[c + 1] : 0);
		if(sum > bestSum) { bestSum = sum; bestC = c; }
	}
	if(bestC < 0) return null;
	let num = 0, den = 0;
	for(let c = bestC - 3; c <= bestC + 3; c++)
	{
		if(c < 0 || c >= n) continue;
		const w = scores[c] * scores[c];
		num += w * stepAngle(c, n) * 180 / Math.PI;
		den += w;
	}
	if(den <= 0) return null;
	const angle = num / den;
	let v = 0;
	for(let c = bestC - 3; c <= bestC + 3; c++)
	{
		if(c < 0 || c >= n) continue;
		const d = stepAngle(c, n) * 180 / Math.PI - angle;
		v += scores[c] * scores[c] * d * d;
	}
	return { angle, spread: Math.sqrt(v / den), bestSum, sure: bestSum >= minGroup };
}

// ---------------------------------------------------------------- drawing
function rangeFor(distMm)
{
	return Math.max(600, Math.ceil(distMm * 1.3 / 100) * 100);
}

function drawBackground(rangeMm, n)
{
	ctx.fillStyle = theme.bg;
	ctx.fillRect(0, 0, W, H);

	const lim = Math.abs(stepAngle(-0.5, n)) + 0.04;     // edge of the fan
	const aL = arcAngle(-lim), aR = arcAngle(lim);
	const lo = Math.min(aL, aR), hi = Math.max(aL, aR);

	ctx.strokeStyle = theme.grid;
	ctx.fillStyle = theme.label;
	ctx.lineWidth = 1;
	ctx.font = "12px Arial, Helvetica, sans-serif";

	if(mode !== "angle")                                  // range arcs only when distance is shown
	{
		const step = rangeMm > 1000 ? 200 : (rangeMm > 400 ? 100 : 50);
		for(let mm = step; mm <= rangeMm; mm += step)
		{
			const r = R * mm / rangeMm;
			ctx.beginPath();
			ctx.arc(CX, CY, r, lo, hi);
			ctx.stroke();
			ctx.fillText(mm + " mm", CX + 6, CY - r + 14);
		}
	}
	else                                                  // angle only: just the outline of the fan
	{
		ctx.beginPath();
		ctx.arc(CX, CY, R, lo, hi);
		ctx.stroke();
	}
	if(mode !== "dist")                                   // angle rays only when angle is shown
	{
		for(let d = -20; d <= 20; d += 10)
		{
			const t = d * Math.PI / 180, a = arcAngle(t);
			ctx.beginPath();
			ctx.moveTo(CX, CY);
			ctx.lineTo(CX + R * Math.cos(a), CY + R * Math.sin(a));
			ctx.stroke();
			ctx.fillText(d + "°", CX + (R + 52) * Math.cos(a) - 10, CY + (R + 52) * Math.sin(a) + 4);
		}
	}
}

function setReadout(t) { document.getElementById("readout").textContent = t; }

function fmtAngle(est)
{
	return (est.angle >= 0 ? "+" : "") + est.angle.toFixed(1) + "° (±" + est.spread.toFixed(1) + "°)";
}

function drawScan(scan)
{
	last = scan;
	const n = scan.scores.length;
	const rangeMm = rangeFor(scan.dist);
	drawBackground(rangeMm, n);

	const r = R * scan.dist / rangeMm;
	const dr = R * 12 / rangeMm;                          // +-12 mm radially
	const halfStep = Math.abs(stepAngle(0, n) - stepAngle(n - 1, n)) / (n - 1) / 2;

	// beam strength per steering angle: small ticks outside the arc (angle information)
	if(mode !== "dist")
	{
		const top = Math.max(1, ...scan.scores);
		ctx.strokeStyle = theme.ticks;
		ctx.lineWidth = 3;
		for(let j = 0; j < n; j++)
		{
			if(!scan.scores[j]) continue;
			const a = arcAngle(stepAngle(j, n));
			const r0 = R + 8, r1 = R + 8 + 32 * scan.scores[j] / top;
			ctx.beginPath();
			ctx.moveTo(CX + r0 * Math.cos(a), CY + r0 * Math.sin(a));
			ctx.lineTo(CX + r1 * Math.cos(a), CY + r1 * Math.sin(a));
			ctx.stroke();
		}
	}

	// ----- distance only: arc across the fan at the found distance
	if(mode === "dist")
	{
		const lim = Math.abs(stepAngle(-0.5, n));
		ctx.fillStyle = theme.mark;
		sector(r - dr, r + dr, -lim, lim);
		setReadout("Distance: " + scan.dist + " mm");
		return;
	}

	// ----- the angle: sure, an unsure best guess (if asked for), or unknown
	const est = estimateAngle(scan.scores, settings.group);
	const known = est && (est.sure || guessOn);

	if(!known)
	{
		if(mode === "both")                               // distance known: faint arc only, no mark
		{
			const lim = Math.abs(stepAngle(-0.5, n));
			ctx.fillStyle = theme.dim;
			sector(r - 2, r + 2, -lim, lim);
		}
		const why = est ? "angle unsure (hits " + est.bestSum + ", needs " + settings.group + ", try Best guess)"
		                : "no hits at any angle";
		setReadout(mode === "both" ? "Distance " + scan.dist + " mm, " + why
		                           : "Angle: " + why);
		return;
	}

	// pale wedge for the uncertainty of the angle, then the mark (dashed outline if unsure)
	const theta = est.angle * Math.PI / 180;
	const unc = Math.max(est.spread * Math.PI / 180, halfStep);
	const guess = est.sure ? "" : ", unsure guess (hits " + est.bestSum + " of " + settings.group + " needed)";
	if(mode === "angle")
	{
		ctx.fillStyle = theme.unc;
		sector(0, R, theta - unc, theta + unc);
		ctx.fillStyle = theme.mark;
		sector(0, R, theta - halfStep, theta + halfStep, !est.sure);
		setReadout("Angle: " + fmtAngle(est) + guess);
	}
	else
	{
		ctx.fillStyle = theme.unc;
		sector(r - dr, r + dr, theta - unc, theta + unc);
		ctx.fillStyle = theme.mark;
		sector(r - dr, r + dr, theta - halfStep, theta + halfStep, !est.sure);
		setReadout("Object: " + scan.dist + " mm at " + fmtAngle(est) + guess);
	}
}

// ---------------------------------------------------------------- lines from the Arduino
function setStatus(t) { document.getElementById("status").textContent = t; }

function parseScan(line)
{
	const m = /^SCAN\s+(-?\d+)\s+(-?\d+)\s+(\d+)\s+(\d+)\s+([\d,]+)\s*$/.exec(line);
	if(!m) return null;
	return {
		dist: parseInt(m[1], 10),
		angle: parseInt(m[2], 10) === -999 ? null : parseInt(m[2], 10) / 10,   // the sketch's own estimate, not used for drawing
		echoUs: parseInt(m[3], 10),
		spread: parseInt(m[4], 10) / 10,
		scores: m[5].split(",").map(Number)
	};
}

let msgPending = false;         // a MSG line came just before a scan: keep it on screen
let debugSeen = false;          // the sketch prints '#' lines, so it also confirms settings
const acked = {};               // last value of each setting the sketch confirmed

function handleLine(line)
{
	line = line.trim();
	if(!line) return;
	if(line[0] === "#")
	{
		debugSeen = true;
		const ack = /^# set (\w+) (-?\d+)/.exec(line);
		if(ack) acked[ack[1]] = parseInt(ack[2], 10);
		return;
	}
	if(line.indexOf("MSG ") === 0) { setStatus(line.substr(4)); msgPending = true; return; }
	const scan = parseScan(line);
	if(scan)
	{
		drawScan(scan);
		if(msgPending) msgPending = false;
		else setStatus("Receiving scans.");
	}
}

// ---------------------------------------------------------------- serial
function sleep(ms) { return new Promise(resolve => setTimeout(resolve, ms)); }

async function send(text, quiet)
{
	if(!port || !port.writable)
	{
		if(!quiet) setStatus("Connect first.");
		return;
	}
	const writer = port.writable.getWriter();
	await writer.write(new TextEncoder().encode(text + "\n"));
	writer.releaseLock();
}

// Settings are sent one after the other. While the sketch is in the middle of a shot it cannot
// listen, so if it prints confirmations the page waits for one and sends again when it is missing.
const sketchState = {};         // what the sketch is known to have
let sendChain = Promise.resolve();

function queueSetting(key, force)
{
	sendChain = sendChain.then(() => pushSetting(key, force)).catch(() => {});
}

async function pushSetting(key, force)
{
	if(!port) return;
	const value = settings[key];
	if(!force && sketchState[key] === value) return;
	const tries = debugSeen ? 4 : 1;
	for(let attempt = 0; attempt < tries; attempt++)
	{
		delete acked[key];
		await send("set " + key + " " + value, true);
		await sleep(debugSeen ? 500 : 120);
		if(!debugSeen || acked[key] === value) { sketchState[key] = value; return; }
	}
	setStatus("The Arduino did not confirm " + key + ". Try again.");
}

function syncAll()
{
	for(const k in sketchState) delete sketchState[k];
	for(const p of PARAMS) if(p.where !== "page") queueSetting(p.key, true);
	sendChain = sendChain.then(() => send(modeCommand(), true));
}

async function connect()
{
	try
	{
		port = await navigator.serial.requestPort();
		await port.open({ baudRate: baud });
		setStatus("Connected. The Arduino restarts when the port opens, the first scan takes a few seconds.");
		stopDemo();
		setTimeout(syncAll, 2500);                        // send the settings once the sketch has restarted
		const decoder = new TextDecoderStream();
		port.readable.pipeTo(decoder.writable).catch(() => {});
		const reader = decoder.readable.getReader();
		let buf = "";
		while(true)
		{
			const { value, done } = await reader.read();
			if(done) break;
			buf += value;
			const lines = buf.split("\n");
			buf = lines.pop();
			for(const l of lines) handleLine(l);
		}
	}
	catch(e)
	{
		setStatus("Serial error: " + e.message);
		port = null;
	}
}

// ---------------------------------------------------------------- tuning controls
function clampParam(p, v)
{
	if(isNaN(v)) v = p.def;
	return Math.min(p.max, Math.max(p.min, Math.round(v / p.step) * p.step));
}

function setParam(p, v, commit)
{
	v = clampParam(p, v);
	settings[p.key] = v;
	document.getElementById("r_" + p.key).value = v;
	document.getElementById("n_" + p.key).value = v;
	if(p.where !== "arduino" && last) drawScan(last);            // page-side settings act on the last scan at once
	if(commit)
	{
		saveSettings();
		if(p.where !== "page") queueSetting(p.key, false);
	}
}

function buildTuning()
{
	const box = document.getElementById("tuning");
	for(const p of PARAMS)
	{
		const row = document.createElement("div");
		row.className = "trow";
		row.innerHTML =
			'<div class="tlabel"><b>' + p.label + '</b><span><span class="where">' + WHERE_TEXT[p.where] +
			'</span>: ' + p.help + '</span></div>' +
			'<input type="range" id="r_' + p.key + '" min="' + p.min + '" max="' + p.max + '" step="' + p.step + '">' +
			'<input type="number" id="n_' + p.key + '" min="' + p.min + '" max="' + p.max + '" step="' + p.step + '">';
		box.appendChild(row);
		const r = document.getElementById("r_" + p.key), n = document.getElementById("n_" + p.key);
		r.value = n.value = settings[p.key];
		r.oninput = () => setParam(p, parseFloat(r.value), false);
		r.onchange = () => setParam(p, parseFloat(r.value), true);
		n.onchange = () => setParam(p, parseFloat(n.value), true);
	}
}

function resetSettings()
{
	for(const p of PARAMS) setParam(p, p.def, true);
	setStatus("Settings reset to defaults.");
}

// ---------------------------------------------------------------- display options
function modeCommand() { return mode === "angle" ? "ma" : (mode === "dist" ? "md" : "mb"); }

function redraw()
{
	if(last) drawScan(last); else drawBackground(600, 16);
}

function setMode(m)
{
	mode = m;
	document.getElementById("mBoth").className = m === "both" ? "on" : "";
	document.getElementById("mAngle").className = m === "angle" ? "on" : "";
	document.getElementById("mDist").className = m === "dist" ? "on" : "";
	send(modeCommand(), true);      // distance only makes the sketch skip the slow angle scan
	redraw();
}

function setGuess(on)
{
	guessOn = on;
	const b = document.getElementById("btnGuess");
	b.className = on ? "on" : "";
	b.textContent = "Best guess: " + (on ? "on" : "off");
	redraw();
}

function setDarkFan(dark)
{
	theme = dark ? THEMES.dark : THEMES.light;
	document.documentElement.style.setProperty("--mark", theme.mark);
	document.getElementById("swMark").style.background = theme.mark;
	document.getElementById("swMark").style.borderColor = dark ? "#999" : "rgba(0,0,0,.15)";
	redraw();
}

// ---------------------------------------------------------------- demo (no hardware)
function demoLine(t)
{
	const n = 16;
	const dist = Math.round(380 + 60 * Math.sin(t / 5));
	const angle = 12 * Math.sin(t / 8);
	const strength = t % 12 < 8 ? 8.8 : 2.4;                 // now and then a weak scan, to try Best guess
	const scores = [];
	for(let j = 0; j < n; j++)
	{
		const d = stepAngle(j, n) * 180 / Math.PI - angle;
		scores.push(Math.max(0, Math.min(8, Math.round(strength * Math.exp(-d * d / (2 * 5 * 5))))));
	}
	return "SCAN " + dist + " " + Math.round(angle * 10) + " " + Math.round(dist * 5.83) + " 40 " + scores.join(",");
}

function stopDemo()
{
	if(demoTimer) { clearInterval(demoTimer); demoTimer = null; }
	document.getElementById("btnDemo").textContent = "Demo";
}

function toggleDemo()
{
	if(demoTimer) { stopDemo(); return; }
	let t = 0;
	handleLine(demoLine(t));
	demoTimer = setInterval(() => handleLine(demoLine(++t)), 700);
	document.getElementById("btnDemo").textContent = "Stop demo";
	setStatus("Demo: one made-up object, no Arduino needed. Some scans are weak on purpose.");
}

// ---------------------------------------------------------------- buttons
document.getElementById("mBoth").onclick = () => setMode("both");
document.getElementById("mAngle").onclick = () => setMode("angle");
document.getElementById("mDist").onclick = () => setMode("dist");
document.getElementById("btnGuess").onclick = () => setGuess(!guessOn);
document.getElementById("darkFan").onchange = (e) => setDarkFan(e.target.checked);
document.getElementById("btnConnect").onclick = connect;
document.getElementById("btnDemo").onclick = toggleDemo;
document.getElementById("btnFlip").onclick = () => { flip = !flip; redraw(); };
document.getElementById("btnReset").onclick = resetSettings;
document.getElementById("btnCal").onclick = () =>
{
	const mm = Math.round(parseFloat(document.getElementById("calMm").value));
	if(mm >= 100 && mm <= 2000) { send("c" + mm); setStatus("Calibrating on the next scan..."); }
	else setStatus("Enter a distance between 100 and 2000 mm.");
};

buildTuning();
setDarkFan(false);
