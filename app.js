const canvas = document.getElementById("scene");
const ctx = canvas.getContext("2d");

const ui = {
  pauseBtn: document.getElementById("pauseBtn"),
  resetBtn: document.getElementById("resetBtn"),
  leftBtn: document.getElementById("leftBtn"),
  rightBtn: document.getElementById("rightBtn"),
  speedSlider: document.getElementById("speedSlider"),
  curveSlider: document.getElementById("curveSlider"),
  prevScenario: document.getElementById("prevScenario"),
  nextScenario: document.getElementById("nextScenario"),
  scenarioStep: document.getElementById("scenarioStep"),
  scenarioKind: document.getElementById("scenarioKind"),
  scenarioName: document.getElementById("scenarioName"),
  scenarioDescription: document.getElementById("scenarioDescription"),
  scenarioQuestion: document.getElementById("scenarioQuestion"),
  scenarioWatch: document.getElementById("scenarioWatch"),
  scenarioButtons: [...document.querySelectorAll(".scenario-btn")],
  setSpeedValue: document.getElementById("setSpeedValue"),
  decisionList: document.getElementById("decisionList"),
  costBreakdown: document.getElementById("costBreakdown"),
  bestCost: document.getElementById("bestCost"),
  egoSpeed: document.getElementById("egoSpeed"),
  laneError: document.getElementById("laneError"),
  curvature: document.getElementById("curvature"),
  targetLane: document.getElementById("targetLane"),
  mpcCmd: document.getElementById("mpcCmd"),
  modeBadge: document.getElementById("modeBadge"),
  phaseBadge: document.getElementById("phaseBadge")
};

const scenarios = [
  {
    id: "centerLeftCurve",
    kind: "Lane centering",
    name: "Hold center through a bend",
    description: "Ego stays in the middle lane while the road bends left. The planner keeps the target offset at the lane center and the controller rejects lateral error.",
    question: "What lateral offset keeps the vehicle centered as curvature changes?",
    watch: "Cyan lane-center reference and green MPC rollout overlap through the bend.",
    startLane: 1,
    targetLane: 1,
    curve: "left",
    disturbance: 0.55,
    callouts: [
      { relS: 50, d: 0, text: "middle-lane center reference", color: "#60d3df" },
      { relS: 92, d: -5.4, text: "curved road frame", color: "#b8a5ff" }
    ]
  },
  {
    id: "rightChange",
    kind: "Lane change right",
    name: "Move right on a curve",
    description: "Ego starts in the middle lane and changes one lane right while the road is still curving. The lateral target moves smoothly from lane 2 to lane 3.",
    question: "Can the lane-change profile stay smooth while the road curvature is changing?",
    watch: "Cyan S-shaped offset profile across the lane marking.",
    startLane: 1,
    targetLane: 2,
    curve: "right",
    disturbance: 0,
    callouts: [
      { relS: 42, d: 1.8, text: "cross lane boundary here", color: "#f3c568" },
      { relS: 88, d: 3.6, text: "new right-lane center", color: "#60d3df" }
    ]
  },
  {
    id: "leftChangeSCurve",
    kind: "Lane change left",
    name: "Move left through an S-curve",
    description: "Ego begins in the right lane and changes left while curvature reverses. The planner uses the road's Frenet frame, so the lane target follows the bending centerline.",
    question: "Does the target lane remain consistent when the road changes from right bend to left bend?",
    watch: "Lane-change path stays parallel to the road, not to the screen.",
    startLane: 2,
    targetLane: 1,
    curve: "s",
    disturbance: 0,
    callouts: [
      { relS: 34, d: 3.6, text: "start in right lane", color: "#f3c568" },
      { relS: 104, d: 0, text: "finish in middle lane", color: "#60d3df" }
    ]
  },
  {
    id: "stabilize",
    kind: "Recovery",
    name: "Recentering after offset",
    description: "Ego starts slightly away from the lane center on a continuous curve. No lane change is requested; the controller should settle back without overshoot.",
    question: "How does the controller remove lane error while keeping lateral acceleration comfortable?",
    watch: "Lane error decreases while the green rollout converges onto the cyan reference.",
    startLane: 0,
    targetLane: 0,
    curve: "sweep",
    disturbance: -0.9,
    callouts: [
      { relS: 18, d: -4.5, text: "initial lane error", color: "#ff786f" },
      { relS: 86, d: -3.6, text: "left-lane center", color: "#60d3df" }
    ]
  }
];

const scenarioById = Object.fromEntries(scenarios.map((scenario) => [scenario.id, scenario]));

const sim = {
  laneWidth: 3.6,
  lanes: 3,
  t: 0,
  paused: false,
  currentScenario: scenarios[0].id,
  setSpeed: 24,
  curveScale: 1,
  manualTargetLane: null,
  ego: { s: 0, d: 0, dDot: 0, v: 24, a: 0, latA: 0 },
  plan: null,
  candidates: [],
  control: { a: 0, latA: 0, rollout: [] },
  stats: { laneError: 0, curvature: 0 }
};

const roadView = {
  startS: -24,
  endS: 190
};

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function smoothStep(x) {
  const z = clamp(x, 0, 1);
  return z * z * z * (10 - 15 * z + 6 * z * z);
}

function scenario() {
  return scenarioById[sim.currentScenario];
}

function laneCenter(lane) {
  return (lane - 1) * sim.laneWidth;
}

function nearestLane(d) {
  return clamp(Math.round(d / sim.laneWidth) + 1, 0, sim.lanes - 1);
}

function activeTargetLane() {
  return sim.manualTargetLane ?? scenario().targetLane;
}

function curveParams(type) {
  const scale = sim.curveScale;
  if (type === "left") return { a: 11 * scale, w: 120, p: -0.6, b: 3.5 * scale, w2: 64, p2: 0.5 };
  if (type === "right") return { a: 10 * scale, w: 116, p: 1.25, b: 2.5 * scale, w2: 70, p2: -0.4 };
  if (type === "s") return { a: 13 * scale, w: 86, p: 0.1, b: 4.5 * scale, w2: 150, p2: 1.6 };
  return { a: 15 * scale, w: 165, p: -0.9, b: 2.2 * scale, w2: 58, p2: 0.7 };
}

function centerOffset(s) {
  const p = curveParams(scenario().curve);
  return p.a * Math.sin(s / p.w + p.p) + p.b * Math.sin(s / p.w2 + p.p2);
}

function centerDerivative(s) {
  const p = curveParams(scenario().curve);
  return (p.a / p.w) * Math.cos(s / p.w + p.p) + (p.b / p.w2) * Math.cos(s / p.w2 + p.p2);
}

function centerSecondDerivative(s) {
  const p = curveParams(scenario().curve);
  return -(p.a / (p.w * p.w)) * Math.sin(s / p.w + p.p) - (p.b / (p.w2 * p.w2)) * Math.sin(s / p.w2 + p.p2);
}

function roadCurvature(s) {
  const dx = centerDerivative(s);
  const ddx = centerSecondDerivative(s);
  return ddx / Math.pow(1 + dx * dx, 1.5);
}

function screenScales() {
  return {
    pxPerMeter: canvas.height / 48,
    yPerMeter: canvas.height / 230
  };
}

function frenetToScreen(s, d) {
  const { pxPerMeter, yPerMeter } = screenScales();
  const W = canvas.width;
  const H = canvas.height;
  const baseX = W * 0.5 + (centerOffset(s) - centerOffset(0)) * pxPerMeter;
  const baseY = H * 0.84 - s * yPerMeter;
  const dxds = centerDerivative(s) * pxPerMeter;
  const dyds = -yPerMeter;
  const mag = Math.hypot(dxds, dyds) || 1;
  const nx = -dyds / mag;
  const ny = dxds / mag;
  return {
    x: baseX + nx * d * pxPerMeter,
    y: baseY + ny * d * pxPerMeter,
    angle: Math.atan2(dyds, dxds),
    visible: s > roadView.startS && s < roadView.endS
  };
}

function reset() {
  const active = scenario();
  sim.t = 0;
  sim.manualTargetLane = null;
  sim.ego = {
    s: 0,
    d: laneCenter(active.startLane) + active.disturbance,
    dDot: 0,
    v: sim.setSpeed,
    a: 0,
    latA: 0
  };
  sim.plan = null;
  sim.candidates = [];
  sim.control = { a: 0, latA: 0, rollout: [] };
  sim.stats = { laneError: 0, curvature: 0 };
}

function buildTrajectory(targetLane, horizon, dt) {
  const points = [];
  const targetD = laneCenter(targetLane);
  const startD = sim.ego.d;
  const startS = sim.ego.s;
  const laneDelta = Math.abs(targetD - startD);
  const changeTime = laneDelta < 0.35 ? 1.0 : clamp(2.7 + laneDelta / 5.2, 2.7, 4.0);

  for (let t = 0; t <= horizon + 1e-6; t += dt) {
    const s = startS + sim.ego.v * t;
    const blend = smoothStep(t / changeTime);
    const d = startD + (targetD - startD) * blend;
    const u = clamp(t / changeTime, 0, 1);
    const dDot = laneDelta < 0.05 ? 0 : (targetD - startD) * (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / changeTime;
    points.push({ t, s, d, v: sim.setSpeed, targetLane });
  }
  return points;
}

function scoreTrajectory(points, targetLane) {
  const desiredLane = activeTargetLane();
  const terminal = points[points.length - 1];
  const laneError = terminal.d - laneCenter(desiredLane);
  let tracking = 0;
  let comfort = 0;
  let curvature = 0;

  for (let i = 1; i < points.length; i++) {
    const prev = points[i - 1];
    const p = points[i];
    const dd = p.d - laneCenter(targetLane);
    tracking += dd * dd * 0.9;
    const lateralRate = (p.d - prev.d) / (p.t - prev.t);
    comfort += lateralRate * lateralRate * 0.45;
    curvature += Math.abs(roadCurvature(p.s)) * 120;
  }

  const laneChoice = targetLane === desiredLane ? 0 : 180 + Math.abs(laneError) * 80;
  const laneChange = targetLane === nearestLane(sim.ego.d) ? 0 : 18;
  const cost = laneChoice + laneChange + tracking + comfort + curvature;

  return {
    cost,
    breakdown: {
      lane: laneChoice + laneChange,
      tracking,
      comfort,
      curvature
    }
  };
}

function planTrajectory() {
  const horizon = 4.8;
  const dt = 0.2;
  const egoLane = nearestLane(sim.ego.d);
  const choices = new Set([egoLane, activeTargetLane(), egoLane - 1, egoLane + 1]);
  const candidates = [...choices].filter((lane) => lane >= 0 && lane < sim.lanes).map((lane) => {
    const points = buildTrajectory(lane, horizon, dt);
    const scored = scoreTrajectory(points, lane);
    return { lane, points, cost: scored.cost, breakdown: scored.breakdown };
  });

  candidates.sort((a, b) => a.cost - b.cost);
  sim.candidates = candidates;
  sim.plan = candidates[0];
  sim.stats.laneError = sim.ego.d - laneCenter(sim.plan.lane);
  sim.stats.curvature = roadCurvature(sim.ego.s);
}

function samplePlan(t) {
  if (!sim.plan) return { s: sim.ego.s, d: laneCenter(activeTargetLane()), v: sim.setSpeed };
  const pts = sim.plan.points;
  if (t <= 0) return pts[0];
  if (t >= pts[pts.length - 1].t) return pts[pts.length - 1];
  for (let i = 1; i < pts.length; i++) {
    if (pts[i].t >= t) {
      const a = pts[i - 1];
      const b = pts[i];
      const u = (t - a.t) / (b.t - a.t);
      return {
        t,
        s: a.s + (b.s - a.s) * u,
        d: a.d + (b.d - a.d) * u,
        v: a.v + (b.v - a.v) * u
      };
    }
  }
  return pts[pts.length - 1];
}

function mpcControl() {
  const dt = 0.15;
  const horizon = 2.1;
  const accelChoices = [-0.8, -0.25, 0, 0.25, 0.8];
  const latChoices = [-1.6, -0.9, -0.35, 0, 0.35, 0.9, 1.6];
  let best = { cost: Infinity, a: 0, latA: 0, rollout: [] };

  for (const a0 of accelChoices) {
    for (const latA0 of latChoices) {
      let s = sim.ego.s;
      let d = sim.ego.d;
      let dDot = sim.ego.dDot;
      let v = sim.ego.v;
      let cost = 0;
      const rollout = [];

      for (let t = dt; t <= horizon + 1e-6; t += dt) {
        const a = a0 * 0.65 + sim.control.a * 0.35;
        const latA = latA0 * 0.72 + sim.control.latA * 0.28;
        v = clamp(v + a * dt, sim.setSpeed - 2.2, sim.setSpeed + 2.2);
        s += v * dt;
        dDot = clamp(dDot + latA * dt, -2.2, 2.2);
        d = clamp(d + dDot * dt, laneCenter(0) - 0.7, laneCenter(2) + 0.7);

        const ref = samplePlan(t);
        const dErr = d - ref.d;
        const vErr = v - ref.v;
        cost += 24 * dErr * dErr + 1.2 * vErr * vErr + 0.7 * dDot * dDot;
        cost += 0.22 * a * a + 0.42 * latA * latA;
        cost += Math.abs(roadCurvature(s)) * Math.abs(dErr) * 70;
        rollout.push({ s, d, v });
      }

      if (cost < best.cost) best = { cost, a: a0, latA: latA0, rollout };
    }
  }

  sim.control = { a: best.a, latA: best.latA, rollout: best.rollout };
}

function physicsStep(dt) {
  sim.ego.v = clamp(sim.ego.v + sim.control.a * dt, sim.setSpeed - 2, sim.setSpeed + 2);
  sim.ego.s += sim.ego.v * dt;
  sim.ego.dDot = clamp(sim.ego.dDot + sim.control.latA * dt, -2.4, 2.4);
  sim.ego.d = clamp(sim.ego.d + sim.ego.dDot * dt, laneCenter(0) - 0.65, laneCenter(2) + 0.65);
  sim.ego.a = sim.control.a;
  sim.ego.latA = sim.control.latA;
}

function roundRect(x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function drawRoadBand(dLeft, dRight, fillStyle) {
  const left = [];
  const right = [];
  for (let s = roadView.startS; s <= roadView.endS; s += 4) {
    left.push(frenetToScreen(s, dLeft));
    right.push(frenetToScreen(s, dRight));
  }
  ctx.beginPath();
  left.forEach((p, i) => (i === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
  right.reverse().forEach((p) => ctx.lineTo(p.x, p.y));
  ctx.closePath();
  ctx.fillStyle = fillStyle;
  ctx.fill();
}

function drawFrenetLine(d, style, width, dash = []) {
  ctx.save();
  ctx.strokeStyle = style;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  let started = false;
  for (let s = roadView.startS; s <= roadView.endS; s += 3) {
    const p = frenetToScreen(s, d);
    if (!started) {
      ctx.moveTo(p.x, p.y);
      started = true;
    } else {
      ctx.lineTo(p.x, p.y);
    }
  }
  ctx.stroke();
  ctx.restore();
}

function drawRoad() {
  ctx.fillStyle = "#0f1719";
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  drawRoadBand(laneCenter(0) - sim.laneWidth / 2, laneCenter(2) + sim.laneWidth / 2, "#2a3237");
  drawRoadBand(laneCenter(activeTargetLane()) - sim.laneWidth / 2, laneCenter(activeTargetLane()) + sim.laneWidth / 2, "rgba(96, 211, 223, 0.08)");

  const boundaries = [
    laneCenter(0) - sim.laneWidth / 2,
    laneCenter(0) + sim.laneWidth / 2,
    laneCenter(1) + sim.laneWidth / 2,
    laneCenter(2) + sim.laneWidth / 2
  ];
  boundaries.forEach((d, index) => {
    const edge = index === 0 || index === boundaries.length - 1;
    drawFrenetLine(d, edge ? "#edf4f7" : "rgba(237,244,247,0.72)", edge ? 3 : 2, edge ? [] : [24, 20]);
  });

  drawFrenetLine(laneCenter(activeTargetLane()), "rgba(96, 211, 223, 0.35)", 2, [8, 10]);
}

function drawTrajectory(points, color, width, alpha, dash = []) {
  if (!points || points.length < 2) return;
  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  let started = false;
  for (const point of points) {
    const p = frenetToScreen(point.s, point.d);
    if (!p.visible) continue;
    if (!started) {
      ctx.moveTo(p.x, p.y);
      started = true;
    } else {
      ctx.lineTo(p.x, p.y);
    }
  }
  ctx.stroke();
  ctx.restore();
}

function drawCar(s, d, color, label) {
  const p = frenetToScreen(s, d);
  if (!p.visible) return;
  const { pxPerMeter } = screenScales();
  const length = 4.8 * pxPerMeter;
  const width = 1.95 * pxPerMeter;
  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(p.angle);
  ctx.shadowColor = "rgba(0,0,0,0.35)";
  ctx.shadowBlur = 8;
  ctx.fillStyle = color;
  ctx.strokeStyle = "rgba(255,255,255,0.78)";
  ctx.lineWidth = 2;
  roundRect(-length / 2, -width / 2, length, width, 6);
  ctx.fill();
  ctx.stroke();
  ctx.shadowBlur = 0;
  ctx.fillStyle = "rgba(8,13,15,0.5)";
  roundRect(-length * 0.1, -width * 0.36, length * 0.34, width * 0.72, 4);
  ctx.fill();
  if (label) {
    ctx.fillStyle = "#101317";
    ctx.font = "800 12px Inter, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText(label, 0, 4);
  }
  ctx.restore();
}

function drawCallout(relS, d, text, color) {
  const p = frenetToScreen(relS, d);
  if (!p.visible) return;
  const labelX = clamp(p.x + 18, 16, canvas.width - 245);
  const labelY = clamp(p.y - 50, 104, canvas.height - 70);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.setLineDash([5, 5]);
  ctx.beginPath();
  ctx.moveTo(p.x, p.y);
  ctx.lineTo(labelX, labelY + 16);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = "rgba(14,20,23,0.92)";
  roundRect(labelX, labelY, 220, 34, 6);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = "#eef3f7";
  ctx.font = "800 12px Inter, sans-serif";
  ctx.textAlign = "left";
  ctx.fillText(text, labelX + 10, labelY + 22);
  ctx.restore();
}

function drawScenarioBanner() {
  const active = scenario();
  const index = scenarios.findIndex((item) => item.id === active.id) + 1;
  ctx.save();
  ctx.fillStyle = "rgba(14,20,23,0.88)";
  roundRect(22, 22, 425, 74, 7);
  ctx.fill();
  ctx.strokeStyle = "#314047";
  ctx.stroke();
  ctx.fillStyle = "#60d3df";
  ctx.font = "800 12px Inter, sans-serif";
  ctx.textAlign = "left";
  ctx.fillText(`SCENARIO ${index} / ${scenarios.length} - ${active.kind}`, 38, 48);
  ctx.fillStyle = "#eef3f7";
  ctx.font = "800 20px Inter, sans-serif";
  ctx.fillText(active.name, 38, 76);
  ctx.restore();
}

function drawScene() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const nextW = Math.max(820, Math.floor(rect.width * dpr));
  const nextH = Math.max(520, Math.floor(rect.height * dpr));
  if (canvas.width !== nextW || canvas.height !== nextH) {
    canvas.width = nextW;
    canvas.height = nextH;
  }

  ctx.clearRect(0, 0, canvas.width, canvas.height);
  drawRoad();

  for (const candidate of sim.candidates.slice().reverse()) {
    const isBest = candidate === sim.plan;
    drawTrajectory(candidate.points, isBest ? "#60d3df" : "#d6dde2", isBest ? 4 : 1.5, isBest ? 0.98 : 0.18);
  }
  if (sim.control.rollout) drawTrajectory(sim.control.rollout, "#85db92", 3, 0.88);

  for (const callout of scenario().callouts) {
    drawCallout(callout.relS, callout.d, callout.text, callout.color);
  }
  drawCar(sim.ego.s, sim.ego.d, "#ffffff", "EGO");
  drawScenarioBanner();
}

function updateDecisionList() {
  ui.decisionList.innerHTML = "";
  const maxCost = Math.max(...sim.candidates.map((c) => c.cost), 1);
  for (const candidate of sim.candidates) {
    const item = document.createElement("div");
    item.className = `decision ${candidate === sim.plan ? "best" : ""}`;
    const width = `${clamp(100 - (candidate.cost / maxCost) * 72, 12, 100)}%`;
    item.innerHTML = `
      <strong>L${candidate.lane + 1}</strong>
      <span class="bar"><span style="width:${width}"></span></span>
      <span>${candidate.lane === activeTargetLane() ? "target" : "sample"}</span>
    `;
    ui.decisionList.appendChild(item);
  }
}

function updateCostBreakdown() {
  ui.costBreakdown.innerHTML = "";
  if (!sim.plan) return;
  const rows = [
    ["lane", sim.plan.breakdown.lane, "#60d3df"],
    ["tracking", sim.plan.breakdown.tracking, "#85db92"],
    ["comfort", sim.plan.breakdown.comfort, "#f3c568"],
    ["curve", sim.plan.breakdown.curvature, "#b8a5ff"]
  ];
  const max = Math.max(...rows.map((row) => row[1]), 1);
  for (const [label, value, color] of rows) {
    const row = document.createElement("div");
    row.className = "cost-row";
    row.innerHTML = `
      <span>${label}</span>
      <span class="bar"><span style="width:${clamp((value / max) * 100, 4, 100)}%; background:${color}"></span></span>
      <strong>${value.toFixed(0)}</strong>
    `;
    ui.costBreakdown.appendChild(row);
  }
}

function updateUi() {
  const active = scenario();
  const scenarioIndex = scenarios.findIndex((item) => item.id === active.id);
  ui.scenarioStep.textContent = `${scenarioIndex + 1} / ${scenarios.length}`;
  ui.scenarioKind.textContent = active.kind;
  ui.scenarioName.textContent = active.name;
  ui.scenarioDescription.textContent = active.description;
  ui.scenarioQuestion.textContent = active.question;
  ui.scenarioWatch.textContent = active.watch;
  ui.prevScenario.disabled = scenarioIndex === 0;
  ui.nextScenario.disabled = scenarioIndex === scenarios.length - 1;

  const laneDelta = sim.plan ? sim.plan.lane - nearestLane(sim.ego.d) : 0;
  const changing = Math.abs(sim.ego.d - laneCenter(activeTargetLane())) > 0.25;
  ui.modeBadge.textContent = laneDelta === 0 ? "Lane centering" : laneDelta < 0 ? "Lane change left" : "Lane change right";
  ui.phaseBadge.textContent = changing ? "Lateral transition" : "Tracking curve";
  ui.setSpeedValue.textContent = `${sim.setSpeed.toFixed(0)} m/s`;
  ui.egoSpeed.textContent = `${sim.ego.v.toFixed(1)} m/s`;
  ui.laneError.textContent = `${sim.stats.laneError.toFixed(2)} m`;
  ui.curvature.textContent = `${(sim.stats.curvature * 1000).toFixed(2)} 1/km`;
  ui.targetLane.textContent = `${activeTargetLane() + 1}`;
  ui.mpcCmd.textContent = `${sim.control.a.toFixed(1)} m/s2, ${sim.control.latA.toFixed(1)} m/s2`;
  ui.pauseBtn.textContent = sim.paused ? "Resume" : "Pause";
  if (sim.plan) ui.bestCost.textContent = `cost ${sim.plan.cost.toFixed(0)}`;

  updateDecisionList();
  updateCostBreakdown();
}

function setScenario(id) {
  sim.currentScenario = id;
  for (const button of ui.scenarioButtons) {
    button.classList.toggle("active", button.dataset.scenario === id);
  }
  reset();
  planTrajectory();
}

function simTick(dt) {
  if (Math.floor(sim.t * 8) !== Math.floor((sim.t - dt) * 8) || !sim.plan) {
    planTrajectory();
  }
  mpcControl();
  physicsStep(dt);
  if (sim.ego.s > roadView.endS - 18) {
    reset();
    planTrajectory();
    return;
  }
  sim.stats.laneError = sim.ego.d - laneCenter(activeTargetLane());
  sim.stats.curvature = roadCurvature(sim.ego.s);
}

let last = performance.now();
function frame(now) {
  const dt = clamp((now - last) / 1000, 0, 0.05);
  last = now;
  if (!sim.paused) {
    sim.t += dt;
    simTick(dt);
  }
  drawScene();
  updateUi();
  requestAnimationFrame(frame);
}

ui.pauseBtn.addEventListener("click", () => {
  sim.paused = !sim.paused;
});

ui.resetBtn.addEventListener("click", () => reset());

ui.leftBtn.addEventListener("click", () => {
  sim.manualTargetLane = clamp(activeTargetLane() - 1, 0, sim.lanes - 1);
  planTrajectory();
});

ui.rightBtn.addEventListener("click", () => {
  sim.manualTargetLane = clamp(activeTargetLane() + 1, 0, sim.lanes - 1);
  planTrajectory();
});

ui.speedSlider.addEventListener("input", (event) => {
  sim.setSpeed = Number(event.target.value);
});

ui.curveSlider.addEventListener("input", (event) => {
  sim.curveScale = Number(event.target.value);
  planTrajectory();
});

ui.prevScenario.addEventListener("click", () => {
  const index = scenarios.findIndex((item) => item.id === sim.currentScenario);
  if (index > 0) setScenario(scenarios[index - 1].id);
});

ui.nextScenario.addEventListener("click", () => {
  const index = scenarios.findIndex((item) => item.id === sim.currentScenario);
  if (index < scenarios.length - 1) setScenario(scenarios[index + 1].id);
});

for (const button of ui.scenarioButtons) {
  button.addEventListener("click", () => setScenario(button.dataset.scenario));
}

reset();
planTrajectory();
requestAnimationFrame(frame);
