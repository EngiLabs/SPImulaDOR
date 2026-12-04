// ============================================================================
// SPImulaDOR — Main Application Entry, UI Bindings & 50 Hz Discrete Tick Loop
// ============================================================================

import { DEG2RAD, RAD2DEG, GAIT_LIMITS } from './kinematics.js';
import { SpidorSimulatorEngine } from './gait_engine.js';
import { SpidorScene3D } from './scene3d.js';
import { TelemetryCharts } from './charts.js';

const engine = new SpidorSimulatorEngine();
const viewportEl = document.getElementById('canvas-container');
const scene3d = new SpidorScene3D(viewportEl, engine);
const charts = new TelemetryCharts(
  document.getElementById('phase-canvas'),
  document.getElementById('wave-canvas'),
  engine
);

// Expose on window for interactive debugging / inspection if desired
window.spimulador = { engine, scene3d, charts };

let isPlaying = true;
let simSpeed = 1.0;
let accumSec = 0.0;
let lastFrameMs = performance.now();

// --- Build Static Table Rows ---
const legTbody = document.getElementById('leg-tbody');
const pwmTbody = document.getElementById('pwm-tbody');

for (let i = 0; i < 4; i++) {
  const cfg = engine.legs[i];
  const tr1 = document.createElement('tr');
  tr1.innerHTML = `
    <td style="color:${cfg.color}; font-weight:700;">${cfg.ruCode}</td>
    <td id="t-phase-${i}">ОП</td>
    <td id="t-phi0-${i}">0.0</td>
    <td id="t-phi-${i}">0.0</td>
    <td id="t-alpha-${i}">0.0</td>
    <td id="t-beta-${i}">0.0</td>
    <td id="t-slip-${i}">0.0</td>
  `;
  legTbody.appendChild(tr1);

  const tr2 = document.createElement('tr');
  tr2.innerHTML = `
    <td style="color:${cfg.color}; font-weight:700;">${cfg.code}</td>
    <td id="p-phi-${i}">1445</td>
    <td id="p-alpha-${i}">1500</td>
    <td id="p-beta-${i}">2100</td>
    <td id="p-r-${i}">70.0</td>
    <td id="p-det-${i}">340k</td>
  `;
  pwmTbody.appendChild(tr2);
}

// --- Bind Twist Controls ---
const slVx = document.getElementById('sl-vx');
const slVz = document.getElementById('sl-vz');
const slOmega = document.getElementById('sl-omega');
const valVx = document.getElementById('val-vx');
const valVz = document.getElementById('val-vz');
const valOmega = document.getElementById('val-omega');

function applyTwistSliders() {
  const vx = parseFloat(slVx.value);
  const vz = parseFloat(slVz.value);
  const omega = parseFloat(slOmega.value);
  valVx.textContent = `${Math.round(vx)} мм/с`;
  valVz.textContent = `${Math.round(vz)} мм/с`;
  valOmega.textContent = `${omega.toFixed(2)} рад/с`;
  engine.setTwist(vx, vz, omega);
}

slVx.addEventListener('input', applyTwistSliders);
slVz.addEventListener('input', applyTwistSliders);
slOmega.addEventListener('input', applyTwistSliders);

document.querySelectorAll('[data-quick-twist]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const [vx, vz, om] = btn.dataset.quickTwist.split(',').map(Number);
    slVx.value = vx;
    slVz.value = vz;
    slOmega.value = om;
    applyTwistSliders();
  });
});

// --- Bind Gait Controls ---
const slCycle = document.getElementById('sl-cycle');
const slLift = document.getElementById('sl-lift');
const slComShift = document.getElementById('sl-comshift');
const valCycle = document.getElementById('val-cycle');
const valLift = document.getElementById('val-lift');
const valComShift = document.getElementById('val-comshift');

function syncGaitSlidersFromEngine() {
  slCycle.value = engine.cycleMs;
  slLift.value = engine.liftHeightMm;
  slComShift.value = engine.comShiftMm;
  valCycle.textContent = `${engine.cycleMs} мс`;
  valLift.textContent = `${engine.liftHeightMm} мм`;
  valComShift.textContent = `${engine.comShiftMm} мм`;
}

document.querySelectorAll('.gait-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.gait-btn').forEach((b) => b.classList.remove('active-tab'));
    btn.classList.add('active-tab');
    engine.setGaitPreset(btn.dataset.gait);
    syncGaitSlidersFromEngine();
  });
});

slCycle.addEventListener('input', () => {
  const v = parseInt(slCycle.value, 10);
  valCycle.textContent = `${v} мс`;
  engine.setGaitParams({ cycleMs: v });
});
slLift.addEventListener('input', () => {
  const v = parseFloat(slLift.value);
  valLift.textContent = `${v} мм`;
  engine.setGaitParams({ liftMm: v });
});
slComShift.addEventListener('input', () => {
  const v = parseFloat(slComShift.value);
  valComShift.textContent = `${v} мм`;
  engine.setGaitParams({ comShiftMm: v });
});

// --- Bind 6-DOF Body Pose & Static Angle Presets ---
const slDx = document.getElementById('sl-dx');
const slDy = document.getElementById('sl-dy');
const slDz = document.getElementById('sl-dz');
const slRoll = document.getElementById('sl-roll');
const slPitch = document.getElementById('sl-pitch');
const slYaw = document.getElementById('sl-yaw');
const valDxyz = document.getElementById('val-dxyz');
const valRpy = document.getElementById('val-rpy');

function updateBodyPoseFromSliders() {
  const dx = parseFloat(slDx.value);
  const dy = parseFloat(slDy.value);
  const dz = parseFloat(slDz.value);
  const rDeg = parseFloat(slRoll.value);
  const pDeg = parseFloat(slPitch.value);
  const yDeg = parseFloat(slYaw.value);

  valDxyz.textContent = `${dx} / ${dy} / ${dz} мм`;
  valRpy.textContent = `${rDeg}° / ${pDeg}° / ${yDeg}°`;
  engine.setBodyPose({
    dx,
    dy,
    dz,
    roll: rDeg * DEG2RAD,
    pitch: pDeg * DEG2RAD,
    yaw: yDeg * DEG2RAD,
  });
}

[slDx, slDy, slDz, slRoll, slPitch, slYaw].forEach((el) => {
  el.addEventListener('input', updateBodyPoseFromSliders);
});

document.getElementById('btn-zero-pose').addEventListener('click', () => {
  slDx.value = slDy.value = slDz.value = 0;
  slRoll.value = slPitch.value = slYaw.value = 0;
  if (engine.mode === 'POSE_ANGLES') engine.stop(true);
  updateBodyPoseFromSliders();
});

document.querySelectorAll('[data-pose-preset]').forEach((btn) => {
  btn.addEventListener('click', () => {
    slVx.value = slVz.value = slOmega.value = 0;
    valVx.textContent = '0 мм/с';
    valVz.textContent = '0 мм/с';
    valOmega.textContent = '0.00 рад/с';
    engine.applyPosePresetAngles(btn.dataset.posePreset);
  });
});

// --- Bind GOTO_DELTA ---
document.getElementById('btn-run-goto').addEventListener('click', () => {
  const dx = parseFloat(document.getElementById('in-goto-dx').value) || 0;
  const dz = parseFloat(document.getElementById('in-goto-dz').value) || 0;
  const dpsiDeg = parseFloat(document.getElementById('in-goto-dpsi').value) || 0;
  engine.setGotoDelta(dx, dz, dpsiDeg * DEG2RAD, 85.0);
});

// --- Bind Chassis Hip Dimensions, Mount Angle & Max Steer Phi ---
const slHipX = document.getElementById('sl-hipx');
const slHipZ = document.getElementById('sl-hipz');
const slMount = document.getElementById('sl-mount');
const slMaxSteer = document.getElementById('sl-maxsteer');
const chkFwZeroHip = document.getElementById('chk-fw-zero-hip');
const valHipX = document.getElementById('val-hipx');
const valHipZ = document.getElementById('val-hipz');
const valMount = document.getElementById('val-mount');
const valMaxSteer = document.getElementById('val-maxsteer');

function updateChassisFromUI() {
  const hx = parseFloat(slHipX.value);
  const hz = parseFloat(slHipZ.value);
  const mountDeg = parseFloat(slMount.value);
  const maxSteerDeg = parseFloat(slMaxSteer.value);
  valHipX.textContent = `${hx} мм`;
  valHipZ.textContent = `${hz} мм`;
  valMount.textContent = `${mountDeg}°`;
  valMaxSteer.textContent = `${maxSteerDeg.toFixed(1)}°`;
  engine.updateChassisDimensions(hx, hz, chkFwZeroHip.checked, maxSteerDeg * DEG2RAD, mountDeg * DEG2RAD);
}
slHipX.addEventListener('input', updateChassisFromUI);
slHipZ.addEventListener('input', updateChassisFromUI);
slMount.addEventListener('input', updateChassisFromUI);
slMaxSteer.addEventListener('input', updateChassisFromUI);
chkFwZeroHip.addEventListener('change', updateChassisFromUI);

// --- Bind Playback & Top Bar ---
const btnPlayPause = document.getElementById('btn-play-pause');
btnPlayPause.addEventListener('click', () => {
  isPlaying = !isPlaying;
  btnPlayPause.textContent = isPlaying ? 'Пауза' : 'Пуск';
});

document.getElementById('btn-step-tick').addEventListener('click', () => {
  isPlaying = false;
  btnPlayPause.textContent = 'Пуск';
  engine.stepTick(GAIT_LIMITS.SUBOPERATION_TICK_S);
  scene3d.syncWithEngine();
  updateTelemetryDOM();
  charts.draw();
});

document.getElementById('sel-sim-speed').addEventListener('change', (e) => {
  simSpeed = parseFloat(e.target.value) || 1.0;
});

document.getElementById('btn-stop-graceful').addEventListener('click', () => {
  slVx.value = slVz.value = slOmega.value = 0;
  valVx.textContent = '0 мм/с';
  valVz.textContent = '0 мм/с';
  valOmega.textContent = '0.00 рад/с';
  engine.stop(false);
});

document.getElementById('btn-reset-world').addEventListener('click', () => {
  slVx.value = slVz.value = slOmega.value = 0;
  valVx.textContent = '0 мм/с';
  valVz.textContent = '0 мм/с';
  valOmega.textContent = '0.00 рад/с';
  slDx.value = slDy.value = slDz.value = 0;
  slRoll.value = slPitch.value = slYaw.value = 0;
  valDxyz.textContent = '0 / 0 / 0 мм';
  valRpy.textContent = '0° / 0° / 0°';
  engine._baseWorldX = 0;
  engine._baseWorldZ = 0;
  engine.resetWorldAndHome();
  scene3d.setCameraPreset('iso');
});

// --- Bind Camera & Overlay Buttons ---
document.querySelectorAll('[data-cam]').forEach((btn) => {
  btn.addEventListener('click', () => scene3d.setCameraPreset(btn.dataset.cam));
});

const btnFollow = document.getElementById('btn-toggle-follow');
btnFollow.addEventListener('click', () => {
  scene3d.followCamera = !scene3d.followCamera;
  btnFollow.classList.toggle('active-tab', scene3d.followCamera);
});

document.querySelectorAll('[data-vis]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const key = btn.dataset.vis;
    scene3d[key] = !scene3d[key];
    btn.classList.toggle('active-tab', scene3d[key]);
  });
});

// --- Bind Right-Panel Tabs ---
document.querySelectorAll('[data-right-tab]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-right-tab]').forEach((b) => b.classList.remove('active'));
    document.querySelectorAll('.tab-pane').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    const target = document.getElementById(btn.dataset.rightTab);
    if (target) target.classList.add('active');
  });
});

// --- Bind Chart Metric Tabs ---
document.querySelectorAll('[data-metric]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-metric]').forEach((b) => b.classList.remove('active-tab'));
    btn.classList.add('active-tab');
    charts.activeMetric = btn.dataset.metric;
  });
});

// --- Bind Ablation Checkboxes ---
document.querySelectorAll('[data-ablation]').forEach((chk) => {
  chk.addEventListener('change', () => {
    const key = chk.dataset.ablation;
    engine.ablations[key] = chk.checked;
    if (key === 'hardwareServoClamp') {
      engine._rebuildWorkspaceEnvelopes();
    }
    if (engine.mode === 'IDLE') engine.applyStaticPose();
  });
});

// --- Bind Theorem 1 Incompatible Foot Velocity Demos ---
document.getElementById('btn-demo-splay-clash').addEventListener('click', () => {
  // Right legs push right (+65 mm/s), left legs push left (-65 mm/s) -> violates (v_i - v_j)*r_ij = 0!
  engine.setIncompatibleFootVectors([
    { vx:  65, vz: -40 }, // RF
    { vx: -65, vz: -40 }, // LF
    { vx:  65, vz: -40 }, // RB
    { vx: -65, vz: -40 }, // LB
  ]);
});

document.getElementById('btn-demo-skew-clash').addEventListener('click', () => {
  // Chaotic independent vectors on all 4 legs
  engine.setIncompatibleFootVectors([
    { vx:  70, vz:  50 }, // RF
    { vx: -30, vz: -80 }, // LF
    { vx: -60, vz:  40 }, // RB
    { vx:  40, vz: -75 }, // LB
  ]);
});

// --- Keyboard WASD + QE Controls ---
const heldKeys = new Set();
window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  const k = e.key.toLowerCase();
  if (k === ' ') {
    e.preventDefault();
    document.getElementById('btn-stop-graceful').click();
    return;
  }
  if (['w', 's', 'a', 'd', 'q', 'e'].includes(k)) {
    heldKeys.add(k);
    applyKeyboardTwist();
  }
});

window.addEventListener('keyup', (e) => {
  const k = e.key.toLowerCase();
  if (heldKeys.has(k)) {
    heldKeys.delete(k);
    applyKeyboardTwist();
  }
});

function applyKeyboardTwist() {
  let vx = 0, vz = 0, om = 0;
  if (heldKeys.has('w')) vz += 85;
  if (heldKeys.has('s')) vz -= 85;
  if (heldKeys.has('d')) vx += 75;
  if (heldKeys.has('a')) vx -= 75;
  if (heldKeys.has('q')) om += 0.70;
  if (heldKeys.has('e')) om -= 0.70;
  slVx.value = vx;
  slVz.value = vz;
  slOmega.value = om;
  applyTwistSliders();
}

// --- Live DOM Telemetry Updater ---
const badgeMode = document.getElementById('badge-mode');
const badgeLambda = document.getElementById('badge-lambda');
const badgeSlip = document.getElementById('badge-slip');
const badgeCom = document.getElementById('badge-com');
const badgeTime = document.getElementById('badge-time');

const valLsqRms = document.getElementById('val-lsq-rms');
const valLsqU = document.getElementById('val-lsq-u');
const valOdomXz = document.getElementById('val-odom-xz');
const valExpXz = document.getElementById('val-exp-xz');
const valOdomPsi = document.getElementById('val-odom-psi');
const valRealTwist = document.getElementById('val-real-twist');
const valEffTwist = document.getElementById('val-eff-twist');
const valIcmBody = document.getElementById('val-icm-body');
const valComMargin = document.getElementById('val-com-margin');

function updateTelemetryDOM() {
  badgeMode.textContent = `MODE: ${engine.mode}`;
  badgeMode.className = `badge ${engine.mode !== 'IDLE' ? 'active' : ''}`;

  badgeLambda.textContent = `λ = ${engine.lambda.toFixed(3)}`;
  badgeLambda.className = `badge ${engine.workspaceClamped ? 'warn' : 'active'}`;

  let maxSlip = 0;
  for (let i = 0; i < 4; i++) {
    const tel = engine.legTelemetry[i];
    if (tel.slipNormMm > maxSlip) maxSlip = tel.slipNormMm;

    document.getElementById(`t-phase-${i}`).textContent = tel.inSwing ? 'ПЕР' : 'ОП';
    document.getElementById(`t-phase-${i}`).style.color = tel.inSwing ? '#fb7185' : '#34d399';
    document.getElementById(`t-phi0-${i}`).textContent = (tel.currPhi0 * RAD2DEG).toFixed(1);

    const phiTd = document.getElementById(`t-phi-${i}`);
    const alphaTd = document.getElementById(`t-alpha-${i}`);
    const betaTd = document.getElementById(`t-beta-${i}`);
    phiTd.textContent = (tel.actualAngles.phi * RAD2DEG).toFixed(1);
    alphaTd.textContent = (tel.actualAngles.alpha * RAD2DEG).toFixed(1);
    betaTd.textContent = (tel.actualAngles.beta * RAD2DEG).toFixed(1);

    phiTd.classList.toggle('cell-clamp', tel.clampedFlags.phi);
    alphaTd.classList.toggle('cell-clamp', tel.clampedFlags.alpha);
    betaTd.classList.toggle('cell-clamp', tel.clampedFlags.beta);

    const slipTd = document.getElementById(`t-slip-${i}`);
    slipTd.textContent = tel.inSwing ? '—' : tel.slipNormMm.toFixed(1);
    slipTd.classList.toggle('cell-clamp', tel.slipNormMm > 2.5);

    document.getElementById(`p-phi-${i}`).textContent = tel.pulseUs.phi;
    document.getElementById(`p-alpha-${i}`).textContent = tel.pulseUs.alpha;
    document.getElementById(`p-beta-${i}`).textContent = tel.pulseUs.beta;
    document.getElementById(`p-r-${i}`).textContent = tel.fkLeg ? tel.fkLeg.R.toFixed(1) : '70.0';
    document.getElementById(`p-det-${i}`).textContent = `${Math.round(Math.abs(tel.jacobianDet) / 1000)}k`;
  }

  badgeSlip.textContent = `Slip max: ${maxSlip.toFixed(2)} мм`;
  badgeSlip.className = `badge ${maxSlip > 3.0 ? 'danger' : maxSlip > 1.0 ? 'warn' : 'active'}`;

  const sup = engine.getSupportPolygonAndCoM();
  badgeCom.textContent = sup.inside ? `ЦМ: ОК (${sup.count} оп.)` : `ЦМ: ВНЕ ОПОРЫ (${sup.count})`;
  badgeCom.className = `badge ${sup.inside ? 'active' : 'danger'}`;
  badgeTime.textContent = `t = ${engine.simTimeS.toFixed(2)} с`;

  if (engine.lsqResult) {
    valLsqRms.textContent = `${engine.lsqResult.rmsSlipMms.toFixed(2)} мм/с`;
    valLsqRms.style.color = engine.lsqResult.rmsSlipMms > 1.0 ? '#fb7185' : '#34d399';
    valLsqU.textContent = `(${engine.lsqResult.vx.toFixed(0)}, ${engine.lsqResult.vz.toFixed(0)}, ${engine.lsqResult.omega.toFixed(2)})`;
  }

  valOdomXz.textContent = `${engine.worldPose.x.toFixed(1)}, ${engine.worldPose.z.toFixed(1)} мм`;
  valExpXz.textContent = `${engine.expectedOdomPose.x.toFixed(1)}, ${engine.expectedOdomPose.z.toFixed(1)} мм`;
  valOdomPsi.textContent = `${(engine.worldPose.psi * RAD2DEG).toFixed(1)}° (γ=${(engine.worldPose.roll * RAD2DEG).toFixed(1)}° ϑ=${(engine.worldPose.pitch * RAD2DEG).toFixed(1)}°)`;
  valRealTwist.textContent = `${engine.realizedTwistBody.vx.toFixed(0)}, ${engine.realizedTwistBody.vz.toFixed(0)} мм/с, ${engine.realizedTwistBody.omega.toFixed(2)}`;
  valEffTwist.textContent = `${engine.effectiveTwist.vx.toFixed(0)}, ${engine.effectiveTwist.vz.toFixed(0)} мм/с, ${engine.effectiveTwist.omega.toFixed(2)}`;

  const icm = engine.getInstantaneousCenterWorld();
  valIcmBody.textContent = icm ? `(${icm.bodyX.toFixed(0)}, ${icm.bodyZ.toFixed(0)}) мм` : '∞ (поступат.)';
  valComMargin.textContent = `${sup.minEdgeDistMm >= 0 ? '+' : ''}${sup.minEdgeDistMm.toFixed(1)} мм`;
}

// --- Main Animation Loop ---
let uiFrameCounter = 0;
function animate(nowMs) {
  requestAnimationFrame(animate);
  const dtReal = Math.min(0.1, (nowMs - lastFrameMs) * 0.001);
  lastFrameMs = nowMs;

  if (isPlaying) {
    accumSec += dtReal * simSpeed;
    const tickS = GAIT_LIMITS.SUBOPERATION_TICK_S;
    let steps = 0;
    while (accumSec >= tickS && steps < 10) {
      engine.stepTick(tickS);
      accumSec -= tickS;
      steps++;
    }
  }

  scene3d.syncWithEngine();
  scene3d.render();

  uiFrameCounter++;
  if (uiFrameCounter % 2 === 0) {
    updateTelemetryDOM();
    charts.draw();
  }
}

scene3d.syncWithEngine();
updateTelemetryDOM();
charts.draw();
requestAnimationFrame(animate);
