/**
 * app.js
 * ---------------------------------------------------------------------------
 * Application wiring for autonomous-vcu-bms-sim.
 *
 * Timing architecture (the part that makes this a simulation, not an
 * animation): physics, control and the VCU/BMS state machine run on a
 * FIXED timestep dt = 0.02 s (50 Hz) driven by an accumulator, while
 * rendering runs on requestAnimationFrame (60 FPS on a typical display).
 * Render rate therefore never changes vehicle or battery behaviour, and
 * the same step function is exercised headlessly by tests/verify_logic.js
 * through the shared modules.
 *
 * Per 50 Hz tick:
 *   1. scripted-scenario events (fault injection, command drop, ...)
 *   2. obstacle vehicles advance along their paths
 *   3. pure-pursuit controller -> cmd_vel_raw, steering, yield decision
 *   4. requested pack current estimated from longitudinal dynamics
 *   5. VCU/BMS state machine -> cmd_vel_safe, current ceiling, state
 *   6. actual current clamped to the ceiling, battery ECM stepped
 *   7. bicycle-model ego dynamics integrated, telemetry row recorded
 */

import { BatteryModel } from './battery_model.js?v=20261220-3';
import { VcuBmsStateMachine, BMS_STATES, clampFrameDt } from './vcu_bms_sm.js?v=20261220-3';
import { PurePursuitController, PathFollower } from './controller.js?v=20261220-3';
import { MapRenderer, drawOscilloscope, stateColor } from './renderer.js?v=20261220-3';

const DT = 0.02;                 // fixed physics step [s] = 50 Hz
const G = 9.81;
const VEHICLE = Object.freeze({
  massKg: 120,
  wheelbaseM: 1.6,
  rollingResistance: 0.015,
  dragNPerMps2: 0.32,
  drivetrainEff: 0.85,
  maxAccelMps2: 1.0,
  maxDecelMps2: 2.4,
  maxRegenA: 8,
});

/** Embedded copy of data/default_scenario.json, used if fetch is blocked
 *  (for example when index.html is opened over file://). */
const FALLBACK_SCENARIO = {
  name: 'Campus aerial loop with two crossing traffic paths',
  world: { widthM: 120, heightM: 80 },
  ego: {
    cruiseSpeedMps: 4.2,
    start: { x: 15, y: 15, headingRad: 0.05 },
    waypoints: [
      { x: 15, y: 15 }, { x: 55, y: 12 }, { x: 95, y: 15 }, { x: 108, y: 32 },
      { x: 105, y: 58 }, { x: 80, y: 70 }, { x: 38, y: 70 }, { x: 14, y: 55 },
      { x: 12, y: 32 },
    ],
  },
  obstacles: [
    {
      id: 'cross-traffic-north-south', speedMps: 2.6, startDistanceM: 100, radiusM: 1.6,
      waypoints: [{ x: 60, y: 4 }, { x: 60, y: 76 }, { x: 65, y: 76 }, { x: 65, y: 4 }],
    },
    {
      id: 'cross-traffic-east-west', speedMps: 2.1, startDistanceM: 200, radiusM: 1.6,
      waypoints: [{ x: 4, y: 42 }, { x: 116, y: 42 }, { x: 116, y: 47 }, { x: 4, y: 47 }],
    },
  ],
  environment: { gradePct: 0, auxLoadA: 1.2, initialSocPct: 82, initialTempC: 31 },
};

const SCENARIO_LABELS = {
  urban: 'Urban Stop-and-Go',
  incline: 'Incline + Aux Load',
  watchdog: 'Watchdog Timeout',
  fault: 'Cell Fault Latch',
};

const $ = (id) => document.getElementById(id);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

const S = {
  scenarioData: FALLBACK_SCENARIO,
  scenario: 'urban',
  running: true,
  speedMultiplier: 1,
  t: 0,
  step: 0,
  ego: { x: 15, y: 15, heading: 0.05, speed: 0 },
  egoPath: [],
  obstaclePaths: [],
  followers: [],
  injectedObstacle: null,       // {x, y, heading, expiresAt}
  battery: new BatteryModel(),
  sm: new VcuBmsStateMachine(),
  controller: null,
  lastControl: null,
  lastSm: null,
  lastCommandTime: 0,
  dropUntil: -Infinity,
  cellFaultInput: false,
  faultClearAt: Infinity,
  scriptFired: new Set(),
  history: [],
  metrics: null,
  results: { urban: 'IDLE', incline: 'IDLE', watchdog: 'IDLE', fault: 'IDLE' },
  chart4Mode: 'track',
  editor: { enabled: false, target: 'ego' },
  demoMode: false,
  callout: null,              // {text, color, at} event tag on the map
  prevYield: false,
  prevState: BMS_STATES.NOMINAL,
  prevWatchdog: false,
  defaultData: null,
  faultEvents: [],            // root-cause log for export/scorecard
};

function freshMetrics() {
  return {
    maxCurrentA: -Infinity, maxRequestedA: -Infinity, minVoltageV: Infinity,
    maxTrackingM: 0, yieldSeen: false, yieldStopped: false, restarted: false,
    overloadAt: null, safeStopAt: null, safeStopDelayS: null, cmdZeroInStop: false,
    watchdogDropAt: null, watchdogTripDelayS: null, cmdZeroInWatchdog: false,
    faultInjectedAt: null, faultClearedAt: null, latchPersistedS: 0, latchResetOk: false,
    statesSeen: new Set(),
  };
}

const renderer = new MapRenderer($('mapCanvas'), FALLBACK_SCENARIO.world);

/* ============================ scenario setup ============================ */

function applyScenarioPreset(name) {
  const grade = $('gradeSlider');
  const aux = $('auxSlider');
  if (name === 'incline') { grade.value = 8; aux.value = 7; }
  else if (name === 'urban' || name === 'watchdog' || name === 'fault') {
    grade.value = 0; aux.value = 1.2;
  }
  syncSliderLabels();
}

function resetSim(statusMessage) {
  const data = S.scenarioData;
  S.t = 0;
  S.step = 0;
  S.ego = { ...data.ego.start, heading: data.ego.start.headingRad ?? 0, speed: 0 };
  if (!S.egoPath.length) S.egoPath = data.ego.waypoints.map((p) => ({ ...p }));
  if (!S.obstaclePaths.length) {
    S.obstaclePaths = data.obstacles.map((o) => o.waypoints.map((p) => ({ ...p })));
  }
  S.controller = new PurePursuitController(S.egoPath, {
    cruiseSpeedMps: data.ego.cruiseSpeedMps,
    wheelbaseM: VEHICLE.wheelbaseM,
  });
  S.followers = data.obstacles.map((o, i) => new PathFollower(S.obstaclePaths[i], {
    speedMps: o.speedMps,
    startDistanceM: o.startDistanceM ?? 0,
  }));
  S.battery.reset({
    soc: Number($('socSlider').value) / 100,
    tempC: Number($('tempSlider').value),
  });
  // Fail-safe precedence: a latched cell fault survives scenario changes
  // and simulation resets. Only the explicit Reset Fault Latch control
  // (with the raw fault input clear) releases it.
  const latchHeld = S.sm.faultLatched;
  S.sm.reset();
  if (latchHeld) {
    S.sm.setCellFault(true);   // re-latch
    S.sm.faultInputActive = false; // raw input is not active after reset
  }
  S.injectedObstacle = null;
  S.lastCommandTime = 0;
  S.dropUntil = -Infinity;
  S.cellFaultInput = false;
  S.faultClearAt = Infinity;
  S.scriptFired = new Set();
  S.history = [];
  S.metrics = freshMetrics();
  S.lastControl = null;
  S.lastSm = null;
  S.callout = null;
  S.prevYield = false;
  S.prevState = BMS_STATES.NOMINAL;
  S.prevWatchdog = false;
  $('worldWidthInput').value = data.world.widthM;
  $('worldHeightInput').value = data.world.heightM;
  if (S.results[S.scenario] !== 'PASS') S.results[S.scenario] = 'PENDING';
  if (statusMessage) {
    setStatus(latchHeld
      ? `${statusMessage} Note: FAULT_LATCHED carried over; clear it with Reset Fault Latch.`
      : statusMessage);
  }
  updateScorecard();
}

function setStatus(msg) {
  $('statusLine').textContent = msg;
}

/** Event callout tag on the map; renderer fades it out after ~2.2 s. */
function setCallout(text, color) {
  S.callout = { text, color, at: S.t };
}

/**
 * Root-cause log entry for the export/scorecard: what triggered, when the
 * mitigation landed, requested vs clamped output, and what releases it.
 */
function logFaultEvent(triggerSource, sm, control, requestedA) {
  S.faultEvents.push({
    triggerSource,
    tTriggerS: Number(S.t.toFixed(3)),
    stateAfter: sm.state,
    timeToMitigationMs: 0, // same 50 Hz tick as detection
    cmdVelRequestedMps: Number(control.cmdVelRaw.toFixed(3)),
    cmdVelClampedMps: Number(sm.cmdVelSafe.toFixed(3)),
    currentRequestedA: Number(requestedA.toFixed(2)),
    currentCeilingA: Number(sm.currentLimitA.toFixed(2)),
    reason: sm.reason,
    latchReleaseCondition: sm.state === BMS_STATES.FAULT_LATCHED
      ? 'explicit Reset Fault Latch with raw cell-fault input clear'
      : 'condition clears past its hysteresis exit threshold',
  });
  if (S.faultEvents.length > 100) S.faultEvents.shift();
}

/* ============================ plant model ============================ */

/**
 * Longitudinal dynamics -> requested pack current for a speed command.
 * F = m*a + m*g*(Crr + grade) + drag;  I_traction = F*v / (V*eta).
 * v_eff is floored so launch torque at standstill still draws current.
 */
function estimateCurrent(cmdVel) {
  const grade = Number($('gradeSlider').value) / 100;
  const auxA = Number($('auxSlider').value);
  const accelReq = clamp((cmdVel - S.ego.speed) * 0.7,
    -VEHICLE.maxDecelMps2, VEHICLE.maxAccelMps2);
  const rolling = (S.ego.speed > 0.05 || cmdVel > 0.05)
    ? VEHICLE.massKg * G * (VEHICLE.rollingResistance + grade)
    : 0;
  const forceN = VEHICLE.massKg * accelReq + rolling +
    VEHICLE.dragNPerMps2 * S.ego.speed * Math.abs(S.ego.speed);
  const vEff = clamp(Math.max(S.ego.speed, cmdVel * 0.35), 0.8, 4.5);
  const vPack = Math.max(S.battery.vTerm, 18);
  const tractionA = (forceN * vEff) / (vPack * VEHICLE.drivetrainEff);
  return { totalA: tractionA + auxA, tractionA, auxA, accelReq };
}

function injectObstacleStop(durationS = 6) {
  const s = S.lastControl?.pathS ?? S.controller.path.nearest(S.ego.x, S.ego.y).s;
  const pt = S.controller.path.pointAt(s + 14);
  S.injectedObstacle = { x: pt.x, y: pt.y, heading: pt.heading, expiresAt: S.t + durationS };
  setStatus(`Stopped obstacle injected 14 m ahead for ${durationS} s - ego must yield, stop, then restart.`);
}

function dropCommands(durationS = 1.4) {
  S.dropUntil = S.t + durationS;
  S.metrics.watchdogDropAt = S.lastCommandTime;
  setStatus(`Drive commands dropped for ${durationS} s - watchdog must trip at 500-550 ms.`);
}

function injectCellFault(clearAfterS = 2.5) {
  S.cellFaultInput = true;
  S.faultClearAt = S.t + clearAfterS;
  S.metrics.faultInjectedAt = S.t;
  S.metrics.faultClearedAt = null;
  S.metrics.latchPersistedS = 0;
  setStatus(`Cell fault injected; raw input auto-clears in ${clearAfterS} s but FAULT_LATCHED must persist until Reset Fault Latch.`);
}

/** Scripted scenario events, fired once each at their sim times. */
function runScript() {
  const fire = (key, atS, fn) => {
    if (S.t >= atS && !S.scriptFired.has(key)) {
      S.scriptFired.add(key);
      fn();
    }
  };
  if (S.scenario === 'urban') fire('urban-obstacle', 6, () => injectObstacleStop(5));
  if (S.scenario === 'watchdog') fire('wd-drop', 2, () => dropCommands(1.4));
  if (S.scenario === 'fault') fire('fault-inject', 2, () => injectCellFault(2));
}

/* ============================ 50 Hz tick ============================ */

function physicsStep() {
  runScript();

  if (S.cellFaultInput && S.t >= S.faultClearAt) {
    S.cellFaultInput = false;
    S.metrics.faultClearedAt = S.t;
    setStatus('Raw cell-fault input cleared. FAULT_LATCHED must persist until you press Reset Fault Latch.');
  }
  if (S.injectedObstacle && S.t >= S.injectedObstacle.expiresAt) {
    S.injectedObstacle = null;
    setStatus('Obstacle cleared - ego should restart and resume the loop.');
  }

  for (const f of S.followers) f.step(DT);
  const obstacles = S.followers.map((f, i) => ({
    x: f.pose.x, y: f.pose.y, heading: f.pose.heading,
    radius: S.scenarioData.obstacles[i].radiusM ?? 1.6,
    speedMps: S.scenarioData.obstacles[i].speedMps,
  }));
  if (S.injectedObstacle) {
    obstacles.push({ ...S.injectedObstacle, radius: 1.6, speedMps: 0 });
  }

  const control = S.controller.step(S.ego, S.ego.speed, obstacles);
  S.lastControl = control;

  // Command heartbeat / watchdog age.
  const commandsDropped = S.t < S.dropUntil;
  if (!commandsDropped) S.lastCommandTime = S.t;
  const commandAgeS = S.t - S.lastCommandTime;

  const requested = estimateCurrent(control.cmdVelRaw);
  const sm = S.sm.step({
    simTime: S.t,
    cmdVelRaw: control.cmdVelRaw,
    vTerm: S.battery.vTerm,
    currentA: requested.totalA,
    tempC: S.battery.tempC,
    commandAgeS,
    cellFault: S.cellFaultInput,
  });
  S.lastSm = sm;

  // Event callouts (edge-triggered, auto-fade in the renderer).
  if (control.yieldActive && !S.prevYield) {
    setCallout(`YIELD ~${Math.round(S.t)}s · obstacle ahead`, '#f0b429');
  }
  if (sm.watchdogTripped && !S.prevWatchdog) {
    setCallout(`WATCHDOG TRIP ${Math.round(commandAgeS * 1000)}ms`, '#f0b429');
    logFaultEvent('command watchdog timeout', sm, control, requested.totalA);
  }
  if (sm.state === BMS_STATES.FAULT_LATCHED && S.prevState !== BMS_STATES.FAULT_LATCHED) {
    setCallout('CELL FAULT LATCHED', '#e5484d');
    logFaultEvent('cell fault injection', sm, control, requested.totalA);
  } else if (sm.state === BMS_STATES.SAFE_STOP && S.prevState !== BMS_STATES.SAFE_STOP &&
             !sm.watchdogTripped) {
    setCallout('SAFE_STOP · overload / limit', '#e5484d');
    logFaultEvent('safe-stop limit', sm, control, requested.totalA);
  }
  S.prevYield = control.yieldActive;
  S.prevState = sm.state;
  S.prevWatchdog = sm.watchdogTripped;

  // Actual draw: re-estimate at the safe command, clamp traction current
  // to the BMS ceiling (aux load always supplied), regen capped at -8 A.
  const actualEst = estimateCurrent(sm.cmdVelSafe);
  const tractionCeiling = Math.max(sm.currentLimitA - actualEst.auxA, 0);
  const tractionA = clamp(actualEst.tractionA, -VEHICLE.maxRegenA, tractionCeiling);
  const iPack = tractionA + actualEst.auxA;
  const batt = S.battery.step(iPack, DT);

  // Ego bicycle-model dynamics.
  let accel = clamp((sm.cmdVelSafe - S.ego.speed) * 0.9,
    -VEHICLE.maxDecelMps2, VEHICLE.maxAccelMps2);
  if (accel > 0 && requested.totalA > 15) accel *= 15 / requested.totalA;
  S.ego.speed = Math.max(0, S.ego.speed + accel * DT);
  if (sm.cmdVelSafe === 0 && S.ego.speed < 0.05) S.ego.speed = 0;
  S.ego.heading += (S.ego.speed / VEHICLE.wheelbaseM) * Math.tan(control.steeringAngle) * DT;
  S.ego.x += Math.cos(S.ego.heading) * S.ego.speed * DT;
  S.ego.y += Math.sin(S.ego.heading) * S.ego.speed * DT;

  updateMetrics(control, sm, requested.totalA, iPack, batt);
  S.history.push({
    t: S.t,
    cmdRaw: control.cmdVelRaw,
    cmdSafe: sm.cmdVelSafe,
    speed: S.ego.speed,
    vTerm: batt.vTerm,
    ocv: batt.ocv,
    iPack,
    iReq: requested.totalA,
    socPct: batt.socPct,
    tempC: batt.tempC,
    trackErr: control.trackingErrorM,
    latAccelG: control.latAccelMps2 / G,
    state: sm.state,
    derate: sm.derateFactor,
    yieldActive: control.yieldActive ? 1 : 0,
  });
  if (S.history.length > 20000) S.history.shift();

  S.t += DT;
  S.step += 1;
}

function updateMetrics(control, sm, iReq, iPack, batt) {
  const m = S.metrics;
  m.maxCurrentA = Math.max(m.maxCurrentA, iPack);
  m.maxRequestedA = Math.max(m.maxRequestedA, iReq);
  m.minVoltageV = Math.min(m.minVoltageV, batt.vTerm);
  m.maxTrackingM = Math.max(m.maxTrackingM, control.trackingErrorM);
  m.statesSeen.add(sm.state);

  if (control.yieldActive) m.yieldSeen = true;
  if (m.yieldSeen && S.ego.speed < 0.3 && sm.state !== BMS_STATES.SAFE_STOP &&
      sm.state !== BMS_STATES.FAULT_LATCHED) m.yieldStopped = true;
  if (m.yieldStopped && !control.yieldActive && S.ego.speed > 2) {
    if (!m.restarted) setCallout('CLEAR · restarting', '#3fb68b');
    m.restarted = true;
  }

  if (iReq > 22 && m.overloadAt === null) m.overloadAt = S.t;
  if (m.overloadAt !== null && sm.state === BMS_STATES.SAFE_STOP && m.safeStopAt === null) {
    m.safeStopAt = S.t;
    m.safeStopDelayS = S.t - m.overloadAt;
  }
  if (sm.state === BMS_STATES.SAFE_STOP && sm.cmdVelSafe === 0) m.cmdZeroInStop = true;

  if (sm.watchdogTripped && m.watchdogTripDelayS === null && m.watchdogDropAt !== null) {
    m.watchdogTripDelayS = S.t - m.watchdogDropAt;
  }
  if (sm.watchdogTripped && sm.cmdVelSafe === 0) m.cmdZeroInWatchdog = true;

  if (m.faultClearedAt !== null && sm.state === BMS_STATES.FAULT_LATCHED) {
    m.latchPersistedS = S.t - m.faultClearedAt;
  }
}

/* ============================ assertions ============================ */

function assertionLines() {
  const m = S.metrics;
  const ok = (cond) => (cond ? 'ok' : null);
  const lines = {
    urban: [
      [ok(m.yieldSeen), `yield zone triggered by obstacle: ${m.yieldSeen ? 'yes' : 'waiting'}`],
      [ok(m.yieldStopped), `ego stopped/slowed for obstacle: ${m.yieldStopped ? 'yes' : 'waiting'}`],
      [ok(m.restarted), `ego restarted after clear: ${m.restarted ? 'yes' : 'waiting'}`],
      [m.maxCurrentA <= 15.2 ? 'ok' : 'bad', `max pack current ${fmt(m.maxCurrentA)} A <= 15 A limit`],
      [m.maxTrackingM < 2 ? 'ok' : 'bad', `max tracking error ${m.maxTrackingM.toFixed(2)} m < 2 m`],
      [m.minVoltageV > 19.2 ? 'ok' : 'bad', `min pack voltage ${fmt(m.minVoltageV)} V > 19.2 V cutoff`],
    ],
    incline: [
      [ok(m.overloadAt !== null), `overload requested: max ${fmt(m.maxRequestedA)} A (severe > 22 A)`],
      [ok(m.safeStopDelayS !== null && m.safeStopDelayS <= 0.05),
        `SAFE_STOP override delay: ${m.safeStopDelayS === null ? 'waiting' : `${(m.safeStopDelayS * 1000).toFixed(0)} ms`} (<= 50 ms)`],
      [ok(m.cmdZeroInStop), `cmd_vel_safe forced to 0 in SAFE_STOP: ${m.cmdZeroInStop ? 'yes' : 'waiting'}`],
      [m.maxCurrentA <= 15.2 ? 'ok' : 'bad', `actual current clamped: max ${fmt(m.maxCurrentA)} A <= 15 A`],
    ],
    watchdog: [
      [ok(m.watchdogDropAt !== null), 'drive commands dropped (script at t = 2 s)'],
      [ok(m.watchdogTripDelayS !== null && m.watchdogTripDelayS > 0.5 && m.watchdogTripDelayS <= 0.55),
        `watchdog trip delay: ${m.watchdogTripDelayS === null ? 'waiting' : `${(m.watchdogTripDelayS * 1000).toFixed(0)} ms`} (500-550 ms)`],
      [ok(m.cmdZeroInWatchdog), `cmd_vel_safe = 0 while watchdog tripped: ${m.cmdZeroInWatchdog ? 'yes' : 'waiting'}`],
      [ok(m.restarted || S.ego.speed > 2), 'ego resumes when commands return'],
    ],
    fault: [
      [ok(m.faultInjectedAt !== null), 'cell fault injected (script at t = 2 s)'],
      [ok(m.faultClearedAt !== null), 'raw fault input cleared (script at t = 4 s)'],
      [ok(m.latchPersistedS >= 1),
        `FAULT_LATCHED persisted after clear: ${m.latchPersistedS.toFixed(1)} s (>= 1 s)`],
      [ok(m.latchResetOk), `explicit Reset Fault Latch clears it: ${m.latchResetOk ? 'done' : 'press the button'}`],
    ],
    free: [
      [m.maxCurrentA <= 15.2 ? 'ok' : 'bad', `max pack current ${fmt(m.maxCurrentA)} A <= 15 A`],
      [m.minVoltageV > 19.2 ? 'ok' : 'bad', `min pack voltage ${fmt(m.minVoltageV)} V > 19.2 V`],
      [null, `states visited: ${[...m.statesSeen].join(', ') || 'none yet'}`],
    ],
  };
  return lines[S.scenario] ?? lines.free;
}

function evaluateResult() {
  const m = S.metrics;
  const hardFail = m.maxCurrentA > 15.6;
  let pass = false;
  if (S.scenario === 'urban') {
    pass = m.yieldSeen && m.yieldStopped && m.restarted &&
      m.maxCurrentA <= 15.2 && m.maxTrackingM < 2 && m.minVoltageV > 19.2;
  } else if (S.scenario === 'incline') {
    pass = m.safeStopDelayS !== null && m.safeStopDelayS <= 0.05 &&
      m.cmdZeroInStop && m.maxCurrentA <= 15.2;
  } else if (S.scenario === 'watchdog') {
    pass = m.watchdogTripDelayS !== null && m.watchdogTripDelayS > 0.5 &&
      m.watchdogTripDelayS <= 0.55 && m.cmdZeroInWatchdog;
  } else if (S.scenario === 'fault') {
    pass = m.latchPersistedS >= 1;
  }
  if (S.scenario in S.results) {
    S.results[S.scenario] = hardFail ? 'FAIL' : pass ? 'PASS' : 'PENDING';
  }
}

function fmt(v) {
  return Number.isFinite(v) ? v.toFixed(1) : '--';
}

function updateScorecard() {
  evaluateResult();
  const body = $('scorecardBody');
  body.innerHTML = Object.entries(SCENARIO_LABELS).map(([key, label]) => {
    const r = S.results[key];
    return `<tr class="${key === S.scenario ? 'active' : ''}"><td>${label}</td>` +
      `<td class="result ${r.toLowerCase()}">${r}</td></tr>`;
  }).join('');
  const lastFault = S.faultEvents[S.faultEvents.length - 1];
  const faultLine = lastFault
    ? [['', `Last fault event: ${lastFault.triggerSource} at t=${lastFault.tTriggerS}s -> ` +
       `${lastFault.stateAfter} in ${lastFault.timeToMitigationMs} ms; cmd ` +
       `${lastFault.cmdVelRequestedMps} -> ${lastFault.cmdVelClampedMps} m/s; release: ` +
       `${lastFault.latchReleaseCondition}.`]]
    : [];
  $('assertionDetails').innerHTML = [...assertionLines(), ...faultLine]
    .map(([cls, text]) => `<li class="${cls ?? ''}">${cls === 'ok' ? 'PASS' : cls === 'bad' ? 'FAIL' : '....'} ${text}</li>`)
    .join('');
}

/* ============================ rendering ============================ */

function predictedTrajectory() {
  const pts = [];
  let { x, y, heading } = S.ego;
  const steer = S.lastControl?.steeringAngle ?? 0;
  const v = Math.max(S.ego.speed, (S.lastSm?.cmdVelSafe ?? 0) * 0.7);
  for (let i = 0; i <= 20; i++) {
    pts.push({ x, y });
    const dt = 0.15;
    heading += (v / VEHICLE.wheelbaseM) * Math.tan(steer) * dt;
    x += Math.cos(heading) * v * dt;
    y += Math.sin(heading) * v * dt;
  }
  return pts;
}

function drawCharts() {
  const h = S.history;
  const windowS = 30;
  drawOscilloscope($('chartSpeed'), h, {
    title: 'Speed', unit: ' m/s', yMin: 0, yMax: 6, windowS, decimals: 1,
    series: [
      { key: 'cmdRaw', label: 'cmd_vel_raw', color: '#9aa4ad', dashed: true },
      { key: 'cmdSafe', label: 'cmd_vel_safe', color: '#3fb68b' },
      { key: 'speed', label: 'actual', color: '#6cb2d6' },
    ],
  });
  drawOscilloscope($('chartVoltage'), h, {
    title: 'Pack Voltage', unit: ' V', yMin: 18, yMax: 28, windowS, decimals: 1,
    series: [
      { key: 'vTerm', label: 'V_term', color: '#d9c24a' },
      { key: 'ocv', label: 'OCV', color: '#9aa4ad', dashed: true },
    ],
    limits: [{ value: 19.2, label: '19.2 V cutoff', color: '#e5484d' }],
  });
  drawOscilloscope($('chartCurrent'), h, {
    title: 'Pack Current', unit: ' A', yMin: -10, yMax: 18, windowS, decimals: 1,
    series: [
      { key: 'iPack', label: 'I_pack', color: '#e08a3c' },
      { key: 'iReq', label: 'I_requested', color: '#9aa4ad', dashed: true },
    ],
    limits: [{ value: 15, label: '15.0 A limit', color: '#e5484d' }],
  });
  if (S.chart4Mode === 'track') {
    drawOscilloscope($('chartAux'), h, {
      title: 'Tracking / Lat Accel', unit: '', yMin: -0.4, yMax: 1.6, windowS, decimals: 2,
      series: [
        { key: 'trackErr', label: 'track err m', color: '#a58fc0' },
        { key: 'latAccelG', label: 'lat accel g', color: '#6cb2d6' },
      ],
    });
  } else {
    drawOscilloscope($('chartAux'), h, {
      title: 'Pack Temp / SoC', unit: '', yMin: 0, yMax: 100, windowS, decimals: 0,
      series: [
        { key: 'tempC', label: 'temp C', color: '#d96c47' },
        { key: 'socPct', label: 'SoC %', color: '#3fb68b' },
      ],
      limits: [{ value: 60, label: '60 C stop', color: '#e5484d' }],
    });
  }
}

function drawScene() {
  renderer.draw({
    ego: S.ego,
    egoPath: S.egoPath,
    obstacles: S.followers.map((f, i) => ({
      x: f.pose.x, y: f.pose.y, heading: f.pose.heading,
      pathPoints: S.obstaclePaths[i],
      label: `OBS ${i + 1}`,
    })),
    injectedObstacle: S.injectedObstacle,
    predicted: predictedTrajectory(),
    yieldActive: Boolean(S.lastControl?.yieldActive),
    editor: S.editor,
    demoMode: S.demoMode,
    simTime: S.t,
    speedMultiplier: S.speedMultiplier,
    callout: S.callout && S.t - S.callout.at < 3
      ? { text: S.callout.text, color: S.callout.color, age: S.t - S.callout.at }
      : null,
  });
  drawCharts();
}

let lastDomUpdate = 0;
function updateDom(nowMs) {
  if (nowMs - lastDomUpdate < 100) return;
  lastDomUpdate = nowMs;
  const mm = String(Math.floor(S.t / 60)).padStart(2, '0');
  const ss = String(Math.floor(S.t % 60)).padStart(2, '0');
  $('simClock').textContent = `${mm}:${ss}`;
  $('stepCounter').textContent = String(S.step);
  const state = S.lastSm?.state ?? BMS_STATES.NOMINAL;
  const badge = $('stateBadge');
  badge.textContent = state;
  badge.style.color = stateColor(state);
  badge.style.borderColor = stateColor(state);
  $('stateReason').textContent =
    `${S.lastSm?.reason ?? 'all limits satisfied'} | controller: ${S.lastControl?.reason ?? 'cruise'}`;
  $('kpiSpeed').textContent = `${S.ego.speed.toFixed(1)} m/s`;
  $('kpiVoltage').textContent = `${S.battery.vTerm.toFixed(2)} V`;
  $('kpiCurrent').textContent = `${S.battery.currentA.toFixed(1)} A`;
  $('kpiSocTemp').textContent =
    `${(S.battery.soc * 100).toFixed(0)}% / ${S.battery.tempC.toFixed(0)} C`;
  $('kpiTrack').textContent = `${(S.lastControl?.trackingErrorM ?? 0).toFixed(2)} m`;
  $('kpiDerate').textContent = (S.lastSm?.derateFactor ?? 1).toFixed(2);
  $('fpsReadout').textContent = `${fpsEma.toFixed(0)} FPS render / 50 Hz physics`;
  if (S.editor.enabled) {
    const cal = renderer.calibration();
    if (cal) {
      $('calibrationReadout').textContent =
        `Scale: ${cal.metersPerPixel.toFixed(3)} m/px · ${cal.pxPerMeter.toFixed(1)} px/m · ` +
        `3.6 m lane = ${cal.laneWidthPx.toFixed(0)} px · world ${cal.worldWidthM}x${cal.worldHeightM} m`;
    }
  }
  updateScorecard();
}

/* ============================ main loop ============================ */

let lastFrameMs = null;
let accumulator = 0;
let fpsEma = 60;

function frame(nowMs) {
  requestAnimationFrame(frame);
  if (lastFrameMs === null) lastFrameMs = nowMs;
  // Clamp before the accumulator: background-tab deltas must not spiral
  // the 50 Hz loop or fast-forward the vehicle (see clampFrameDt tests).
  const frameDt = clampFrameDt((nowMs - lastFrameMs) / 1000);
  lastFrameMs = nowMs;
  if (frameDt > 0) fpsEma = fpsEma * 0.92 + (1 / frameDt) * 0.08;

  if (S.running) {
    accumulator += frameDt * S.speedMultiplier;
    let guard = 0;
    while (accumulator >= DT && guard < 40) {
      physicsStep();
      accumulator -= DT;
      guard += 1;
    }
    if (guard >= 40) accumulator = 0; // tab was asleep; do not spiral
  }
  drawScene();
  updateDom(nowMs);
}

/* ============================ export ============================ */

function download(filename, text, type) {
  const blob = new Blob([text], { type });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.click();
  URL.revokeObjectURL(url);
}

function exportCsv() {
  const cols = ['t', 'state', 'cmdRaw', 'cmdSafe', 'speed', 'vTerm', 'ocv',
    'iPack', 'iReq', 'socPct', 'tempC', 'trackErr', 'latAccelG', 'derate', 'yieldActive'];
  const rows = S.history.map((r) =>
    cols.map((c) => (typeof r[c] === 'number' ? r[c].toFixed(4) : r[c])).join(','));
  download('vcu_bms_telemetry.csv', [cols.join(','), ...rows].join('\n'), 'text/csv');
  setStatus(`Exported ${S.history.length} telemetry rows to CSV.`);
}

function currentScenarioJson() {
  return {
    name: 'Custom scenario exported from autonomous-vcu-bms-sim',
    world: S.scenarioData.world,
    ego: {
      cruiseSpeedMps: S.scenarioData.ego.cruiseSpeedMps,
      start: S.scenarioData.ego.start,
      waypoints: S.egoPath,
    },
    obstacles: S.scenarioData.obstacles.map((o, i) => ({
      id: o.id, speedMps: o.speedMps, startDistanceM: o.startDistanceM ?? 0,
      radiusM: o.radiusM ?? 1.6, waypoints: S.obstaclePaths[i],
    })),
    calibration: {
      worldWidthM: S.scenarioData.world.widthM,
      worldHeightM: S.scenarioData.world.heightM,
      laneWidthReferenceM: 3.6,
      note: 'World size set from the map scale bar; waypoints are metres.',
    },
    environment: {
      gradePct: Number($('gradeSlider').value),
      auxLoadA: Number($('auxSlider').value),
      initialSocPct: Number($('socSlider').value),
      initialTempC: Number($('tempSlider').value),
    },
  };
}

function exportJson() {
  download('vcu_bms_telemetry.json', JSON.stringify({
    exportedAt: new Date().toISOString(),
    scenario: S.scenario,
    results: S.results,
    metrics: { ...S.metrics, statesSeen: [...S.metrics.statesSeen] },
    faultInjectionSummary: S.faultEvents,
    scenarioDefinition: currentScenarioJson(),
    telemetry: S.history,
  }, null, 2), 'application/json');
  setStatus(`Exported telemetry JSON (${S.history.length} rows, scorecard, ${S.faultEvents.length} fault events, scenario).`);
}

/* ============================ UI bindings ============================ */

function syncSliderLabels() {
  $('socVal').textContent = `${$('socSlider').value}%`;
  $('gradeVal').textContent = `${$('gradeSlider').value}%`;
  $('auxVal').textContent = `${Number($('auxSlider').value).toFixed(1)} A`;
  $('tempVal').textContent = `${$('tempSlider').value} C`;
}

function bindUi() {
  $('btnPlayPause').addEventListener('click', () => {
    S.running = !S.running;
    $('btnPlayPause').textContent = S.running ? 'Pause' : 'Play';
  });
  $('btnReset').addEventListener('click', () => resetSim('Simulation reset.'));
  $('btnStepTick').addEventListener('click', () => {
    // Pause-frame inspection: advance exactly one 50 Hz tick.
    S.running = false;
    $('btnPlayPause').textContent = 'Play';
    physicsStep();
    drawScene();
    setStatus(`Stepped one tick: t = ${S.t.toFixed(2)} s, step ${S.step}.`);
  });
  $('scenarioSelect').addEventListener('change', async (e) => {
    S.scenario = e.target.value;
    if (S.scenario === 'uwindsor') {
      try {
        const res = await fetch('./data/uwindsor_loop.json');
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        S.scenarioData = await res.json();
        S.egoPath = S.scenarioData.ego.waypoints.map((pt) => ({ ...pt }));
        S.obstaclePaths = S.scenarioData.obstacles.map((o) => o.waypoints.map((pt) => ({ ...pt })));
        renderer.world = S.scenarioData.world;
        applyScenarioPreset('free');
        resetSim('UWindsor loop template loaded. Drop your campus map.png, set world W/H from the scale bar, then trace the real centrelines in the Waypoint Editor.');
        return;
      } catch {
        setStatus('Could not load data/uwindsor_loop.json; keeping the current scenario.');
        return;
      }
    }
    if (S.defaultData && S.scenarioData !== S.defaultData) {
      S.scenarioData = S.defaultData;
      S.egoPath = S.scenarioData.ego.waypoints.map((pt) => ({ ...pt }));
      S.obstaclePaths = S.scenarioData.obstacles.map((o) => o.waypoints.map((pt) => ({ ...pt })));
      renderer.world = S.scenarioData.world;
    }
    applyScenarioPreset(S.scenario);
    resetSim(`Scenario loaded: ${e.target.selectedOptions[0].text}.`);
  });
  $('speedSelect').addEventListener('change', (e) => {
    S.speedMultiplier = Number(e.target.value);
  });
  $('socSlider').addEventListener('input', () => {
    syncSliderLabels();
    S.battery.soc = Number($('socSlider').value) / 100;
    S.battery.vTerm = S.battery.ocv() - S.battery.v1;
  });
  $('tempSlider').addEventListener('input', () => {
    syncSliderLabels();
    S.battery.tempC = Number($('tempSlider').value);
  });
  $('gradeSlider').addEventListener('input', syncSliderLabels);
  $('auxSlider').addEventListener('input', syncSliderLabels);

  $('btnInjectObstacle').addEventListener('click', () => injectObstacleStop(6));
  $('btnDropCommand').addEventListener('click', () => dropCommands(1.4));
  $('btnInjectFault').addEventListener('click', () => injectCellFault(2.5));
  $('btnResetFault').addEventListener('click', () => {
    if (S.sm.resetFaultLatch()) {
      S.faultEvents.push({
        triggerSource: 'operator reset', tTriggerS: Number(S.t.toFixed(3)),
        stateAfter: 'NOMINAL (next tick)', timeToMitigationMs: 0,
        latchReleaseCondition: 'explicit Reset Fault Latch with raw input clear',
      });
      S.metrics.latchResetOk = true;
      setStatus('Fault latch reset by operator. State machine returns to normal priority evaluation.');
    } else {
      setStatus('Reset refused: raw cell-fault input is still active. Wait for it to clear, then reset the latch.');
    }
  });
  $('btnExportCsv').addEventListener('click', exportCsv);
  $('btnExportJson').addEventListener('click', exportJson);
  $('btnChartToggle').addEventListener('click', () => {
    S.chart4Mode = S.chart4Mode === 'track' ? 'thermal' : 'track';
    $('btnChartToggle').textContent = S.chart4Mode === 'track'
      ? 'Chart 4: Tracking / Lat Accel (click for Temp / SoC)'
      : 'Chart 4: Temp / SoC (click for Tracking / Lat Accel)';
  });

  $('btnDemoMode').addEventListener('click', () => {
    S.demoMode = !S.demoMode;
    document.body.classList.toggle('demo-mode', S.demoMode);
    $('btnDemoMode').setAttribute('aria-pressed', String(S.demoMode));
    setStatus(S.demoMode
      ? 'Demo / Record Mode on: debug chrome hidden, compact legend + clock on the map.'
      : 'Demo / Record Mode off.');
  });
  $('btnApplyCalibration').addEventListener('click', () => {
    const newW = clamp(Number($('worldWidthInput').value) || 0, 20, 2000);
    const newH = clamp(Number($('worldHeightInput').value) || 0, 20, 2000);
    const old = S.scenarioData.world;
    const sx = newW / old.widthM;
    const sy = newH / old.heightM;
    const scalePts = (pts) => pts.forEach((pt) => { pt.x *= sx; pt.y *= sy; });
    scalePts(S.egoPath);
    S.obstaclePaths.forEach(scalePts);
    S.ego.x *= sx;
    S.ego.y *= sy;
    S.scenarioData.world = { widthM: newW, heightM: newH };
    renderer.world = S.scenarioData.world;
    S.controller.setWaypoints(S.egoPath);
    S.followers.forEach((f, i) => f.setWaypoints(S.obstaclePaths[i]));
    setStatus(`Calibration applied: world is now ${newW} x ${newH} m; waypoints rescaled so speeds and yield distances stay real.`);
  });

  // Map image upload + drag/drop.
  const loadMapFile = (file) => {
    if (!file || !file.type.startsWith('image/')) return;
    const img = new Image();
    img.onload = () => {
      renderer.setMapImage(img);
      $('mapHint').textContent = `Custom satellite map loaded: ${file.name}. Use the Waypoint Editor to trace roads.`;
      setStatus('Satellite map loaded. Paths still overlay in world coordinates; trace them with the Waypoint Editor.');
    };
    img.src = URL.createObjectURL(file);
  };
  $('mapUpload').addEventListener('change', (e) => loadMapFile(e.target.files[0]));
  const panel = $('mapPanel');
  panel.addEventListener('dragover', (e) => { e.preventDefault(); panel.classList.add('drag-over'); });
  panel.addEventListener('dragleave', () => panel.classList.remove('drag-over'));
  panel.addEventListener('drop', (e) => {
    e.preventDefault();
    panel.classList.remove('drag-over');
    loadMapFile(e.dataTransfer.files[0]);
  });

  // Waypoint editor.
  $('btnEditor').addEventListener('click', () => {
    S.editor.enabled = !S.editor.enabled;
    $('btnEditor').setAttribute('aria-pressed', String(S.editor.enabled));
    $('editorBar').hidden = !S.editor.enabled;
    setStatus(S.editor.enabled
      ? 'Waypoint editor on: click the map to append points to the selected loop.'
      : 'Waypoint editor off.');
  });
  $('editorTarget').addEventListener('change', (e) => { S.editor.target = e.target.value; });

  const targetPath = () => {
    if (S.editor.target === 'ego') return S.egoPath;
    return S.obstaclePaths[Number(S.editor.target.replace('obstacle', ''))];
  };
  const applyPaths = () => {
    S.controller.setWaypoints(S.egoPath);
    S.followers.forEach((f, i) => f.setWaypoints(S.obstaclePaths[i]));
  };
  $('mapCanvas').addEventListener('click', (e) => {
    if (!S.editor.enabled) return;
    const rect = e.target.getBoundingClientRect();
    const pt = renderer.screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    pt.x = clamp(Math.round(pt.x * 10) / 10, 0, S.scenarioData.world.widthM);
    pt.y = clamp(Math.round(pt.y * 10) / 10, 0, S.scenarioData.world.heightM);
    targetPath().push(pt);
    applyPaths();
    setStatus(`Waypoint ${targetPath().length} added at (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}) m.`);
  });
  $('btnUndoPoint').addEventListener('click', () => {
    targetPath().pop();
    applyPaths();
  });
  $('btnClearPath').addEventListener('click', () => {
    targetPath().length = 0;
    applyPaths();
    setStatus('Selected path cleared. Click at least 2 points to define a new loop.');
  });
  $('btnRestorePaths').addEventListener('click', () => {
    S.egoPath = S.scenarioData.ego.waypoints.map((p) => ({ ...p }));
    S.obstaclePaths = S.scenarioData.obstacles.map((o) => o.waypoints.map((p) => ({ ...p })));
    applyPaths();
    setStatus('Default paths restored.');
  });
  $('btnExportScenario').addEventListener('click', () => {
    download('scenario.json', JSON.stringify(currentScenarioJson(), null, 2), 'application/json');
    setStatus('Scenario JSON exported. Replace data/default_scenario.json with it to make it the default.');
  });
}

/* ============================ boot ============================ */

/**
 * If a map.png sits next to index.html (committed to the repo), use it as
 * the satellite background. A HEAD request checks existence first so a
 * missing map produces no console error and the built-in aerial fallback
 * is used instead. Upload/drag-drop still overrides it at runtime.
 */
async function tryLoadBundledMap() {
  try {
    const res = await fetch('./map.png', { method: 'HEAD' });
    if (!res.ok) return;
    const img = new Image();
    img.onload = () => {
      renderer.setMapImage(img);
      $('mapHint').textContent = 'Bundled map.png loaded. Use the Waypoint Editor to trace roads.';
    };
    img.onerror = () => { /* keep the aerial fallback */ };
    img.src = './map.png';
  } catch {
    // file:// or offline: keep the built-in aerial fallback.
  }
}

async function boot() {
  try {
    const res = await fetch('./data/default_scenario.json');
    if (res.ok) S.scenarioData = await res.json();
  } catch {
    // file:// or offline: embedded fallback scenario is used.
  }
  tryLoadBundledMap();
  S.defaultData = S.scenarioData;
  renderer.world = S.scenarioData.world;
  S.egoPath = S.scenarioData.ego.waypoints.map((p) => ({ ...p }));
  S.obstaclePaths = S.scenarioData.obstacles.map((o) => o.waypoints.map((p) => ({ ...p })));
  bindUi();
  syncSliderLabels();
  applyScenarioPreset(S.scenario);
  resetSim('Urban Stop-and-Go running: a stopped obstacle is injected at t = 6 s. Watch the yield, the BMS state badge, and the scorecard.');
  requestAnimationFrame(frame);
}

boot();
