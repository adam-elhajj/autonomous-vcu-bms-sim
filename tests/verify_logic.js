/**
 * tests/verify_logic.js
 * ---------------------------------------------------------------------------
 * Headless unit / regression tests for the simulation logic. The browser
 * and Node import the exact same ES modules, so a green run here means
 * the logic shipped to GitHub Pages is the logic that was tested.
 *
 * Run:  node tests/verify_logic.js
 * Exit code 0 = all checks passed, 1 = at least one failure.
 *
 * Required coverage:
 *   1. Voltage sag and RC rebound under load bursts (Thevenin ECM)
 *   2. Current clamping and SAFE_STOP override within 50 ms on overload
 *   3. Watchdog timeout triggering SAFE_STOP between 500-550 ms
 *   4. FAULT_LATCHED persisting after the fault clears until explicit reset
 * Plus: regen charging, thermal model, hysteresis (no state chatter),
 * pure-pursuit tracking, yield-zone obstacle stopping/restart, and the
 * safety-integrity audit regressions (frame-delta clamping, invalid
 * telemetry fail-safe, SoC/voltage bounds, fault+watchdog contention).
 */

import { BatteryModel } from '../js/battery_model.js';
import { VcuBmsStateMachine, BMS_STATES, clampFrameDt, MAX_FRAME_DT_S } from '../js/vcu_bms_sm.js';
import { PurePursuitController } from '../js/controller.js';

const DT = 0.02;
let passed = 0;
let failed = 0;

function check(name, condition, detail = '') {
  if (condition) {
    passed += 1;
    console.log(`  PASS  ${name}${detail ? `  (${detail})` : ''}`);
  } else {
    failed += 1;
    console.log(`  FAIL  ${name}${detail ? `  (${detail})` : ''}`);
  }
}

function section(title) {
  console.log(`\n${title}`);
}

/* ------------------------------------------------------------------ */
section('1. Battery ECM: voltage sag, RC rebound, Coulomb counting, regen');
{
  const batt = new BatteryModel({}, { soc: 0.82, tempC: 31 });
  const vRest0 = batt.vTerm;
  const ocv0 = batt.ocv();

  // 12 A load burst for 10 s.
  let snap;
  for (let i = 0; i < 10 / DT; i++) snap = batt.step(12, DT);
  check('terminal voltage sags under 12 A load', snap.vTerm < ocv0 - 1.0,
    `OCV ${ocv0.toFixed(2)} V -> V_term ${snap.vTerm.toFixed(2)} V`);
  check('RC polarisation voltage built up', snap.v1 > 0.1,
    `V1 = ${snap.v1.toFixed(3)} V`);
  check('SoC fell under discharge (Coulomb counting)', snap.soc < 0.82,
    `SoC ${(snap.soc * 100).toFixed(2)} %`);
  const vLoaded = snap.vTerm;

  // Load removed: instant ohmic rebound, then slow RC rebound toward OCV.
  snap = batt.step(0, DT);
  check('instant rebound when load removed (I*R0 term vanishes)',
    snap.vTerm > vLoaded + 0.8, `V_term ${snap.vTerm.toFixed(2)} V`);
  const vReboundStart = snap.vTerm;
  for (let i = 0; i < 60 / DT; i++) snap = batt.step(0, DT);
  check('RC branch relaxes toward OCV over ~tau = 40 s',
    snap.vTerm > vReboundStart && Math.abs(snap.vTerm - snap.ocv) < 0.15,
    `V_term ${snap.vTerm.toFixed(2)} V, OCV ${snap.ocv.toFixed(2)} V`);
  check('rest voltage below initial rest voltage (charge was spent)',
    snap.vTerm < vRest0, `${vRest0.toFixed(2)} V -> ${snap.vTerm.toFixed(2)} V`);

  // Regenerative charging: negative current raises SoC and V_term > OCV.
  const socBefore = batt.soc;
  for (let i = 0; i < 20 / DT; i++) snap = batt.step(-6, DT);
  check('regen current charges the pack', snap.soc > socBefore,
    `SoC ${(socBefore * 100).toFixed(2)} % -> ${(snap.soc * 100).toFixed(2)} %`);
  check('V_term rises above OCV during regen', snap.vTerm > snap.ocv,
    `V_term ${snap.vTerm.toFixed(2)} V > OCV ${snap.ocv.toFixed(2)} V`);

  // Thermal: sustained high current heats the pack.
  const hot = new BatteryModel({}, { soc: 0.9, tempC: 25 });
  for (let i = 0; i < 300 / DT; i++) snap = hot.step(15, DT);
  check('I^2R heating raises pack temperature', snap.tempC > 28,
    `25 C -> ${snap.tempC.toFixed(1)} C after 5 min at 15 A`);
}

/* ------------------------------------------------------------------ */
section('2. Current clamping + SAFE_STOP override within 50 ms on overload');
{
  const sm = new VcuBmsStateMachine();
  const base = { cmdVelRaw: 4, vTerm: 24.5, tempC: 30, commandAgeS: 0 };

  let out = sm.step({ ...base, simTime: 0, currentA: 6 });
  check('nominal load stays NOMINAL with full authority',
    out.state === BMS_STATES.NOMINAL && out.cmdVelSafe === 4);

  // 17 A requested: above the 15 A limit, below severe overload.
  out = sm.step({ ...base, simTime: DT, currentA: 17 });
  check('17 A request enters CURRENT_LIMIT', out.state === BMS_STATES.CURRENT_LIMIT);
  check('command scaled down to clamp current', out.cmdVelSafe < 4 && out.cmdVelSafe > 0,
    `cmd_vel_safe ${out.cmdVelSafe.toFixed(2)} m/s, factor ${out.derateFactor.toFixed(2)}`);
  check('current ceiling pulled to/below 15 A', out.currentLimitA <= 15,
    `ceiling ${out.currentLimitA.toFixed(1)} A`);

  // Severe overload (steep incline + aux load): stop in the same 20 ms tick.
  const tOverload = 2 * DT;
  out = sm.step({ ...base, simTime: tOverload, currentA: 26 });
  check('26 A overload triggers SAFE_STOP in the same tick (<= 50 ms)',
    out.state === BMS_STATES.SAFE_STOP && out.cmdVelSafe === 0,
    `detected at step dt = ${DT * 1000} ms`);
  out = sm.step({ ...base, simTime: tOverload + DT, currentA: 6 });
  check('SAFE_STOP holds through overload cooldown', out.state === BMS_STATES.SAFE_STOP);
  out = sm.step({ ...base, simTime: tOverload + 1.2, currentA: 6 });
  check('SAFE_STOP releases after cooldown with healthy inputs',
    out.state === BMS_STATES.NOMINAL, `state ${out.state}`);

  // Under-voltage: derate first, then hard stop at the 19.2 V cutoff.
  const sm2 = new VcuBmsStateMachine();
  out = sm2.step({ ...base, simTime: 0, currentA: 6, vTerm: 20.8 });
  check('sagging voltage enters VOLTAGE_DERATE',
    out.state === BMS_STATES.VOLTAGE_DERATE && out.cmdVelSafe < 4);
  out = sm2.step({ ...base, simTime: DT, currentA: 6, vTerm: 19.1 });
  check('voltage at/below 19.2 V cutoff triggers SAFE_STOP',
    out.state === BMS_STATES.SAFE_STOP && out.cmdVelSafe === 0);

  // Hysteresis: recovering to 21.9 V (above enter 21.6, below exit 22.3)
  // must NOT flap back to NOMINAL.
  const sm3 = new VcuBmsStateMachine();
  sm3.step({ ...base, simTime: 0, currentA: 6, vTerm: 21.0 });
  out = sm3.step({ ...base, simTime: DT, currentA: 6, vTerm: 21.9 });
  check('voltage hysteresis holds derate between thresholds (no chatter)',
    out.state === BMS_STATES.VOLTAGE_DERATE);
  out = sm3.step({ ...base, simTime: 2 * DT, currentA: 6, vTerm: 22.6 });
  check('voltage above exit threshold returns to NOMINAL',
    out.state === BMS_STATES.NOMINAL);

  // Thermal derate + stop.
  const sm4 = new VcuBmsStateMachine();
  out = sm4.step({ ...base, simTime: 0, currentA: 6, tempC: 50 });
  check('50 C pack enters THERMAL_DERATE',
    out.state === BMS_STATES.THERMAL_DERATE && out.cmdVelSafe < 4);
  out = sm4.step({ ...base, simTime: DT, currentA: 6, tempC: 61 });
  check('61 C pack triggers SAFE_STOP', out.state === BMS_STATES.SAFE_STOP);
}

/* ------------------------------------------------------------------ */
section('3. Watchdog timeout: SAFE_STOP between 500-550 ms');
{
  const sm = new VcuBmsStateMachine();
  const base = { cmdVelRaw: 4, vTerm: 24.5, currentA: 6, tempC: 30 };
  // Fresh commands until t = 1.00 s, then commands stop arriving.
  let tripTime = null;
  let cmdZeroAtTrip = false;
  for (let step = 0; step <= 200; step++) {
    const t = step * DT;
    const commandAgeS = t <= 1.0 ? 0 : t - 1.0;
    const out = sm.step({ ...base, simTime: t, commandAgeS });
    if (out.watchdogTripped && tripTime === null) {
      tripTime = t;
      cmdZeroAtTrip = out.cmdVelSafe === 0 && out.state === BMS_STATES.SAFE_STOP;
    }
  }
  const delayMs = tripTime === null ? null : (tripTime - 1.0) * 1000;
  check('watchdog trips after commands stop', tripTime !== null);
  check('trip delay inside 500-550 ms window',
    delayMs !== null && delayMs > 500 && delayMs <= 550,
    `delay ${delayMs?.toFixed(0)} ms`);
  check('cmd_vel_safe = 0 and state SAFE_STOP at trip', cmdZeroAtTrip);

  // Commands resume: watchdog clears and normal operation returns.
  const out = sm.step({ ...base, simTime: 5, commandAgeS: 0 });
  check('fresh command clears watchdog stop', out.state === BMS_STATES.NOMINAL);
}

/* ------------------------------------------------------------------ */
section('4. FAULT_LATCHED persists until explicit reset');
{
  const sm = new VcuBmsStateMachine();
  const base = { cmdVelRaw: 4, vTerm: 24.5, currentA: 6, tempC: 30, commandAgeS: 0 };

  let out = sm.step({ ...base, simTime: 0, cellFault: true });
  check('cell fault enters FAULT_LATCHED with zero command',
    out.state === BMS_STATES.FAULT_LATCHED && out.cmdVelSafe === 0);
  check('reset refused while raw fault input still active',
    sm.resetFaultLatch() === false);

  // Fault input clears; latch must persist across many healthy ticks.
  let persisted = true;
  for (let i = 1; i <= 250; i++) {           // 5 s of healthy inputs
    out = sm.step({ ...base, simTime: i * DT, cellFault: false });
    if (out.state !== BMS_STATES.FAULT_LATCHED || out.cmdVelSafe !== 0) persisted = false;
  }
  check('FAULT_LATCHED persists 5 s after fault clears', persisted);

  check('explicit reset accepted once fault input is clear',
    sm.resetFaultLatch() === true);
  out = sm.step({ ...base, simTime: 6, cellFault: false });
  check('state returns to NOMINAL after explicit reset',
    out.state === BMS_STATES.NOMINAL && out.cmdVelSafe === 4);
}

/* ------------------------------------------------------------------ */
section('5. Pure-pursuit tracking and yield-zone obstacle behaviour');
{
  const loop = [
    { x: 15, y: 15 }, { x: 55, y: 12 }, { x: 95, y: 15 }, { x: 108, y: 32 },
    { x: 105, y: 58 }, { x: 80, y: 70 }, { x: 38, y: 70 }, { x: 14, y: 55 },
    { x: 12, y: 32 },
  ];
  const controller = new PurePursuitController(loop, { cruiseSpeedMps: 4.2 });
  const ego = { x: 15, y: 15, heading: 0.05, speed: 0 };
  let maxTrack = 0;
  let distance = 0;

  // Drive the full loop with a simple bicycle model, no obstacles.
  for (let i = 0; i < 90 / DT; i++) {
    const ctrl = controller.step(ego, ego.speed, []);
    maxTrack = Math.max(maxTrack, ctrl.trackingErrorM);
    const accel = Math.max(-2.4, Math.min(1.0, (ctrl.cmdVelRaw - ego.speed) * 0.9));
    ego.speed = Math.max(0, ego.speed + accel * DT);
    ego.heading += (ego.speed / 1.6) * Math.tan(ctrl.steeringAngle) * DT;
    ego.x += Math.cos(ego.heading) * ego.speed * DT;
    ego.y += Math.sin(ego.heading) * ego.speed * DT;
    distance += ego.speed * DT;
  }
  check('ego completes the loop (distance travelled > path length)',
    distance > controller.path.length,
    `${distance.toFixed(0)} m driven, loop ${controller.path.length.toFixed(0)} m`);
  check('tracking error stays bounded on the loop', maxTrack < 2.0,
    `max ${maxTrack.toFixed(2)} m`);

  // Stopped obstacle on the path ahead: command must ramp to zero.
  const ego2 = { x: 30, y: 13.6, heading: 0, speed: 4 };
  const stopped = [{ x: 44, y: 12.7, radius: 1.6 }];
  let ctrl = controller.step(ego2, ego2.speed, stopped);
  check('yield zone detects stopped obstacle ahead', ctrl.yieldActive === true,
    `gap ${ctrl.yieldGapM.toFixed(1)} m`);
  ego2.x = 40; ego2.speed = 1;
  ctrl = controller.step(ego2, ego2.speed, stopped);
  check('speed command ramps toward stop near obstacle', ctrl.cmdVelRaw < 1.0,
    `cmd_vel_raw ${ctrl.cmdVelRaw.toFixed(2)} m/s`);
  ctrl = controller.step(ego2, ego2.speed, []);
  check('command recovers when obstacle clears', ctrl.cmdVelRaw > 2.5 && !ctrl.yieldActive,
    `cmd_vel_raw ${ctrl.cmdVelRaw.toFixed(2)} m/s`);
}

/* ------------------------------------------------------------------ */
section('7. Safety integrity: frame clamp, invalid telemetry, contention');
{
  // Accumulator spiral guard: background-tab deltas clamp to the cap,
  // clock skew / non-finite deltas collapse to zero, normal frames pass.
  check('frame dt clamped after tab-switch pause',
    clampFrameDt(5.0) === MAX_FRAME_DT_S, `5 s -> ${clampFrameDt(5.0)} s`);
  check('negative frame dt (clock skew) collapses to zero',
    clampFrameDt(-0.5) === 0);
  check('non-finite frame dt collapses to zero',
    clampFrameDt(NaN) === 0 && clampFrameDt(Infinity) === 0);
  check('normal 60 FPS frame dt passes through',
    Math.abs(clampFrameDt(1 / 60) - 1 / 60) < 1e-12);

  // Invalid telemetry must fail safe, never fall through to NOMINAL
  // (NaN comparisons are all false, the classic silent-pass bug).
  const smNaN = new VcuBmsStateMachine();
  const outNaN = smNaN.step({ simTime: 0, cmdVelRaw: 4, vTerm: NaN,
    currentA: 5, tempC: 30, commandAgeS: 0 });
  check('NaN pack voltage forces SAFE_STOP with zero command',
    outNaN.state === BMS_STATES.SAFE_STOP && outNaN.cmdVelSafe === 0,
    outNaN.reason);
  const outNaNCmd = new VcuBmsStateMachine().step({ simTime: 0,
    cmdVelRaw: NaN, vTerm: 25, currentA: 5, tempC: 30, commandAgeS: 0 });
  check('NaN speed command forces SAFE_STOP, no NaN propagation',
    outNaNCmd.state === BMS_STATES.SAFE_STOP &&
    Number.isFinite(outNaNCmd.cmdVelSafe) && outNaNCmd.cmdVelSafe === 0);
  const outInf = new VcuBmsStateMachine().step({ simTime: 0, cmdVelRaw: 4,
    vTerm: Infinity, currentA: 5, tempC: 30, commandAgeS: 0 });
  check('infinite telemetry forces SAFE_STOP',
    outInf.state === BMS_STATES.SAFE_STOP && outInf.cmdVelSafe === 0);

  // Battery bounds: SoC hard-clamped both ends, NaN-safe reset, and a
  // corrupt mega-current cannot produce impossible voltage spikes.
  const battBounds = new BatteryModel({}, { soc: NaN, tempC: NaN });
  check('NaN initial SoC/temp reset to finite defaults',
    Number.isFinite(battBounds.soc) && Number.isFinite(battBounds.tempC));
  battBounds.reset({ soc: 0.001, tempC: 31 });
  let snapB;
  for (let i = 0; i < 500; i++) snapB = battBounds.step(15, DT);
  check('SoC never goes negative under sustained discharge',
    snapB.soc >= 0, `SoC ${(snapB.soc * 100).toFixed(3)} %`);
  battBounds.reset({ soc: 0.999, tempC: 31 });
  for (let i = 0; i < 500; i++) snapB = battBounds.step(-8, DT);
  check('SoC never exceeds 100 % under sustained regen',
    snapB.soc <= 1, `SoC ${(snapB.soc * 100).toFixed(3)} %`);
  snapB = battBounds.step(10000, DT);
  check('corrupt 10 kA command clamped, V_term stays physical',
    snapB.vTerm >= 0 && snapB.vTerm <= 32 && snapB.currentA <= 80,
    `V_term ${snapB.vTerm.toFixed(2)} V at clamped ${snapB.currentA} A`);

  // Controller: corrupt pose commands zero; yield never commands reverse.
  const ctrlGuard = new PurePursuitController(
    [{ x: 0, y: 0 }, { x: 50, y: 0 }, { x: 50, y: 30 }, { x: 0, y: 30 }]);
  const badPose = ctrlGuard.step({ x: NaN, y: 0, heading: 0 }, 3, []);
  check('NaN pose estimate commands zero speed',
    badPose.cmdVelRaw === 0, badPose.reason);
  const blocked = ctrlGuard.step({ x: 20, y: 0, heading: 0 }, 4,
    [{ x: 23, y: 0, radius: 1.6 }]);
  check('yield logic never commands reverse into a blocking vehicle',
    blocked.cmdVelRaw >= 0 && blocked.cmdVelRaw < 0.5,
    `cmd_vel_raw ${blocked.cmdVelRaw.toFixed(2)} m/s`);

  // Stop separation: the vehicle is drawn 4.4 m long, so stopping with
  // centres closer than that is a visual collision even if the logic
  // "stopped". Simulate the approach plant and measure centre distance.
  {
    const ctrlStop = new PurePursuitController(
      [{ x: 0, y: 0 }, { x: 80, y: 0 }, { x: 80, y: 30 }, { x: 0, y: 30 }]);
    const egoStop = { x: 10, y: 0, heading: 0, speed: 4.2 };
    const stoppedOb = [{ x: 44, y: 0, radius: 1.6, speedMps: 0 }];
    let minCentre = Infinity;
    for (let i = 0; i < 20 / DT; i++) {
      const c = ctrlStop.step(egoStop, egoStop.speed, stoppedOb);
      const accel = Math.min(1.0, Math.max(-2.4, (c.cmdVelRaw - egoStop.speed) * 0.9));
      egoStop.speed = Math.max(0, egoStop.speed + accel * DT);
      if (c.cmdVelRaw === 0 && egoStop.speed < 0.05) egoStop.speed = 0;
      egoStop.heading += (egoStop.speed / 1.6) * Math.tan(c.steeringAngle) * DT;
      egoStop.x += Math.cos(egoStop.heading) * egoStop.speed * DT;
      egoStop.y += Math.sin(egoStop.heading) * egoStop.speed * DT;
      minCentre = Math.min(minCentre, Math.hypot(egoStop.x - 44, egoStop.y));
    }
    check('ego stops clear of a stopped obstacle (no body overlap)',
      minCentre > 5.5 && egoStop.speed === 0,
      `min centre distance ${minCentre.toFixed(2)} m, vehicle length 4.4 m`);
    const cross = ctrlStop.step({ x: 30, y: 0, heading: 0 }, 4.2,
      [{ x: 44, y: -10, heading: Math.PI / 2, radius: 1.6, speedMps: 2.6 }]);
    check('predictive yield sees cross traffic before it enters the corridor',
      cross.yieldActive === true, `gap ${cross.yieldGapM.toFixed(1)} m`);
  }

  // Simultaneous fault + watchdog: latch has precedence, both force zero
  // torque, watchdog recovery alone cannot clear the latch, and explicit
  // reset is refused while the raw fault input is still active.
  const smBoth = new VcuBmsStateMachine();
  let outBoth = smBoth.step({ simTime: 10, cmdVelRaw: 4, vTerm: 25,
    currentA: 5, tempC: 30, commandAgeS: 0.6, cellFault: true });
  check('fault + watchdog contention: FAULT_LATCHED wins, zero command',
    outBoth.state === BMS_STATES.FAULT_LATCHED && outBoth.cmdVelSafe === 0 &&
    outBoth.watchdogTripped === true);
  check('latch reset refused while raw fault input active',
    smBoth.resetFaultLatch() === false && smBoth.faultLatched === true);
  outBoth = smBoth.step({ simTime: 10.02, cmdVelRaw: 4, vTerm: 25,
    currentA: 5, tempC: 30, commandAgeS: 0, cellFault: false });
  check('watchdog recovery does not clear the fault latch',
    outBoth.state === BMS_STATES.FAULT_LATCHED && outBoth.cmdVelSafe === 0);
  check('explicit reset clears latch once raw input is clear',
    smBoth.resetFaultLatch() === true);
  outBoth = smBoth.step({ simTime: 10.04, cmdVelRaw: 4, vTerm: 25,
    currentA: 5, tempC: 30, commandAgeS: 0, cellFault: false });
  check('full authority restored only after explicit latch reset',
    outBoth.state === BMS_STATES.NOMINAL && outBoth.cmdVelSafe === 4);
}

/* ------------------------------------------------------------------ */
console.log(`\n${passed} passed, ${failed} failed`);
process.exit(failed === 0 ? 0 : 1);
