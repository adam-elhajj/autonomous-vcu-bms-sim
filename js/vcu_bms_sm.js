/**
 * vcu_bms_sm.js
 * ---------------------------------------------------------------------------
 * Deterministic 50 Hz (dt = 0.02 s) VCU / BMS safety state machine.
 *
 * States, highest priority first:
 *   FAULT_LATCHED   cell fault injected; persists until explicit reset
 *   SAFE_STOP       watchdog timeout, under-voltage, over-temperature,
 *                   or severe overload -> cmd_vel_safe = 0 immediately
 *   THERMAL_DERATE  pack hot -> speed scaled down
 *   CURRENT_LIMIT   requested current near the 15 A limit -> speed scaled
 *   VOLTAGE_DERATE  terminal voltage sagging toward the 19.2 V cutoff
 *   NOMINAL         full command authority
 *
 * Every derate uses hysteresis (separate enter/exit thresholds) so the
 * machine cannot chatter between states when a signal sits on a threshold.
 * The command watchdog trips when the age of the last fresh drive command
 * exceeds 500 ms; at dt = 0.02 s that is detected at 520 ms, inside the
 * required 500-550 ms window.
 *
 * Pure logic, no DOM: the same file runs in the browser and in Node tests.
 */

export const BMS_STATES = Object.freeze({
  NOMINAL: 'NOMINAL',
  VOLTAGE_DERATE: 'VOLTAGE_DERATE',
  CURRENT_LIMIT: 'CURRENT_LIMIT',
  THERMAL_DERATE: 'THERMAL_DERATE',
  SAFE_STOP: 'SAFE_STOP',
  FAULT_LATCHED: 'FAULT_LATCHED',
});

export const DEFAULT_SM_CONFIG = Object.freeze({
  dt: 0.02,                    // fixed step [s] -> 50 Hz
  vCutoff: 19.2,               // hard under-voltage cutoff [V]
  vDerateEnter: 21.6,          // enter VOLTAGE_DERATE below this [V]
  vDerateExit: 22.3,           // leave VOLTAGE_DERATE above this [V]
  vSafeStopExit: 19.9,         // under-voltage SAFE_STOP clears above this
  currentLimitA: 15.0,         // continuous pack current limit [A]
  currentLimitEnterA: 14.2,    // enter CURRENT_LIMIT above this [A]
  currentLimitExitA: 13.0,     // leave CURRENT_LIMIT below this [A]
  severeOverloadA: 22.0,       // above this: SAFE_STOP in the same tick [A]
  thermalDerateEnterC: 45,     // enter THERMAL_DERATE above this [deg C]
  thermalDerateExitC: 42,      // leave THERMAL_DERATE below this [deg C]
  thermalSafeStopC: 60,        // over-temperature SAFE_STOP [deg C]
  thermalSafeStopExitC: 55,    // ... clears below this [deg C]
  watchdogTimeoutS: 0.500,     // command watchdog [s]
  overloadCooldownS: 1.0,      // SAFE_STOP hold after a severe overload [s]
});

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const finiteOr = (v, fallback) => (Number.isFinite(v) ? v : fallback);

/** Hard cap on one rendered frame's contribution to the 50 Hz accumulator. */
export const MAX_FRAME_DT_S = 0.1;

/**
 * Clamp a requestAnimationFrame delta before it feeds the fixed-step
 * accumulator. A backgrounded tab can report multi-second deltas; without
 * this clamp the accumulator spirals through hundreds of catch-up ticks
 * (or, with a guard, silently fast-forwards). Negative deltas from clock
 * skew and non-finite values collapse to zero.
 */
export function clampFrameDt(frameDtS, maxS = MAX_FRAME_DT_S) {
  if (!Number.isFinite(frameDtS) || frameDtS <= 0) return 0;
  return Math.min(frameDtS, maxS);
}

export class VcuBmsStateMachine {
  constructor(config = {}) {
    this.cfg = { ...DEFAULT_SM_CONFIG, ...config };
    this.reset();
  }

  reset() {
    this.state = BMS_STATES.NOMINAL;
    this.reason = 'initialised';
    this.faultLatched = false;
    this.faultInputActive = false;
    // Hysteresis memory flags.
    this.inVoltageDerate = false;
    this.inCurrentLimit = false;
    this.inThermalDerate = false;
    this.inUndervoltageStop = false;
    this.inThermalStop = false;
    this.overloadCooldownUntil = -Infinity;
    this.watchdogTrippedAt = null;   // sim time of the current trip
    this.lastOutput = null;
    return this;
  }

  /** Inject (or clear) the raw cell-fault input. Latching is separate. */
  setCellFault(active) {
    this.faultInputActive = Boolean(active);
    if (active) this.faultLatched = true;
  }

  /**
   * Explicit operator reset of the fault latch. Refused while the raw
   * fault input is still active, so a reset can never mask a live fault.
   * @returns {boolean} true if the latch was cleared
   */
  resetFaultLatch() {
    if (this.faultInputActive) return false;
    this.faultLatched = false;
    return true;
  }

  /**
   * Advance one 50 Hz tick.
   * @param {object} input
   * @param {number} input.simTime      simulation clock [s]
   * @param {number} input.cmdVelRaw    unfiltered speed command [m/s]
   * @param {number} input.vTerm        pack terminal voltage [V]
   * @param {number} input.currentA     requested/measured pack current [A]
   * @param {number} input.tempC        pack temperature [deg C]
   * @param {number} input.commandAgeS  age of last fresh command [s]
   * @param {boolean} [input.cellFault] raw cell-fault input
   * @returns {{state, cmdVelSafe, derateFactor, currentLimitA, reason,
   *            watchdogTripped, faultLatched}}
   */
  step(input) {
    const c = this.cfg;
    const raw = input ?? {};
    // Invalid-telemetry guard: a NaN/Infinity sensor value must never read
    // as "all limits satisfied" (every NaN comparison is false, which
    // would otherwise fall through to NOMINAL with full authority).
    const telemetryValid =
      Number.isFinite(raw.vTerm) && Number.isFinite(raw.currentA ?? 0) &&
      Number.isFinite(raw.tempC ?? 25) && Number.isFinite(raw.cmdVelRaw ?? 0);
    const simTime = finiteOr(raw.simTime, 0);
    const cmdVelRaw = clamp(finiteOr(raw.cmdVelRaw, 0), 0, 30);
    const vTerm = finiteOr(raw.vTerm, 0);
    const currentA = clamp(finiteOr(raw.currentA, 0), -50, 200);
    const tempC = clamp(finiteOr(raw.tempC, 25), -60, 200);
    const commandAgeS = clamp(finiteOr(raw.commandAgeS, 0), 0, 3600);
    const cellFault = Boolean(raw.cellFault);

    if (cellFault) this.setCellFault(true);
    else this.faultInputActive = false;

    // ---- hysteresis flag updates -------------------------------------------
    if (vTerm < c.vDerateEnter) this.inVoltageDerate = true;
    else if (vTerm > c.vDerateExit) this.inVoltageDerate = false;

    if (currentA > c.currentLimitEnterA) this.inCurrentLimit = true;
    else if (currentA < c.currentLimitExitA) this.inCurrentLimit = false;

    if (tempC > c.thermalDerateEnterC) this.inThermalDerate = true;
    else if (tempC < c.thermalDerateExitC) this.inThermalDerate = false;

    if (vTerm <= c.vCutoff) this.inUndervoltageStop = true;
    else if (vTerm > c.vSafeStopExit) this.inUndervoltageStop = false;

    if (tempC >= c.thermalSafeStopC) this.inThermalStop = true;
    else if (tempC < c.thermalSafeStopExitC) this.inThermalStop = false;

    // Severe overload: stop in this same tick (20 ms < 50 ms requirement)
    // and hold the stop for a cooldown so the drive cannot bang on/off.
    if (currentA > c.severeOverloadA) {
      this.overloadCooldownUntil = simTime + c.overloadCooldownS;
    }
    const overloadStop = simTime < this.overloadCooldownUntil;

    // Epsilon guards float accumulation so an age of exactly 500 ms does
    // not trip; the first tick past it (520 ms at 50 Hz) does.
    const watchdogTripped = commandAgeS > c.watchdogTimeoutS + 1e-9;
    if (watchdogTripped && this.watchdogTrippedAt === null) {
      this.watchdogTrippedAt = simTime;
    }
    if (!watchdogTripped) this.watchdogTrippedAt = null;

    // ---- derate factors (1 = no derate) -------------------------------------
    // Voltage: linear ramp from full authority at the enter threshold to
    // 15 % authority at the cutoff, so the vehicle slows before it stops.
    const voltageFactor = this.inVoltageDerate
      ? clamp(0.15 + 0.85 * ((vTerm - c.vCutoff) / (c.vDerateEnter - c.vCutoff)), 0.15, 1)
      : 1;
    // Current: scale the command by limit/requested so the resulting draw
    // lands on the 15 A limit instead of above it.
    const currentFactor = this.inCurrentLimit
      ? clamp(c.currentLimitA / Math.max(currentA, 0.1), 0.25, 0.92)
      : 1;
    // Thermal: linear ramp 45 C -> 60 C down to 20 % authority.
    const thermalFactor = this.inThermalDerate
      ? clamp(1 - 0.8 * ((tempC - c.thermalDerateEnterC) /
          (c.thermalSafeStopC - c.thermalDerateEnterC)), 0.2, 1)
      : 1;

    // ---- state selection by priority ---------------------------------------
    let state;
    let reason;
    let factor = Math.min(voltageFactor, currentFactor, thermalFactor);

    if (this.faultLatched) {
      state = BMS_STATES.FAULT_LATCHED;
      reason = this.faultInputActive
        ? 'cell fault active, latched'
        : 'cell fault cleared but latch held until explicit reset';
      factor = 0;
    } else if (!telemetryValid || watchdogTripped || this.inUndervoltageStop ||
               this.inThermalStop || overloadStop) {
      state = BMS_STATES.SAFE_STOP;
      reason = !telemetryValid
        ? 'invalid telemetry (non-finite sensor/command value), fail-safe stop'
        : watchdogTripped
        ? `command watchdog timeout (${(commandAgeS * 1000).toFixed(0)} ms > 500 ms)`
        : this.inUndervoltageStop
          ? `pack voltage ${vTerm.toFixed(2)} V at/below ${c.vCutoff} V cutoff`
          : this.inThermalStop
            ? `pack temperature ${tempC.toFixed(1)} C at/above ${c.thermalSafeStopC} C`
            : `severe overload ${currentA.toFixed(1)} A > ${c.severeOverloadA} A, cooldown hold`;
      factor = 0;
    } else if (this.inThermalDerate) {
      state = BMS_STATES.THERMAL_DERATE;
      reason = `pack ${tempC.toFixed(1)} C above ${c.thermalDerateEnterC} C derate threshold`;
    } else if (this.inCurrentLimit) {
      state = BMS_STATES.CURRENT_LIMIT;
      reason = `requested ${currentA.toFixed(1)} A above ${c.currentLimitEnterA} A, clamping to ${c.currentLimitA} A`;
    } else if (this.inVoltageDerate) {
      state = BMS_STATES.VOLTAGE_DERATE;
      reason = `pack voltage ${vTerm.toFixed(2)} V below ${c.vDerateEnter} V derate threshold`;
    } else {
      state = BMS_STATES.NOMINAL;
      reason = 'all limits satisfied';
      factor = 1;
    }

    this.state = state;
    this.reason = reason;

    const output = {
      state,
      reason,
      derateFactor: factor,
      cmdVelSafe: cmdVelRaw * factor,
      // The pack current ceiling the plant must respect this tick. Derates
      // pull the ceiling down with the speed authority.
      currentLimitA: state === BMS_STATES.SAFE_STOP || state === BMS_STATES.FAULT_LATCHED
        ? 0
        : c.currentLimitA * Math.min(1, Math.max(factor, 0.35)),
      watchdogTripped,
      faultLatched: this.faultLatched,
    };
    this.lastOutput = output;
    return output;
  }
}
