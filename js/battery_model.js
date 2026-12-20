/**
 * battery_model.js
 * ---------------------------------------------------------------------------
 * First-order Thevenin equivalent-circuit model (ECM) of a small EV /
 * rover traction pack, plus Coulomb counting and a lumped thermal model.
 *
 * Circuit topology (discharge current I > 0):
 *
 *      OCV(SoC) ── R0 ──┬── V_term
 *                       │
 *                    R1 ─┤  (polarisation branch, voltage V1)
 *                    C1 ─┘
 *
 * Equations integrated every fixed step dt:
 *   SoC(t+dt)  = SoC(t) - I*dt / (Q_Ah * 3600)          [Coulomb counting]
 *   V1(t+dt)   = V1*exp(-dt/tau) + I*R1*(1-exp(-dt/tau)), tau = R1*C1
 *   V_term     = OCV(SoC) - I*R0 - V1
 *   C_th*dT/dt = I^2*(R0+R1) - hA*(T - T_amb)           [Joule + convection]
 *
 * Negative current is regenerative charging: SoC rises, V_term rises above
 * OCV, and the RC branch charges with the opposite sign. The exact
 * exponential update for V1 is unconditionally stable for any dt, which is
 * why it is used instead of forward Euler.
 *
 * This module is pure logic: no DOM access, so Node tests import it directly.
 */

/** Open-circuit voltage lookup table: [state of charge 0..1, volts]. */
export const DEFAULT_OCV_TABLE = [
  [0.00, 20.30],
  [0.10, 21.70],
  [0.20, 22.60],
  [0.35, 23.40],
  [0.50, 24.00],
  [0.65, 24.70],
  [0.80, 25.40],
  [0.90, 26.00],
  [1.00, 26.80],
];

export const DEFAULT_BATTERY_PARAMS = Object.freeze({
  capacityAh: 20,          // pack charge capacity [Ah]
  r0Ohm: 0.080,            // series resistance [ohm]
  r1Ohm: 0.050,            // polarisation resistance [ohm]
  c1Farad: 800,            // polarisation capacitance [F] -> tau = 40 s
  thermalMassJK: 2600,     // lumped thermal capacitance [J/K]
  coolingWPerK: 1.9,       // convective coefficient hA [W/K]
  ambientC: 25,            // ambient temperature [deg C]
  ocvTable: DEFAULT_OCV_TABLE,
});

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const finiteOr = (v, fallback) => (Number.isFinite(v) ? v : fallback);

export class BatteryModel {
  /**
   * @param {object} [params] overrides merged over DEFAULT_BATTERY_PARAMS
   * @param {object} [initial] { soc: 0..1, tempC: number }
   */
  constructor(params = {}, initial = {}) {
    this.params = { ...DEFAULT_BATTERY_PARAMS, ...params };
    this.reset(initial);
  }

  reset({ soc = 0.82, tempC = 31 } = {}) {
    this.soc = clamp(finiteOr(soc, 0.82), 0, 1);
    this.tempC = clamp(finiteOr(tempC, 31), -40, 120);
    this.v1 = 0;              // RC polarisation voltage [V]
    this.currentA = 0;        // last applied current, + = discharge [A]
    this.vTerm = this.ocv(this.soc);
    this.energyWhDischarged = 0;
    return this.snapshot();
  }

  /** Piecewise-linear OCV(SoC) interpolation over the lookup table. */
  ocv(soc = this.soc) {
    const table = this.params.ocvTable;
    const s = clamp(finiteOr(soc, 0), 0, 1);
    if (s <= table[0][0]) return table[0][1];
    for (let i = 1; i < table.length; i++) {
      const [s1, v1] = table[i];
      if (s <= s1) {
        const [s0, v0] = table[i - 1];
        const f = (s - s0) / (s1 - s0);
        return v0 + f * (v1 - v0);
      }
    }
    return table[table.length - 1][1];
  }

  /**
   * Advance the pack by one step.
   * @param {number} currentA pack current, positive = discharge [A]
   * @param {number} dt step size [s]
   * @returns snapshot { soc, ocv, vTerm, v1, currentA, tempC, powerW }
   */
  step(currentA, dt) {
    if (!Number.isFinite(currentA) || !Number.isFinite(dt) || dt <= 0) {
      throw new RangeError(`BatteryModel.step: bad input I=${currentA} dt=${dt}`);
    }
    const p = this.params;
    // Bound the applied current to a physically sane pack envelope so a
    // corrupt upstream command cannot produce impossible terminal-voltage
    // spikes (the BMS ceiling is far tighter in normal operation).
    currentA = clamp(currentA, -40, 80);

    // Coulomb counting. Regen (I < 0) charges the pack; SoC is hard-clamped
    // to [0, 1] so a long descent cannot overcharge past 100 %.
    this.soc = clamp(this.soc - (currentA * dt) / (p.capacityAh * 3600), 0, 1);

    // RC polarisation branch, exact zero-order-hold discretisation.
    const tau = p.r1Ohm * p.c1Farad;
    const decay = Math.exp(-dt / tau);
    this.v1 = this.v1 * decay + currentA * p.r1Ohm * (1 - decay);

    // Terminal voltage: OCV minus ohmic drop minus polarisation drop.
    const ocv = this.ocv(this.soc);
    this.vTerm = clamp(ocv - currentA * p.r0Ohm - this.v1, 0, 32);
    this.currentA = currentA;
    this.energyWhDischarged += (this.vTerm * currentA * dt) / 3600;

    // Lumped thermal model: I^2R heating in R0+R1, Newtonian cooling.
    const heatingW = currentA * currentA * (p.r0Ohm + p.r1Ohm);
    const coolingW = p.coolingWPerK * (this.tempC - p.ambientC);
    this.tempC = clamp(this.tempC + ((heatingW - coolingW) / p.thermalMassJK) * dt, -40, 150);

    return this.snapshot();
  }

  snapshot() {
    return {
      soc: this.soc,
      socPct: this.soc * 100,
      ocv: this.ocv(this.soc),
      vTerm: this.vTerm,
      v1: this.v1,
      currentA: this.currentA,
      tempC: this.tempC,
      powerW: this.vTerm * this.currentA,
      energyWhDischarged: this.energyWhDischarged,
    };
  }
}
