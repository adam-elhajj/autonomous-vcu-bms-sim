# autonomous-vcu-bms-sim

Live simulation: https://adam-elhajj.github.io/autonomous-vcu-bms-sim/
Repository: https://github.com/adam-elhajj/autonomous-vcu-bms-sim

This console validates 50 Hz VCU/BMS safety logic against a 1st-order Thevenin/thermal battery plant and a 2D satellite traffic/yield loop, in the browser, with no backend and no external dependencies.

<!-- Demo clip slot: record per section 5, save as assets/demo.gif, then uncomment.
![Yield, watchdog trip, and fault latch in Demo Mode](assets/demo.gif)
-->

Simulation for education and portfolio demonstration. Not for control of a real vehicle.

## 1. System Architecture & Dataflow

```mermaid
flowchart LR
    DATA["data/*.json<br/>waypoints, obstacles"] --> APP
    subgraph BROWSER["Browser, static hosting only"]
        APP["js/app.js<br/>fixed-step loop, scenarios,<br/>assertions, exports"]
        CTRL["js/controller.js<br/>pure pursuit + predictive yield"]
        SM["js/vcu_bms_sm.js<br/>6-state VCU/BMS machine"]
        BATT["js/battery_model.js<br/>Thevenin ECM + thermal"]
        REND["js/renderer.js<br/>Canvas viewport + oscilloscopes"]
        APP --> CTRL
        CTRL -->|"cmd_vel_raw, steering"| APP
        APP -->|"cmd, V_term, I_req, T, cmd age"| SM
        SM -->|"cmd_vel_safe, current ceiling, state"| APP
        APP -->|"clamped I_pack"| BATT
        BATT -->|"V_term, SoC, T"| APP
        APP --> REND
    end
    TESTS["tests/verify_logic.js<br/>Node regression tests"] --> CTRL
    TESTS --> SM
    TESTS --> BATT
```

The loop runs at fixed `dt = 0.02 s` (50 Hz) from an accumulator. Render frames use `requestAnimationFrame`; frame deltas clamp to 0.1 s before entering the accumulator, so a backgrounded tab cannot spiral the loop or fast-forward the vehicle. Render rate does not change vehicle or battery behaviour.

Per tick, in order: scripted scenario events fire; obstacle vehicles advance; the controller computes `cmd_vel_raw`, steering, and the yield decision; the app estimates requested pack current from longitudinal dynamics; the state machine returns `cmd_vel_safe`, a current ceiling, and a state; actual current clamps to the ceiling; the battery steps; ego dynamics integrate; one telemetry row records.

The controller is pure pursuit with speed-dependent lookahead (2.6–8.0 m) and steering bound, steering slew limited to 1.4 rad/s, curve speed capped by lateral acceleration (2.4 m/s²). The yield scan samples the ego path 24 m ahead, predicts moving obstacles forward up to 6 s, and brakes on a `v = sqrt(2·a·gap)` profile with a proportional cap, stopping 6.2 m centre-to-centre from the conflict point. The command is hard-clamped at zero: yield logic never commands reverse.

The state machine has six states in priority order: `FAULT_LATCHED`, `SAFE_STOP`, `THERMAL_DERATE`, `CURRENT_LIMIT`, `VOLTAGE_DERATE`, `NOMINAL`. Every derate uses separate enter/exit thresholds. The command watchdog trips when command age exceeds 500 ms; on the 50 Hz grid detection lands at 520 ms and forces `cmd_vel_safe = 0` in the same tick. A cell fault latches above all other states and releases only through the explicit Reset Fault Latch control with the raw fault input clear. Non-finite telemetry forces `SAFE_STOP` with zero command.

The plant is a 1st-order Thevenin model: OCV(SoC) lookup (20.3 V at 0% to 26.8 V at 100%), R0 = 0.080 Ω, R1 = 0.050 Ω, C1 = 800 F (τ = 40 s), 20 Ah capacity, Coulomb counting with SoC clamped to 0–100%, regen as negative current, and one lumped thermal node (I²R heating, Newtonian cooling). The RC branch uses the exact exponential update, stable at any `dt`.

## 2. Requirements Traceability

| ID | Invariant | Implementation | Verification |
|---|---|---|---|
| REQ-01 | Physics/control at fixed 50 Hz regardless of render rate; frame delta clamped before the accumulator | `js/app.js`, `js/vcu_bms_sm.js` (`clampFrameDt`) | Regression test section 7 |
| REQ-02 | Terminal voltage sags under load (I·R0 + RC polarisation) and rebounds on load removal; SoC integrates current and stays in 0–100% | `js/battery_model.js` | Regression test sections 1, 7 |
| REQ-03 | Pack temperature rises with I²R heating and cools toward ambient | `js/battery_model.js` | Regression test section 1 |
| REQ-04 | Six-state machine; hysteresis prevents state chatter at thresholds | `js/vcu_bms_sm.js` | Regression test section 2 |
| REQ-05 | Requested current clamps to the 15.0 A ceiling; demand above 22 A forces `SAFE_STOP` in the same tick (≤ 50 ms) | `js/vcu_bms_sm.js`, `js/app.js` | Regression test section 2; Incline scenario (headless) |
| REQ-06 | Command age above 500 ms forces `SAFE_STOP` and zero command; trip detected at 520 ms | `js/vcu_bms_sm.js` | Regression test section 3; Watchdog scenario (headless) |
| REQ-07 | Cell fault latches until explicit reset; reset refused while the raw input is active; latch survives scenario and simulation resets | `js/vcu_bms_sm.js`, `js/app.js` | Regression test sections 4, 7; Cell Fault scenario (headless) |
| REQ-08 | Pure-pursuit tracking error stays bounded over the full loop; steering bound and slew limit hold | `js/controller.js` | Regression test section 5 |
| REQ-09 | Ego yields, stops clear of a stopped obstacle (centre distance > 5.5 m; vehicle length 4.4 m), and restarts when the path clears; yield never commands reverse | `js/controller.js` | Regression test sections 5, 7; Urban scenario (headless) |
| REQ-10 | Cross traffic is detected predictively, before it enters the yield corridor | `js/controller.js` (`yieldScan`) | Regression test section 7 |
| REQ-11 | NaN/Infinity telemetry or pose forces zero command, never nominal authority | `js/vcu_bms_sm.js`, `js/controller.js`, `js/battery_model.js` | Regression test section 7 |
| REQ-12 | Simultaneous fault + watchdog resolves to `FAULT_LATCHED` with zero command; watchdog recovery alone does not clear the latch | `js/vcu_bms_sm.js` | Regression test section 7 |
| REQ-13 | Fault events log trigger source, mitigation time, requested vs clamped output, and release condition | `js/app.js` (JSON export, scorecard) | Headless app run, export parsed |
| REQ-14 | Custom satellite map, waypoint editing, scale calibration, scenario JSON export | `index.html`, `js/app.js`, `js/renderer.js` | Headless app run; visual check manual |
| REQ-15 | Zero backend, zero CDN; relative paths work under a GitHub Pages subpath | Whole repository | Served-subpath check; live site fetch |

## 3. Verification & Known Gaps

```bash
node tests/verify_logic.js
# Expected: 56 passed, 0 failed. Exit code 0.
```

The Node suite imports the exact ES modules shipped to GitHub Pages. It covers battery sag/rebound, regen, thermal rise, current clamping, overload `SAFE_STOP`, derate hysteresis, watchdog timing, fault-latch persistence, pure-pursuit tracking, yield stop separation, predictive cross-traffic detection, frame-delta clamping, invalid-telemetry fail-safe, SoC/voltage bounds, and fault + watchdog contention.

Four scripted scenarios run in the browser scorecard and were driven headlessly through the real `js/app.js` during development. All four passed:

| Scenario | Stimulus | Pass criteria |
|---|---|---|
| Urban Stop-and-Go | Stopped obstacle injected 14 m ahead at t = 6 s; cross traffic on both axes | Yield triggers, ego stops and restarts, I ≤ 15 A, tracking error < 2 m, V > 19.2 V |
| Incline + Aux Load | 8% grade + 7 A aux load from standstill | Requested current > 22 A, `SAFE_STOP` override in the same tick, `cmd_vel_safe` = 0, actual current clamped |
| Watchdog Timeout | Drive commands dropped at t = 2 s for 1.4 s | Trip at 520 ms, command forced to 0, ego resumes on return |
| Cell Fault Latch | Cell fault at t = 2 s, raw input clears at t = 4 s | `FAULT_LATCHED` persists after clear; only explicit reset releases it |

Measured in a 90 s headless run of the default scenario after the stop-separation fix: minimum centre distance to the stopped obstacle 6.98 m; minimum centre distance to cross traffic 4.97 m. Vehicle length is 4.4 m.

Headless verification proves logic, timing in simulated time, exports, and state behaviour. It does not prove pixels. The following still need a manual check in a real browser after opening the live site:

- Layout at 1440 px and 1280 px widths, including chart legend wrapping. **[manual check pending]**
- Demo / Record Mode framing and callout legibility on screen. **[manual check pending]**
- Actual render frame rate on the target machine. The renderer targets the display refresh via `requestAnimationFrame`; no frame-rate benchmark is claimed. **[manual check pending]**
- `assets/demo.mp4`, `assets/demo.gif`, and `assets/still-*.png` do not exist yet. The embed slot at the top stays commented out until they are recorded. **[manual check pending]**

## 4. Model Assumptions & Failure Modes

- **Planar 2D kinematics, not 6-DOF.** Bicycle-model heading plus point-mass longitudinal dynamics. No suspension, load transfer, tyre slip curves, or motor/inverter efficiency map. Current demand comes from `F = m·a + m·g·(Crr + grade) + drag`, divided by pack voltage and a fixed drivetrain efficiency.
- **Lumped thermal node.** One pack temperature. No cell-to-cell gradient, coolant loop, or temperature-dependent resistance. Thermal derate enters above 45 °C, `SAFE_STOP` at 60 °C.
- **ECM, not electrochemistry.** One RC pair, no diffusion states, no OCV hysteresis, no ageing, no cell imbalance. Parameters describe a 24 V-class 20 Ah pack and live in `DEFAULT_BATTERY_PARAMS` and `DEFAULT_SM_CONFIG`.
- **Browser timing is not an RTOS.** Simulated time is deterministic (fixed `dt`, clamped accumulator). Wall-clock jitter from `requestAnimationFrame`, garbage collection, and tab throttling is real. A production VCU runs this logic on a fixed-priority scheduler with a hardware watchdog.
- **Perception is a corridor, not a sensor.** Obstacles follow fixed paths at constant speed. The yield check is geometric with straight-line prediction; it has no detection latency, occlusion, classification, or tracking uncertainty. An obstacle that turns into the ego path inside the prediction horizon is a known failure mode.
- **Template geometry is uncalibrated until scaled.** `data/uwindsor_loop.json` and the built-in aerial loop are illustrative geometry, not a surveyed trace. Distances become real only after a `map.png` is loaded and world width/height are set from a scale bar (section 5).
- **Latch-reset discipline.** The fault latch survives scenario changes and simulation resets by design. The only release path is Reset Fault Latch with the raw fault input clear. Any test procedure that resets the simulation to clear a fault is wrong for this console.
- **Incline hold.** In the Incline scenario the vehicle remains in `SAFE_STOP` while grade + aux demand exceeds the severe-overload threshold. Lowering the Grade or Aux slider recovers it after the 1.0 s cooldown. This is intended safety behaviour, not a stall bug.

## 5. Quick Start, Calibration & Visual Proof

Run locally over HTTP. ES modules and the scenario `fetch` do not load from `file://`.

```bash
git clone https://github.com/adam-elhajj/autonomous-vcu-bms-sim.git
cd autonomous-vcu-bms-sim
python3 -m http.server 8000
# open http://localhost:8000
node tests/verify_logic.js
```

WSL2 one-line preview, from inside the repo folder:

```bash
python3 -m http.server 8000 & sleep 1; explorer.exe http://localhost:8000; wait
```

GitHub Pages serves this repository from the `/autonomous-vcu-bms-sim/` subpath. All asset references are relative (`./styles.css`, `./js/app.js`, `./data/default_scenario.json`), so the same tree works at a domain root, under a subpath, and on a local server. Pages source is branch `main`, folder `/ (root)`. If `map.png` exists beside `index.html` it auto-loads; if absent, the built-in aerial loop renders with no console error.

Calibration workflow for a real map:

1. Save a labels-off, top-down satellite screenshot as `map.png` beside `index.html`, or upload/drag it onto the viewport. Select the **UWindsor Loop (map.png template)** scenario for campus-scale geometry (160 m × 110 m template).
2. Open the Waypoint Editor. Read the screenshot footprint from the map scale bar, enter **World W/H (m)**, and apply calibration. Existing waypoints rescale proportionally. Check the scale readout (m/px, px/m, 3.6 m lane width in px) against a known lane before tracing.
3. Click the real road centrelines for the ego route and both cross-traffic paths. Export Scenario JSON and save it as `data/scenario_custom.json`. The export carries the calibration block (world size, lane reference) with the waypoints.

Visual proof capture, three steps:

1. **Map and scenario.** Complete the calibration workflow above so the recording shows a real road layout with real distances.
2. **Clip.** Enable Demo / Record Mode (debug chrome hidden, compact legend, `1x` clock, event callout tags). Record 15–20 s at the display refresh rate with `Win + Shift + R` or OBS, covering one live yield and one watchdog or fault-latch run. Save `assets/demo.mp4`. Derive the GIF and keep it under roughly 5 MB:

   ```bash
   ffmpeg -i assets/demo.mp4 -vf "fps=15,scale=960:-1:flags=lanczos" assets/demo.gif
   ```

3. **Stills.** Capture three frames with the oscilloscope stack visible: nominal cruise, watchdog `SAFE_STOP`, `FAULT_LATCHED`. Save as `assets/still-cruise.png`, `assets/still-watchdog.png`, `assets/still-fault.png`. Then uncomment the `assets/demo.gif` embed at the top of this file. `.gitignore` already permits these asset paths; `map.png` stays ignored unless the ignore line is removed deliberately.

## 6. Interview Walkthrough

- **Voltage sag and RC rebound.** Under a 12 A burst, `V_term` drops by I·R0 immediately, then keeps sagging as the RC branch polarises with τ = R1·C1 = 40 s. On load removal the ohmic drop returns instantly and the polarisation voltage decays exponentially toward OCV. A single-resistor model misses the second timescale and under-predicts undervoltage trips late in a load event. Test section 1 measures both phases.
- **Watchdog timing.** Commands carry an age. Past 500 ms the machine forces `SAFE_STOP` and zero command in the same tick; on the 50 Hz grid that is 520 ms, inside the 500–550 ms requirement. Frame deltas clamp before the accumulator, so a stalled tab cannot skip simulated time past the trip point. Test section 3 and the Watchdog scenario measure the trip.
- **Fault-latch persistence.** A cell fault latches above every other state, including a simultaneous watchdog trip. Clearing the raw input does not clear the latch. Scenario resets do not clear the latch. Reset is refused while the input is live. The only release is an explicit operator reset with the input clear, after which full authority returns on the next tick. Test sections 4 and 7 cover each transition.
- **Pure-pursuit speed limits.** Lookahead grows with speed (2.6–8.0 m), steering angle is speed-bounded and slew-limited to 1.4 rad/s, and curve speed caps at `sqrt(a_lat_max / |κ|)` with a_lat_max = 2.4 m/s². Yield braking follows a sqrt profile with a proportional cap so plant lag cannot carry the ego past the 6.2 m stop point. The limits are explicit: no tyre model, no perception latency, and tracking degrades when waypoint spacing fights the lookahead distance.

## License

MIT. See [LICENSE](LICENSE).
