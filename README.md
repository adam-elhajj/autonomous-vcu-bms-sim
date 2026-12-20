# autonomous-vcu-bms-sim

A browser-based HIL-style bench that couples pure-pursuit path tracking, a
1st-order Thevenin battery model, and a deterministic 50 Hz VCU/BMS safety
state machine, so control, pack limits, and fault behaviour can be
exercised together instead of validated in isolation.

**Live simulation:** https://adam-elhajj.github.io/autonomous-vcu-bms-sim/
**Source:** https://github.com/adam-elhajj/autonomous-vcu-bms-sim

<!-- Demo clip slot: record per the Visual Proof Pack below, save as
     assets/demo.gif, then uncomment the next line.
![Yield, watchdog trip, and fault latch in Demo Mode](assets/demo.gif)
-->

Physics, control, and the state machine run on a fixed timestep
(dt = 0.02 s, 50 Hz) driven by a clamped accumulator; rendering runs on
`requestAnimationFrame`. Zero backend, zero CDN, pure HTML/CSS/ES
modules: it runs offline and deploys to GitHub Pages as-is.

> Simulation for education and portfolio demonstration. Not for control
> of a real vehicle.

## Quick start

```bash
git clone https://github.com/adam-elhajj/autonomous-vcu-bms-sim.git
cd autonomous-vcu-bms-sim
python3 -m http.server 8000        # open http://localhost:8000
node tests/verify_logic.js         # 56 checks, exit 0 = pass
```

## What you see

**Left panel — live top-down map (Canvas, 60 FPS)**

- Green ego EV following the reference loop; two red obstacle vehicles on
  intersecting routes that force real yield / stop-and-go / restart
  decisions (first cross-traffic yield at about t = 14 s).
- Built-in stylised aerial road loop, so it animates immediately. Upload
  or drag-and-drop your own satellite screenshot (`map.png`) to replace it.
- Live overlays: heading vector, predicted trajectory, sensor yield-zone
  arc (turns red on conflict), legend.
- **Waypoint Editor**: click the map to define custom ego/obstacle loops,
  then **Export Scenario JSON**.

**Right panel — telemetry & validation dashboard**

- Sim clock, step counter, colour-coded BMS state badge, KPI tiles.
- Four synchronised scrolling oscilloscope charts: speed
  (`cmd_vel_raw` dashed vs `cmd_vel_safe` solid vs actual), pack voltage
  (`V_term` vs `OCV`, 19.2 V cutoff line), pack current (15.0 A limit
  line), and a toggleable tracking-error/lateral-accel or
  temperature/SoC chart.
- Live **Pass/Fail assertion scorecard** for the four scripted scenarios.
- Fault-injection controls: Inject Obstacle Stop, Drop Command
  (Watchdog), Inject Cell Fault (Latch), Reset Fault Latch, plus
  CSV/JSON telemetry export and SoC/grade/aux-load/temperature sliders.

## Scripted scenarios

| Scenario | What happens | Pass criteria (evaluated live) |
|---|---|---|
| Urban Stop-and-Go | Stopped obstacle injected ahead at t = 6 s; cross traffic also forces yields | Yield triggered, ego stops, ego restarts, I ≤ 15 A, tracking error < 2 m, V > 19.2 V |
| Incline + Aux Load | 8 % grade + 7 A aux load from standstill | Requested current > 22 A, `SAFE_STOP` override ≤ 50 ms, `cmd_vel_safe` = 0, actual current clamped ≤ 15 A |
| Watchdog Timeout | Drive commands dropped at t = 2 s for 1.4 s | Watchdog trips 500–550 ms after the last command (520 ms at 50 Hz), command forced to 0, ego resumes on return |
| Cell Fault Latch | Cell fault injected at t = 2 s, raw input clears at t = 4 s | `FAULT_LATCHED` persists ≥ 1 s after the input clears; only the explicit Reset Fault Latch button clears it |

## Architecture

```mermaid
flowchart LR
    subgraph Browser["Browser (GitHub Pages, no backend)"]
        APP["js/app.js<br/>fixed-step 50 Hz loop<br/>scenario runner + assertions"]
        CTRL["js/controller.js<br/>pure pursuit + yield zone"]
        SM["js/vcu_bms_sm.js<br/>VCU/BMS safety state machine"]
        BATT["js/battery_model.js<br/>Thevenin ECM + thermal"]
        REND["js/renderer.js<br/>Canvas map + oscilloscopes<br/>60 FPS"]
        DATA["data/default_scenario.json<br/>waypoints + obstacle paths"]
        APP --> CTRL
        APP --> SM
        APP --> BATT
        APP --> REND
        DATA --> APP
    end
    TESTS["tests/verify_logic.js<br/>Node regression tests"] --> CTRL
    TESTS --> SM
    TESTS --> BATT
```

The browser and the Node tests import the **exact same ES modules**, so a
green test run validates the logic that ships to GitHub Pages.

Per 50 Hz tick (`js/app.js`): scripted events fire → obstacle vehicles
advance → pure-pursuit controller produces `cmd_vel_raw` and steering →
requested pack current is estimated from longitudinal dynamics
(`F = m·a + m·g·(Crr + grade) + drag`, `I = F·v / (V·η)`) → the state
machine returns `cmd_vel_safe` and a current ceiling → actual current is
clamped to the ceiling and the battery ECM is stepped → bicycle-model
ego dynamics are integrated and a telemetry row is recorded.

## Models

### Battery (`js/battery_model.js`)

1st-order Thevenin ECM, discharge current positive:

- `SoC -= I·dt / (Q_Ah · 3600)` — Coulomb counting; negative (regen)
  current charges the pack, SoC clamped to [0, 1].
- `OCV(SoC)` from a 9-point lookup table (20.3 V at 0 % → 26.8 V at
  100 %), piecewise-linear interpolation.
- RC polarisation branch with exact zero-order-hold discretisation:
  `V1 = V1·e^(-dt/τ) + I·R1·(1 - e^(-dt/τ))`, τ = R1·C1 = 40 s.
- `V_term = OCV - I·R0 - V1` with R0 = 80 mΩ, R1 = 50 mΩ — this produces
  the visible voltage sag under load and the two-stage rebound
  (instant ohmic + slow RC) when load is removed.
- Lumped thermal model: `C_th·dT/dt = I²(R0+R1) - hA·(T - T_amb)`.

### VCU/BMS state machine (`js/vcu_bms_sm.js`)

Priority order, evaluated every 20 ms tick:

| State | Enter condition | Effect |
|---|---|---|
| `FAULT_LATCHED` | Cell fault input active | Command = 0; persists after the input clears until explicit operator reset (reset refused while the fault is still active) |
| `SAFE_STOP` | Watchdog age > 500 ms, V ≤ 19.2 V, T ≥ 60 °C, or requested I > 22 A | Command = 0 in the same tick; overload stop held for a 1 s cooldown |
| `THERMAL_DERATE` | T > 45 °C (exit < 42 °C) | Speed scaled, ramping to 20 % authority at 60 °C |
| `CURRENT_LIMIT` | Requested I > 14.2 A (exit < 13 A) | Command scaled by 15/I so draw lands on the 15 A limit |
| `VOLTAGE_DERATE` | V_term < 21.6 V (exit > 22.3 V) | Speed scaled, ramping to 15 % authority at the 19.2 V cutoff |
| `NOMINAL` | All limits satisfied | Full command authority |

Separate enter/exit thresholds (hysteresis) prevent state chatter when a
signal sits on a threshold.

### Controller (`js/controller.js`)

- Pure pursuit: lookahead `Ld = clamp(2.2 + 0.85·v, 2.6, 8.0)` m,
  curvature `κ = 2·sin(α)/Ld`, steering `δ = atan(wheelbase·κ)` with a
  speed-dependent steering bound.
- Curve speed limited by lateral acceleration: `v ≤ sqrt(a_max/|κ|)`.
- Yield zone: the ego path ahead is sampled up to 16 m; an obstacle
  inside the corridor sets a braking-profile speed limit
  `v = sqrt(2·a·gap)`, stopping 6.2 m centre-to-centre before the
  conflict point (the vehicle is 4.4 m long, leaving ~1.8 m clear).
  Sampling the future path (not just the forward axis) is what makes the
  ego yield to cross traffic at intersections.
- Cross-track tracking error reported every tick.

## Requirements traceability

| ID | Requirement | Implemented in | Verified by |
|---|---|---|---|
| REQ-01 | Fixed-step 50 Hz physics/control, 60 FPS rendering | `js/app.js`, `js/renderer.js` | FPS readout; step counter |
| REQ-02 | Thevenin ECM: OCV table, R0, RC branch, Coulomb counting, regen | `js/battery_model.js` | Test section 1 |
| REQ-03 | Lumped thermal model (I²R + convection) | `js/battery_model.js` | Test section 1 |
| REQ-04 | Six-state BMS machine with hysteresis | `js/vcu_bms_sm.js` | Test section 2 |
| REQ-05 | Current clamping at 15 A; severe-overload SAFE_STOP ≤ 50 ms | `js/vcu_bms_sm.js`, `js/app.js` | Test section 2; Incline scenario |
| REQ-06 | 500 ms command watchdog, trip 500–550 ms | `js/vcu_bms_sm.js` | Test section 3; Watchdog scenario |
| REQ-07 | Fault latching until explicit reset | `js/vcu_bms_sm.js` | Test section 4; Cell Fault scenario |
| REQ-08 | Pure-pursuit tracking, bounded tracking error | `js/controller.js` | Test section 5 |
| REQ-09 | Yield-zone stop-and-go for obstacles | `js/controller.js` | Test section 5; Urban scenario |
| REQ-10 | Custom satellite map upload + waypoint editor + scenario export | `index.html`, `js/app.js`, `js/renderer.js` | Manual demo |
| REQ-11 | Live oscilloscope telemetry + CSV/JSON export | `js/renderer.js`, `js/app.js` | Manual demo |
| REQ-12 | Zero backend / zero CDN; GitHub Pages deployable | Whole repo | Deploy steps below |
| REQ-13 | Fail-safe integrity: frame-dt clamp, invalid-telemetry SAFE_STOP, SoC/voltage bounds, no-reverse yield | `js/vcu_bms_sm.js`, `js/battery_model.js`, `js/controller.js` | Test section 7 |
| REQ-14 | Fault precedence: latch survives scenario/sim resets; fault+watchdog contention resolves to FAULT_LATCHED | `js/app.js`, `js/vcu_bms_sm.js` | Test section 7; Cell Fault scenario |
| REQ-15 | Root-cause fault log in JSON export + scorecard (trigger, mitigation time, requested vs clamped, release condition) | `js/app.js` | Export JSON after a fault run |

## Run locally

ES modules and the scenario `fetch` need HTTP, so serve the folder
instead of opening `index.html` as a file:

```bash
git clone https://github.com/adam-elhajj/autonomous-vcu-bms-sim.git
cd autonomous-vcu-bms-sim
python3 -m http.server 8000
# open http://localhost:8000
```

**One-line preview from WSL2** (starts the server and opens your Windows
browser; run from inside the repo folder, `Ctrl+C` stops the server):

```bash
python3 -m http.server 8000 & sleep 1; explorer.exe http://localhost:8000; wait
```

Any static server works (`npx serve .`, VS Code Live Server, …). No
build step, no dependencies to install.

## Run the tests

```bash
node tests/verify_logic.js
```

56 checks, exit code 0 on success. Coverage: voltage sag and RC rebound
under load bursts, regen charging, thermal rise, current clamping,
SAFE_STOP override within 50 ms on overload, voltage/thermal derate and
hysteresis, watchdog trip between 500–550 ms (measured 520 ms),
FAULT_LATCHED persistence and explicit reset, full-loop pure-pursuit
tracking, yield-zone stopping/restart, and the safety-integrity audit
regressions: frame-delta clamping after tab-switch pauses, NaN/Infinity
telemetry forcing SAFE_STOP, SoC and terminal-voltage bounds under
corrupt commands, no-reverse yield, and simultaneous fault + watchdog
contention.

## Use your own satellite map and trace waypoints

1. Screenshot a top-down satellite view (for example Google Maps) of a
   local intersection or campus loop. Save it as `map.png`.
2. Either click **Upload map.png** / drag the image onto the map panel
   (runtime only), or commit `map.png` next to `index.html` — the app
   auto-loads a bundled `map.png` on startup and silently falls back to
   the built-in aerial loop when none exists. (`map.png` is git-ignored
   by default; remove that line from `.gitignore` to commit yours.)
3. Click **Waypoint Editor**, pick a path (Ego EV / Obstacle 1 /
   Obstacle 2), **Clear path**, then click along the road centreline to
   drop numbered waypoints. The loop closes automatically. Undo and
   Restore Default Paths are in the editor bar.
4. Click **Export Scenario JSON**. To make it the default, replace
   `data/default_scenario.json` with the exported file and commit.
   World coordinates are metres over a 120 × 80 m area
   (`world.widthM` / `world.heightM` in the JSON) — pick a screenshot
   whose footprint is roughly that size, or edit the world size to match
   your image's real-world extent for correct speeds.

## Visual Proof Pack

Three steps turn the simulation into scroll-stopping proof. Nothing here
changes the physics, the VCU/BMS state machine, or the tests; it only
dresses the same verified behaviour in a real map and clean recordings.

1. **Real-map scenario.** Drop a labels-off, top-down satellite screenshot
   (Google Maps satellite view, labels hidden) of the UWindsor CEI / campus
   roads or a local intersection as `map.png` next to `index.html`; it
   auto-loads on refresh. Select **UWindsor Loop (map.png template)**, open
   the **Waypoint Editor**, and set **World W/H (m)** from the Google Maps
   scale bar, then **Apply calibration**. Check the scale readout
   (metres-per-pixel, px/m, and the 3.6 m lane reference in pixels) against
   a real lane before tracing, so clicked waypoints produce realistic
   speeds, lateral-G, and yield distances instead of arbitrary pixels.
   Trace the ego route and both cross-traffic paths, then **Export Scenario
   JSON** and save it as `data/scenario_custom.json`.
2. **Demo clip.** Turn on **Demo / Record Mode** (debug chrome hidden,
   compact Ego / Obstacle / Planned Path / Yield Zone legend, clean `1x`
   clock, event callout tags such as `YIELD ~14s`, `WATCHDOG TRIP 520ms`,
   and `CELL FAULT LATCHED`). Record 15-20 s at 60 FPS with
   `Win + Shift + R` or OBS showing a live yield plus a watchdog or
   fault-latch run. Save `assets/demo.mp4`, then make a lightweight
   `assets/demo.gif` so the repo stays fast, for example:
   `ffmpeg -i assets/demo.mp4 -vf "fps=15,scale=960:-1:flags=lanczos" assets/demo.gif`
   (keep the GIF under ~5 MB; trim or drop fps/scale if it grows).
3. **Stills gallery.** Capture 2-3 side-by-side stills: nominal cruise,
   watchdog `SAFE_STOP`, and `FAULT_LATCHED`, each with the oscilloscopes
   visible. Save them under `assets/` (for example `assets/still-cruise.png`,
   `assets/still-watchdog.png`, `assets/still-fault.png`) and embed them in
   this README under the live-demo link.

## Record a demo clip / GIF for this README

1. Run the app locally or on GitHub Pages, full-screen the browser, and
   select the **Urban Stop-and-Go** scenario at 1× (or 2× for a shorter
   clip). Let it run about 30 s so the injected-obstacle stop, restart,
   and the t ≈ 14 s cross-traffic yield are all captured.
2. Record the screen: OBS Studio or the OS recorder (Windows
   `Win+G`, macOS `Cmd+Shift+5`), or record just the browser tab.
3. Convert to a README-friendly GIF (aim under ~10 MB, 960 px wide):

   ```bash
   ffmpeg -i demo.mp4 -vf "fps=15,scale=960:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse" assets/demo.gif
   ```

4. Reference it near the top of this README:
   `![Live simulation demo](assets/demo.gif)`

   (GIFs are git-ignored by default in this repo; force-add the one you
   want to publish with `git add -f assets/demo.gif`, or host the clip in
   a GitHub release and link it.)

## Push to GitHub and deploy to GitHub Pages

First create an **empty** repository named `autonomous-vcu-bms-sim` on
GitHub (no README/license — this repo already has them), then from the
repo folder:

```bash
git init -b main
git add .
git commit -m "autonomous-vcu-bms-sim: 60 FPS VCU/BMS safety simulation"
git remote add origin https://github.com/adam-elhajj/autonomous-vcu-bms-sim.git
git push -u origin main
```

(If the folder is already a git repo with a commit, skip the first three
commands and just add the remote and push.)

Then enable Pages:

1. In the repo on GitHub, go to **Settings → Pages**.
2. Under **Build and deployment**, choose **Deploy from a branch**,
   branch `main`, folder `/ (root)`, and save.
3. After a minute the site is live at
   `https://adam-elhajj.github.io/autonomous-vcu-bms-sim/`.
   No build step is needed — the repo root is the site root, and all
   asset paths are relative (`./styles.css`, `./js/...`,
   `./data/default_scenario.json`), so the project subpath works as-is.

## Repository structure

```text
autonomous-vcu-bms-sim/
├── index.html                  # app entry point (GitHub Pages root)
├── styles.css                  # slate-charcoal HIL bench theme, 65/35 split
├── js/
│   ├── battery_model.js        # Thevenin ECM + Coulomb counting + thermal
│   ├── vcu_bms_sm.js           # 50 Hz VCU/BMS safety state machine
│   ├── controller.js           # pure pursuit + yield zone + path tools
│   ├── renderer.js             # Canvas map renderer + oscilloscopes
│   └── app.js                  # fixed-step loop, scenarios, assertions, UI
├── data/
│   ├── default_scenario.json   # aerial loop + obstacle paths
│   └── uwindsor_loop.json      # campus map.png tracing template
├── assets/                     # demo.mp4 / demo.gif / stills (Visual Proof Pack)
├── tests/
│   └── verify_logic.js         # Node regression tests (56 checks)
├── package.json                # type: module; npm test / npm start
├── LICENSE                     # MIT
└── .gitignore
```

## Limitations & model assumptions

- **2D planar kinematics, not 6-DOF.** Bicycle-model heading + point-mass
  longitudinal dynamics; no suspension, load transfer, tyre slip curves,
  or motor/inverter efficiency map. Steering is slew-limited and
  speed-bounded, but it is a control bench, not a vehicle-dynamics model.
- **Lumped thermal node.** One pack temperature from I²R heating and
  Newtonian cooling; no cell-to-cell gradient, coolant loop, or
  temperature-dependent resistance.
- **ECM, not electrochemistry.** 1st-order Thevenin (OCV table, R0, one
  RC pair) with Coulomb counting; no diffusion states, hysteresis in
  OCV, ageing, or cell imbalance. Parameters are a 24 V-class 20 Ah pack
  (`DEFAULT_BATTERY_PARAMS`, `DEFAULT_SM_CONFIG`) and are retunable.
- **Browser timing is not an RTOS.** The 50 Hz loop is deterministic in
  simulated time (fixed dt, clamped frame accumulator), but wall-clock
  jitter from `requestAnimationFrame`, GC, and tab throttling is real;
  a production VCU would run this on a fixed-priority scheduler with a
  hardware watchdog.
- **Perception is a corridor, not a sensor.** Obstacles follow fixed
  paths; the yield zone is a geometric conflict check, with no detection
  latency, occlusion, or tracking uncertainty.
- **Template geometry is uncalibrated until scaled.** The UWindsor loop
  and built-in aerial are illustrative; only after `map.png` is dropped
  in and world W/H are set from a scale bar do traced waypoints carry
  surveyed distances.
- In the Incline scenario the vehicle stays in `SAFE_STOP` while grade +
  aux demand exceeds the severe-overload threshold; lower the Grade or
  Aux sliders and it recovers after the cooldown. That is the intended
  safety behaviour.

## Reproducibility / verification

```bash
node tests/verify_logic.js     # expect: 56 passed, 0 failed, exit 0
python3 -m http.server 8000    # then open http://localhost:8000
```

- **Headless logic checks** (the 56 Node tests) import the exact ES
  modules shipped to GitHub Pages and cover the battery ECM, state
  machine, controller, and safety-integrity regressions deterministically.
- **Scripted scenario assertions** run live in the browser scorecard
  (Urban, Incline, Watchdog, Cell Fault) and were also driven headlessly
  through the real `js/app.js` during development: all four PASS.
- **Browser visual verification is separate and manual**: layout at
  1440/1280 px, Demo Mode framing, and the demo recording still require a
  human pass in a real browser; headless checks do not prove pixels.

## Interview walkthrough

- **Thevenin sag:** under a 12 A burst, `V_term` drops by I·R0 instantly,
  then keeps sagging as the RC branch polarises (tau = R1·C1 = 40 s);
  on load removal you see the ohmic rebound first, then the slow RC
  recovery toward OCV. That two-timescale signature is why a single
  resistor model under-predicts undervoltage trips.
- **500 ms watchdog:** commands carry a heartbeat age; past 500 ms the
  machine forces `SAFE_STOP` and zero torque in the same tick (detected
  at 520 ms on the 50 Hz grid). Frame deltas are clamped before the
  accumulator, so a backgrounded tab cannot fast-forward past the trip.
- **Fault latching:** a cell fault latches above every other state,
  survives scenario and simulation resets, and only an explicit operator
  reset with the raw input clear releases it; reset is refused while the
  fault is live, and watchdog recovery alone never clears it.
- **Pure-pursuit limits:** lookahead grows with speed and steering is
  bound- and slew-limited, with curve speed capped by lateral
  acceleration; the yield corridor can only slow to a stop, never
  reverse. The honest limits: no tyre model, no perception latency, and
  tracking degrades if waypoint spacing fights the lookahead.

## License

MIT — see [LICENSE](LICENSE).
