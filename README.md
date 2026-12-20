# autonomous-vcu-bms-sim

[![CI](https://github.com/adam-elhajj/autonomous-vcu-bms-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/adam-elhajj/autonomous-vcu-bms-sim/actions/workflows/ci.yml)

**Live demo:** https://adam-elhajj.github.io/autonomous-vcu-bms-sim/
**Code:** https://github.com/adam-elhajj/autonomous-vcu-bms-sim

A small electric car drives itself around a loop in your browser. It steers, slows down for other cars, and stops when something goes wrong. Under the hood it runs the same kind of safety checks a real car's control computer runs, 50 times per second.

![Demo: yield, watchdog stop, and latched fault](assets/demo.gif)

*18-second capture of the real app: normal driving, a yield stop, a watchdog stop, and a latched cell fault. Full clip: [assets/demo.mp4](assets/demo.mp4).*

This is a learning project. It does not control a real car.

## Try it

Open the live demo above, or run it on your own computer:

```bash
git clone https://github.com/adam-elhajj/autonomous-vcu-bms-sim.git
cd autonomous-vcu-bms-sim
python3 -m http.server 8000
# open http://localhost:8000
```

No install step. No libraries. Plain HTML, CSS, and JavaScript.

## What you will see

- **Left:** the car (green) driving a loop, two red cars crossing its path, and the route it plans to take.
- **Right:** live graphs — speed, battery voltage, battery current, and tracking error — plus a scorecard that marks each test scenario pass or fail as it runs.
- **Buttons** let you cause trouble on purpose: block the road, cut the drive commands, or fake a battery fault. Watch how the car reacts.

Four built-in scenarios run from the dropdown: stop-and-go traffic, a steep hill with heavy electrical load, lost drive commands, and a battery fault.

## How it works

Three parts talk to each other 50 times per second. The screen redraws separately, so a slow screen never changes how the car behaves.

```mermaid
flowchart LR
    CTRL["Steering<br/>js/controller.js"] -->|"speed it wants"| SM["Safety checks<br/>js/vcu_bms_sm.js"]
    SM -->|"speed allowed"| CAR["Car + battery<br/>js/battery_model.js"]
    CAR -->|"voltage, current, heat"| SM
```

**Steering** (`js/controller.js`) uses a method called pure pursuit: pick a point on the route a little way ahead and steer toward it. It also watches the road ahead. If another car will cross the route, it brakes early and stops with clear space — about 7 m from a stopped car in testing. It never reverses.

**Safety checks** (`js/vcu_bms_sm.js`) act like the car's control computer (the VCU) and battery guard (the BMS). They can lower the allowed speed, or stop the car completely. The rules, in order of importance:

1. **Battery fault:** stop and stay stopped. Only a person pressing **Reset Fault Latch** can clear it, and only after the fault itself is gone. Restarting the simulation does not clear it.
2. **Lost commands:** if no fresh drive command arrives for 500 ms, stop. In testing the stop lands at 520 ms.
3. **Too much current, voltage too low, or battery too hot:** stop, or slow down first if there is still margin. Each limit has separate on/off points so the car does not flicker between states.
4. **Broken sensor data:** if a reading is missing or impossible, stop. Bad data never counts as "all fine."

**Battery** (`js/battery_model.js`) is a simple electrical model (a Thevenin model): a voltage source that depends on charge level, plus two resistors and a capacitor. It shows a real effect — voltage drops the moment you draw current, keeps sagging under load, then recovers in two steps when the load stops. It also tracks charge used and battery temperature.

## Tests

```bash
node tests/verify_logic.js
# 56 passed, 0 failed
```

The tests run the same code the website runs. They check, among other things: voltage sag and recovery, current limits, the 500 ms watchdog, fault latching, steering accuracy, stopping clear of obstacles, and what happens when sensor data is broken or a fault and a watchdog trip happen at the same time.

The four scenarios were also run start-to-finish in a test harness. All four passed. In a 90-second run, the closest the car came to a stopped obstacle was 6.98 m, and to crossing traffic 4.97 m. The car is 4.4 m long, so both are clear.

What tests cannot check is how it looks. The clip and stills in `assets/` were captured from the real app running in Chrome, desktop and phone widths. Frame rate on your own machine still needs a look — the capture machine is not your laptop.

## What this model leaves out

Being clear about limits matters more than sounding impressive:

- **Flat world.** No hills in the driving model, no suspension, no tyre grip limits. The hill scenario only adds electrical load.
- **Simple battery.** One temperature for the whole pack, no ageing, no weak cells.
- **Perfect eyes.** The car "sees" other cars exactly. Real sensors are late, noisy, and sometimes blocked.
- **Browser timing.** Simulated time is exact, but a browser tab is not a car computer. Real systems use dedicated hardware timers.
- **Template map.** The campus loop (`data/uwindsor_loop.json`) is a rough outline, not measured. Distances only become real after you load a satellite image and set its scale, as below.

## Use your own map

1. Save a top-down satellite screenshot (labels off) as `map.png` next to `index.html`, or drag it onto the map. Pick the **UWindsor Loop** scenario for a campus-sized layout.
2. Open the **Waypoint Editor**. Measure the screenshot using the map's scale bar, type in the world width and height in metres, and apply. The readout shows metres per pixel and how wide a 3.6 m lane should look — check that before you trace.
3. Click along the real roads to set the route and the crossing paths. Export the scenario and save it as `data/scenario_custom.json`.

## Record a demo

1. Load your calibrated map, as above.
2. Turn on **Demo / Record Mode**. Extra panels hide, labels shrink, and event tags appear on the map (for example `YIELD ~6s` or `WATCHDOG TRIP 520ms`). Record 15–20 seconds showing one yield and one fault. Save it as `assets/demo.mp4`, then make a small GIF:

   ```bash
   ffmpeg -i assets/demo.mp4 -vf "fps=15,scale=960:-1:flags=lanczos" assets/demo.gif
   ```

3. Save three stills with the graphs visible — normal driving, watchdog stop, fault latched — as `assets/still-cruise.png`, `assets/still-watchdog.png`, and `assets/still-latch.png`.

## Files

| File | What it does |
|---|---|
| `index.html`, `styles.css` | Page layout and styling |
| `js/app.js` | Runs the loop, scenarios, buttons, and exports |
| `js/controller.js` | Steering and obstacle yielding |
| `js/vcu_bms_sm.js` | Safety rules: limits, watchdog, fault latch |
| `js/battery_model.js` | Battery voltage, charge, and temperature |
| `js/renderer.js` | Draws the map and graphs |
| `data/default_scenario.json` | Default loop and crossing cars |
| `data/uwindsor_loop.json` | Campus map template |
| `tests/verify_logic.js` | 56 checks, run with Node |

Exports: **Export CSV/JSON** save the full run data. The JSON also lists every fault event — what caused it, how fast the car reacted, and what clears it.

## License

MIT. See [LICENSE](LICENSE).
