/**
 * renderer.js
 * ---------------------------------------------------------------------------
 * Real-time HTML5 Canvas renderer, driven by requestAnimationFrame from
 * app.js (60 FPS on a typical display; physics runs on its own fixed
 * 50 Hz accumulator, so rendering rate never changes the simulation).
 *
 * Two jobs:
 *   1. MapRenderer - top-down aerial view: built-in stylised road loop
 *      fallback (so the sim animates before any upload), optional user
 *      satellite image (map.png), ego + obstacle vehicles, reference
 *      path, heading vector, predicted trajectory, sensor yield-zone arc,
 *      waypoint-editor points, and a legend.
 *   2. drawOscilloscope - one scrolling telemetry chart with grid, axis
 *      labels, legend, dashed/solid series and limit lines.
 *
 * World frame: metres, x east, y north. Screen y is flipped in the
 * world->screen transform. All drawing is vector Canvas: no images, no
 * external assets, works offline and on GitHub Pages.
 */

const STATE_COLORS = {
  NOMINAL: '#3fb68b',
  VOLTAGE_DERATE: '#d9c24a',
  CURRENT_LIMIT: '#e08a3c',
  THERMAL_DERATE: '#d96c47',
  SAFE_STOP: '#e5484d',
  FAULT_LATCHED: '#c93a5e',
};

export function stateColor(state) {
  return STATE_COLORS[state] ?? '#9aa4ad';
}

/** Deterministic pseudo-random generator so the fallback map is stable. */
function seededRandom(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

export class MapRenderer {
  constructor(canvas, world = { widthM: 120, heightM: 80 }) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.world = world;
    this.mapImage = null;
    this.transform = null; // last world->screen transform, for editor clicks
  }

  setMapImage(img) {
    this.mapImage = img;
  }

  /** Fit the world rectangle into the canvas, preserving aspect ratio. */
  computeTransform(w, h) {
    // Reserve a bottom strip for X-axis tick labels and a left strip for
    // Y-axis labels, so HUD text never sits on top of the world.
    const padX = 14;
    const padTop = 10;
    const padBottom = 30;
    const scale = Math.min((w - padX * 2) / this.world.widthM,
      (h - padTop - padBottom) / this.world.heightM);
    const ox = (w - this.world.widthM * scale) / 2;
    const oy = padTop + (h - padTop - padBottom - this.world.heightM * scale) / 2;
    this.transform = { scale, ox, oy, w, h };
    return this.transform;
  }

  worldToScreen(x, y) {
    const t = this.transform;
    return { x: t.ox + x * t.scale, y: t.oy + (this.world.heightM - y) * t.scale };
  }

  screenToWorld(px, py) {
    const t = this.transform;
    if (!t) return { x: 0, y: 0 };
    return {
      x: (px - t.ox) / t.scale,
      y: this.world.heightM - (py - t.oy) / t.scale,
    };
  }

  /**
   * Scale calibration for tracing waypoints over a real satellite image.
   * The world is defined in metres, so every clicked waypoint already has
   * realistic speed / lateral-G / yield distances; this readout lets the
   * user sanity-check the screenshot footprint against a known lane.
   */
  calibration() {
    if (!this.transform) return null;
    const pxPerMeter = this.transform.scale;
    return {
      pxPerMeter,
      metersPerPixel: 1 / pxPerMeter,
      laneWidthPx: 3.6 * pxPerMeter,   // one standard 3.6 m lane
      roadWidthPx: 8.4 * pxPerMeter,   // ego road as drawn
      worldWidthM: this.world.widthM,
      worldHeightM: this.world.heightM,
    };
  }

  /** Resize the backing store for devicePixelRatio; returns CSS size. */
  fitCanvas() {
    const rect = this.canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(320, Math.round(rect.width));
    const h = Math.max(240, Math.round(rect.height));
    if (this.canvas.width !== w * dpr || this.canvas.height !== h * dpr) {
      this.canvas.width = w * dpr;
      this.canvas.height = h * dpr;
    }
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { w, h };
  }

  draw(scene) {
    const { w, h } = this.fitCanvas();
    const ctx = this.ctx;
    this.labelBoxes = []; // per-frame label collision registry
    this.computeTransform(w, h);
    ctx.clearRect(0, 0, w, h);

    if (this.mapImage) this.drawSatelliteImage(w, h);
    else this.drawFallbackAerial(scene);

    this.drawPath(scene.egoPath, 'rgba(63,182,139,0.55)', 2, [7, 6]);
    for (const ob of scene.obstacles) {
      this.drawPath(ob.pathPoints, 'rgba(229,72,77,0.35)', 1.5, [4, 6]);
    }

    if (scene.editor.enabled) this.drawEditorPoints(scene);
    this.drawYieldZone(scene);
    this.drawPredictedTrajectory(scene.predicted);
    for (const ob of scene.obstacles) {
      this.drawVehicle(ob.x, ob.y, ob.heading, '#e5484d', '#7d1515', ob.label);
    }
    if (scene.injectedObstacle) {
      const o = scene.injectedObstacle;
      this.drawVehicle(o.x, o.y, o.heading, '#e08a3c', '#7d3c08', 'STOPPED', true);
    }
    this.drawVehicle(scene.ego.x, scene.ego.y, scene.ego.heading, '#3fb68b', '#0d5c2a', 'EGO');
    this.drawHeadingVector(scene.ego);
    this.drawLegend(scene);
    this.drawGridTicks();
    this.drawScaleBar();
    if (scene.demoMode) this.drawDemoClock(scene);
    if (scene.callout) this.drawCallout(scene.callout, scene.demoMode);
  }

  /** Coordinate grid ticks along the viewport edges, thinned on mobile. */
  drawGridTicks() {
    const ctx = this.ctx;
    const t = this.transform;
    const step = t.w < 560 ? 40 : 20;
    ctx.save();
    ctx.strokeStyle = 'rgba(230,233,236,0.35)';
    ctx.fillStyle = 'rgba(230,233,236,0.65)';
    ctx.font = '10px ui-monospace, monospace';
    ctx.lineWidth = 1;
    ctx.textBaseline = 'alphabetic';
    for (let x = 0; x <= this.world.widthM; x += step) {
      const p = this.worldToScreen(x, 0);
      ctx.beginPath(); ctx.moveTo(p.x, t.h - 22); ctx.lineTo(p.x, t.h - 16); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${x}`, p.x, t.h - 5);
    }
    for (let y = 0; y <= this.world.heightM; y += step) {
      const p = this.worldToScreen(0, y);
      ctx.beginPath(); ctx.moveTo(8, p.y); ctx.lineTo(14, p.y); ctx.stroke();
      ctx.textAlign = 'left';
      ctx.fillText(`${y}`, 16, p.y + 3);
    }
    ctx.restore();
  }

  /** 20 m scale bar, bottom-right, labelled in world metres. */
  drawScaleBar() {
    const ctx = this.ctx;
    const t = this.transform;
    const lenPx = 20 * t.scale;
    const x1 = t.w - 16 - lenPx;
    const y = t.h - 34; // own line, clear of the X tick labels below
    ctx.save();
    ctx.strokeStyle = 'rgba(230,233,236,0.8)';
    ctx.fillStyle = 'rgba(230,233,236,0.85)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(x1, y); ctx.lineTo(x1 + lenPx, y);
    ctx.moveTo(x1, y - 4); ctx.lineTo(x1, y + 4);
    ctx.moveTo(x1 + lenPx, y - 4); ctx.lineTo(x1 + lenPx, y + 4);
    ctx.stroke();
    ctx.font = '10px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.fillText('20 m', x1 + lenPx / 2, y - 7);
    ctx.restore();
  }

  /** Compact recording clock, top-right: "1x  00:14". */
  drawDemoClock(scene) {
    const ctx = this.ctx;
    const mm = String(Math.floor(scene.simTime / 60)).padStart(2, '0');
    const ss = String(Math.floor(scene.simTime % 60)).padStart(2, '0');
    const text = `${scene.speedMultiplier}x  ${mm}:${ss}`;
    ctx.font = 'bold 15px ui-monospace, monospace';
    const tw = ctx.measureText(text).width + 22;
    const x = this.transform.w - tw - 12;
    ctx.fillStyle = 'rgba(5,10,15,0.78)';
    roundRect(ctx, x, 12, tw, 30, 8);
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.22)';
    ctx.stroke();
    ctx.fillStyle = '#e8f4ff';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, x + tw / 2, 27);
  }

  /**
   * Event callout pill in a dedicated top-right slot, clear of the
   * top-left legend at every width. Text clamps with an ellipsis to the
   * slot width. Full opacity for ~2.2 s, then fades out by 3 s.
   */
  drawCallout(callout, demoMode = false) {
    const ctx = this.ctx;
    const fade = callout.age < 2.2 ? 1 : Math.max(0, 1 - (callout.age - 2.2) / 0.8);
    if (fade <= 0) return;
    ctx.save();
    ctx.globalAlpha = fade;
    const narrow = this.transform.w < 560;
    ctx.font = `bold ${narrow ? 11 : 14}px ui-monospace, monospace`;
    const maxW = narrow ? this.transform.w - 20 : 420;
    let text = callout.text;
    while (text.length > 4 && ctx.measureText(text).width + 26 > maxW) {
      text = `${text.slice(0, -2).trimEnd()}…`;
    }
    const tw = Math.min(ctx.measureText(text).width + 26, maxW);
    const x = this.transform.w - tw - 10;
    // Narrow canvases: legend occupies the top-left half, so the callout
    // takes the strip directly below it. Wider: top-right slot.
    const y = narrow ? 96 : (demoMode ? 50 : 10);
    ctx.fillStyle = 'rgba(10,14,18,0.92)';
    roundRect(ctx, x, y, tw, 30, 15);
    ctx.fill();
    ctx.strokeStyle = callout.color;
    ctx.lineWidth = 1.6;
    ctx.stroke();
    ctx.fillStyle = callout.color;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, x + tw / 2, y + 15);
    ctx.restore();
  }

  drawSatelliteImage(w, h) {
    const ctx = this.ctx;
    const img = this.mapImage;
    // Cover-fit the uploaded screenshot into the canvas.
    const scale = Math.max(w / img.naturalWidth, h / img.naturalHeight);
    const dw = img.naturalWidth * scale;
    const dh = img.naturalHeight * scale;
    ctx.drawImage(img, (w - dw) / 2, (h - dh) / 2, dw, dh);
    ctx.fillStyle = 'rgba(4,10,16,0.22)';
    ctx.fillRect(0, 0, w, h);
  }

  /**
   * Built-in aerial fallback: grass blocks, buildings, trees, and asphalt
   * roads drawn under the ego loop and both obstacle paths, with dashed
   * centre lines. Deterministic, so it looks identical every load.
   */
  drawFallbackAerial(scene) {
    const ctx = this.ctx;
    const { w, h } = this.transform;
    const rand = seededRandom(20261220);

    ctx.fillStyle = '#274d2c';
    ctx.fillRect(0, 0, w, h);
    // Mown-grass / block variation.
    for (let i = 0; i < 90; i++) {
      ctx.fillStyle = rand() > 0.5 ? 'rgba(255,255,255,0.035)' : 'rgba(0,0,0,0.07)';
      const bw = 30 + rand() * 110;
      const bh = 22 + rand() * 80;
      ctx.fillRect(rand() * w, rand() * h, bw, bh);
    }
    // Buildings (rooftops) kept away from the centre loop visually by
    // drawing them first; roads are painted over anything they cross.
    for (let i = 0; i < 26; i++) {
      const bw = 26 + rand() * 58;
      const bh = 18 + rand() * 42;
      const bx = rand() * (w - bw);
      const by = rand() * (h - bh);
      ctx.fillStyle = 'rgba(0,0,0,0.35)';
      ctx.fillRect(bx + 4, by + 5, bw, bh);
      ctx.fillStyle = ['#5b6670', '#6b6259', '#4d5a66', '#71665a'][i % 4];
      ctx.fillRect(bx, by, bw, bh);
      ctx.strokeStyle = 'rgba(255,255,255,0.16)';
      ctx.strokeRect(bx + 3, by + 3, bw - 6, bh - 6);
    }
    // Trees.
    for (let i = 0; i < 130; i++) {
      const tx = rand() * w;
      const ty = rand() * h;
      const r = 4 + rand() * 8;
      ctx.fillStyle = 'rgba(16,52,22,0.85)';
      ctx.beginPath(); ctx.arc(tx, ty, r, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = 'rgba(74,150,74,0.55)';
      ctx.beginPath(); ctx.arc(tx - r * 0.25, ty - r * 0.25, r * 0.62, 0, Math.PI * 2); ctx.fill();
    }

    // Asphalt roads: obstacle routes first, ego loop on top.
    for (const ob of scene.obstacles) this.drawRoad(ob.pathPoints, 7.2);
    this.drawRoad(scene.egoPath, 8.4);
    for (const ob of scene.obstacles) this.drawCentreLine(ob.pathPoints);
    this.drawCentreLine(scene.egoPath);
  }

  tracePath(points) {
    const ctx = this.ctx;
    ctx.beginPath();
    points.forEach((p, i) => {
      const s = this.worldToScreen(p.x, p.y);
      if (i === 0) ctx.moveTo(s.x, s.y);
      else ctx.lineTo(s.x, s.y);
    });
    ctx.closePath();
  }

  drawRoad(points, widthM) {
    if (!points || points.length < 2) return;
    const ctx = this.ctx;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    // Kerb / shoulder, then asphalt.
    this.tracePath(points);
    ctx.strokeStyle = '#8b949c';
    ctx.lineWidth = widthM * this.transform.scale + 3;
    ctx.stroke();
    this.tracePath(points);
    ctx.strokeStyle = '#33383e';
    ctx.lineWidth = widthM * this.transform.scale;
    ctx.stroke();
  }

  drawCentreLine(points) {
    if (!points || points.length < 2) return;
    const ctx = this.ctx;
    this.tracePath(points);
    ctx.strokeStyle = 'rgba(245,220,120,0.85)';
    ctx.lineWidth = 1.6;
    ctx.setLineDash([10, 9]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  drawPath(points, color, width, dash) {
    if (!points || points.length < 2) return;
    const ctx = this.ctx;
    this.tracePath(points);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
    // Waypoint dots.
    ctx.fillStyle = color;
    for (const p of points) {
      const s = this.worldToScreen(p.x, p.y);
      ctx.beginPath(); ctx.arc(s.x, s.y, 2.6, 0, Math.PI * 2); ctx.fill();
    }
  }

  drawEditorPoints(scene) {
    const ctx = this.ctx;
    const sets = [
      { pts: scene.egoPath, color: '#3fb68b', active: scene.editor.target === 'ego' },
      ...scene.obstacles.map((ob, i) => ({
        pts: ob.pathPoints, color: '#ff6b6b',
        active: scene.editor.target === `obstacle${i}`,
      })),
    ];
    for (const set of sets) {
      set.pts.forEach((p, i) => {
        const s = this.worldToScreen(p.x, p.y);
        ctx.fillStyle = set.active ? '#ffffff' : set.color;
        ctx.strokeStyle = set.color;
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(s.x, s.y, set.active ? 6 : 4, 0, Math.PI * 2);
        ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#0b1118';
        ctx.font = 'bold 9px system-ui, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(String(i + 1), s.x, s.y);
      });
    }
  }

  /** Translucent sensor sector ahead of the ego vehicle (the yield zone). */
  drawYieldZone(scene) {
    const ctx = this.ctx;
    const ego = scene.ego;
    const c = this.worldToScreen(ego.x, ego.y);
    const rangeM = 7 + ego.speed * 2.2;
    const r = rangeM * this.transform.scale;
    const halfAngle = 0.42;
    const a = -ego.heading; // screen angle (y flipped)
    ctx.beginPath();
    ctx.moveTo(c.x, c.y);
    ctx.arc(c.x, c.y, r, a - halfAngle, a + halfAngle);
    ctx.closePath();
    ctx.fillStyle = scene.yieldActive ? 'rgba(229,72,77,0.20)' : 'rgba(108,178,214,0.13)';
    ctx.fill();
    ctx.strokeStyle = scene.yieldActive ? 'rgba(229,72,77,0.75)' : 'rgba(108,178,214,0.45)';
    ctx.lineWidth = 1.4;
    ctx.stroke();
  }

  drawPredictedTrajectory(points) {
    if (!points || points.length < 2) return;
    const ctx = this.ctx;
    ctx.beginPath();
    points.forEach((p, i) => {
      const s = this.worldToScreen(p.x, p.y);
      if (i === 0) ctx.moveTo(s.x, s.y);
      else ctx.lineTo(s.x, s.y);
    });
    ctx.strokeStyle = 'rgba(108,178,214,0.95)';
    ctx.lineWidth = 1.8;
    ctx.setLineDash([3, 5]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  drawHeadingVector(ego) {
    const ctx = this.ctx;
    const lenM = 4 + ego.speed * 1.6;
    const tip = {
      x: ego.x + Math.cos(ego.heading) * lenM,
      y: ego.y + Math.sin(ego.heading) * lenM,
    };
    const a = this.worldToScreen(ego.x, ego.y);
    const b = this.worldToScreen(tip.x, tip.y);
    ctx.strokeStyle = '#aef3c1';
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    const ang = Math.atan2(b.y - a.y, b.x - a.x);
    ctx.fillStyle = '#aef3c1';
    ctx.beginPath();
    ctx.moveTo(b.x, b.y);
    ctx.lineTo(b.x - 9 * Math.cos(ang - 0.42), b.y - 9 * Math.sin(ang - 0.42));
    ctx.lineTo(b.x - 9 * Math.cos(ang + 0.42), b.y - 9 * Math.sin(ang + 0.42));
    ctx.closePath(); ctx.fill();
  }

  drawVehicle(x, y, heading, body, dark, label, labelBelow = false) {
    const ctx = this.ctx;
    const c = this.worldToScreen(x, y);
    const scale = this.transform.scale;
    // True world footprint: 4.4 m x 2.0 m at map scale. A pixel minimum
    // here inflates the body on small screens (20 px at phone zoom is
    // ~7.4 m), making correctly separated vehicles look collided.
    const len = 4.4 * scale;
    const wid = 2.0 * scale;
    ctx.save();
    ctx.translate(c.x, c.y);
    ctx.rotate(-heading);
    // Shadow.
    ctx.fillStyle = 'rgba(0,0,0,0.35)';
    roundRect(ctx, -len / 2 + 3, -wid / 2 + 4, len, wid, wid * 0.32);
    ctx.fill();
    // Wheels.
    ctx.fillStyle = '#10151b';
    for (const [wx, wy] of [[-0.32, -0.52], [0.32, -0.52], [-0.32, 0.52], [0.32, 0.52]]) {
      roundRect(ctx, wx * len - len * 0.09, wy * wid - wid * 0.10, len * 0.18, wid * 0.20, 2);
      ctx.fill();
    }
    // Body.
    ctx.fillStyle = body;
    roundRect(ctx, -len / 2, -wid / 2, len, wid, wid * 0.34);
    ctx.fill();
    ctx.strokeStyle = dark;
    ctx.lineWidth = 1.6;
    ctx.stroke();
    // Cabin / windshield toward the front (+x local).
    ctx.fillStyle = 'rgba(190,235,255,0.92)';
    roundRect(ctx, len * 0.02, -wid * 0.36, len * 0.30, wid * 0.72, wid * 0.22);
    ctx.fill();
    ctx.fillStyle = dark;
    roundRect(ctx, -len * 0.34, -wid * 0.36, len * 0.26, wid * 0.72, wid * 0.22);
    ctx.fill();
    // Headlights.
    ctx.fillStyle = '#fff6c9';
    ctx.beginPath(); ctx.arc(len * 0.48, -wid * 0.30, Math.max(1, wid * 0.14), 0, Math.PI * 2); ctx.fill();
    ctx.beginPath(); ctx.arc(len * 0.48, wid * 0.30, Math.max(1, wid * 0.14), 0, Math.PI * 2); ctx.fill();
    ctx.restore();

    if (label) {
      const small = scale < 4.5;
      ctx.font = `bold ${small ? 8 : 10}px system-ui, sans-serif`;
      ctx.textAlign = 'center';
      const tw = ctx.measureText(label).width + 8;
      const th = 14;
      const lx = Math.min(Math.max(c.x - tw / 2, 4), this.transform.w - tw - 4);
      // Candidate slots in preference order; first slot that does not
      // overlap an already-placed label (EGO / STOPPED / OBS 1 / OBS 2)
      // and stays inside the canvas wins.
      const above = c.y - wid - th - 4;
      const below = c.y + wid + 4;
      const candidates = labelBelow
        ? [below, above, below + th + 2, above - th - 2]
        : [above, below, above - th - 2, below + th + 2];
      const overlaps = (y) => (this.labelBoxes ?? []).some((b) =>
        lx < b.x + b.w + 2 && lx + tw + 2 > b.x && y < b.y + b.h + 2 && y + th + 2 > b.y);
      let ly = candidates.find((y) => y >= 4 && y + th <= this.transform.h - 24 && !overlaps(y));
      if (ly === undefined) ly = Math.min(Math.max(candidates[0], 4), this.transform.h - th - 24);
      (this.labelBoxes ??= []).push({ x: lx, y: ly, w: tw, h: th });
      ctx.fillStyle = 'rgba(10,14,18,0.88)';
      roundRect(ctx, lx, ly, tw, th, 4);
      ctx.fill();
      ctx.fillStyle = '#e6e9ec';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, lx + tw / 2, ly + th / 2 + 0.5);
    }
  }

  drawLegend(scene) {
    const ctx = this.ctx;
    const items = scene.demoMode
      ? [
          ['#3fb68b', 'Ego'],
          ['#e5484d', 'Obstacle'],
          ['#6cb2d6', 'Planned Path'],
          [scene.yieldActive ? '#e5484d' : '#6cb2d6', 'Yield Zone'],
        ]
      : [
          ['#3fb68b', 'Ego EV'],
          ['#e5484d', 'Obstacle vehicle'],
          ['#6cb2d6', 'Predicted trajectory'],
          [scene.yieldActive ? '#e5484d' : '#6cb2d6',
            scene.yieldActive ? 'Yield zone: OBSTACLE' : 'Sensor yield zone'],
        ];
    ctx.font = '11px system-ui, sans-serif';
    const longest = Math.max(...items.map(([, text]) => ctx.measureText(text).width));
    const boxW = Math.min(longest + 52, this.transform.w - 20);
    const boxH = items.length * 17 + 12;
    ctx.fillStyle = 'rgba(10,14,18,0.94)';
    roundRect(ctx, 10, 10, boxW, boxH, 7);
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.16)';
    ctx.stroke();
    items.forEach(([color, text], i) => {
      const y = 24 + i * 17;
      ctx.fillStyle = color;
      ctx.fillRect(20, y - 4, 14, 8);
      ctx.fillStyle = '#e6e9ec';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(text, 41, y);
    });
  }
}

function roundRect(ctx, x, y, w, h, r) {
  const rr = Math.min(r, w / 2, h / 2);
  ctx.beginPath();
  ctx.moveTo(x + rr, y);
  ctx.arcTo(x + w, y, x + w, y + h, rr);
  ctx.arcTo(x + w, y + h, x, y + h, rr);
  ctx.arcTo(x, y + h, x, y, rr);
  ctx.arcTo(x, y, x + w, y, rr);
  ctx.closePath();
}

/**
 * Draw one scrolling oscilloscope chart.
 * @param {HTMLCanvasElement} canvas
 * @param {Array<object>} history telemetry rows (oldest first)
 * @param {object} cfg { title, unit, yMin, yMax, windowS,
 *   series: [{key, label, color, dashed}], limits: [{value, label, color}] }
 */
export function drawOscilloscope(canvas, history, cfg) {
  const rect = canvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(220, Math.round(rect.width));
  const h = Math.max(90, Math.round(rect.height));
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
    canvas.width = w * dpr;
    canvas.height = h * dpr;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#0a121c';
  ctx.fillRect(0, 0, w, h);

  // Legend layout first: title + live-value items wrap onto a second row
  // on narrow dashboard widths instead of overlapping or clipping, and
  // the plot area shrinks to make room.
  const last = history[history.length - 1];
  ctx.font = 'bold 11px system-ui, sans-serif';
  const titleW = ctx.measureText(cfg.title).width;
  ctx.font = '10px ui-monospace, monospace';
  const legendItems = [];
  let lx = 8 + titleW + 14;
  let ly = 10;
  for (const s of cfg.series) {
    const val = last && Number.isFinite(last[s.key])
      ? last[s.key].toFixed(cfg.decimals ?? 1) : '--';
    const text = `${s.label} ${val}${cfg.unit}`;
    const itemW = 24 + ctx.measureText(text).width + 10;
    if (lx + itemW > w - 4 && lx > 8) { lx = 8; ly += 14; }
    legendItems.push({ series: s, text, x: lx, y: ly });
    lx += itemW;
  }
  const legendRows = Math.round((ly - 10) / 14) + 1;

  const padL = 44, padR = 8, padB = 16;
  const padT = 20 + (legendRows - 1) * 14;
  const plotW = w - padL - padR;
  const plotH = h - padT - padB;
  const { yMin, yMax } = cfg;
  const yToPx = (v) => padT + (1 - (v - yMin) / (yMax - yMin)) * plotH;

  const tEnd = history.length ? history[history.length - 1].t : 0;
  const tStart = tEnd - cfg.windowS;
  const xToPx = (t) => padL + ((t - tStart) / cfg.windowS) * plotW;

  // Grid + y axis labels (4 divisions).
  ctx.font = '10px ui-monospace, monospace';
  for (let i = 0; i <= 4; i++) {
    const v = yMin + (i / 4) * (yMax - yMin);
    const y = yToPx(v);
    ctx.strokeStyle = i === 0 ? 'rgba(255,255,255,0.28)' : 'rgba(255,255,255,0.09)';
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + plotW, y); ctx.stroke();
    ctx.fillStyle = '#9aa4ad';
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    ctx.fillText(v.toFixed(cfg.decimals ?? 1), padL - 5, y);
  }
  // Time axis labels; edge labels align inward so they never clip.
  ctx.textBaseline = 'top';
  for (let i = 0; i <= 3; i++) {
    const t = tStart + (i / 3) * cfg.windowS;
    ctx.fillStyle = '#6f8aa3';
    ctx.textAlign = i === 0 ? 'left' : i === 3 ? 'right' : 'center';
    ctx.fillText(`${Math.max(t, 0).toFixed(0)}s`, xToPx(t), padT + plotH + 3);
  }

  // Limit lines.
  for (const lim of cfg.limits ?? []) {
    if (lim.value < yMin || lim.value > yMax) continue;
    const y = yToPx(lim.value);
    ctx.strokeStyle = lim.color;
    ctx.lineWidth = 1.2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + plotW, y); ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = '9px ui-monospace, monospace';
    const lw = ctx.measureText(lim.label).width;
    ctx.fillStyle = 'rgba(10,14,18,0.85)';
    ctx.fillRect(padL + plotW - lw - 7, y - 13, lw + 6, 11);
    ctx.fillStyle = lim.color;
    ctx.textAlign = 'right'; ctx.textBaseline = 'bottom';
    ctx.fillText(lim.label, padL + plotW - 4, y - 2);
  }

  // Series.
  for (const s of cfg.series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width ?? 1.8;
    ctx.setLineDash(s.dashed ? [6, 4] : []);
    ctx.beginPath();
    let started = false;
    for (const row of history) {
      if (row.t < tStart) continue;
      const v = row[s.key];
      if (!Number.isFinite(v)) continue;
      const x = xToPx(row.t);
      const y = yToPx(Math.min(yMax, Math.max(yMin, v)));
      if (!started) { ctx.moveTo(x, y); started = true; }
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  // Title + wrapped legend with live values (layout computed above).
  ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
  ctx.font = 'bold 11px system-ui, sans-serif';
  ctx.fillStyle = '#e8f4ff';
  ctx.fillText(cfg.title, 8, 10);
  ctx.font = '10px ui-monospace, monospace';
  for (const item of legendItems) {
    ctx.strokeStyle = item.series.color;
    ctx.lineWidth = 2;
    ctx.setLineDash(item.series.dashed ? [5, 3] : []);
    ctx.beginPath();
    ctx.moveTo(item.x, item.y);
    ctx.lineTo(item.x + 16, item.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#c7dcee';
    ctx.fillText(item.text, item.x + 20, item.y);
  }
}
