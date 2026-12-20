/**
 * controller.js
 * ---------------------------------------------------------------------------
 * Pure-pursuit (lookahead) steering controller with:
 *   - speed-dependent lookahead distance and steering bound
 *   - lateral-acceleration speed limiting in curves (v <= sqrt(a_max/|k|))
 *   - cross-track (tracking) error reporting
 *   - yield-zone obstacle avoidance: the ego path ahead is sampled, and if
 *     an obstacle sits inside the yield corridor the speed command ramps
 *     to a stop before the conflict point, then restarts when it clears.
 *
 * Pure-pursuit geometry: pick a target point a lookahead distance Ld ahead
 * on the path. With alpha = bearing error to that point, the steering
 * curvature that drives the vehicle through the point is
 *     kappa = 2*sin(alpha) / Ld
 * and the bicycle-model steering angle is delta = atan(wheelbase * kappa).
 *
 * Pure logic, no DOM: Node tests import this file directly.
 * World frame: metres, x east, y north, heading CCW from +x.
 */

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
export const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/** A polyline path (optionally a closed loop) with arc-length queries. */
export class Path {
  constructor(points = [], { loop = true } = {}) {
    this.loop = loop;
    this.setPoints(points);
  }

  setPoints(points) {
    // Drop non-finite waypoints (e.g. a corrupt editor click / JSON import)
    // instead of letting NaN arc lengths poison every downstream query.
    this.points = (points ?? [])
      .filter((p) => Number.isFinite(p?.x) && Number.isFinite(p?.y))
      .map((p) => ({ x: p.x, y: p.y }));
    this.segments = [];
    this.length = 0;
    const n = this.points.length;
    const segCount = this.loop ? n : n - 1;
    for (let i = 0; i < segCount; i++) {
      const a = this.points[i];
      const b = this.points[(i + 1) % n];
      const len = Math.hypot(b.x - a.x, b.y - a.y);
      if (len < 1e-9) continue;
      this.segments.push({ a, b, len, s0: this.length });
      this.length += len;
    }
    return this;
  }

  get valid() {
    return this.points.length >= 2 && this.length > 0;
  }

  /** Point (and heading) at arc length s; wraps on loops, clamps otherwise. */
  pointAt(s) {
    if (!this.valid) return { x: 0, y: 0, heading: 0 };
    let d = this.loop
      ? ((s % this.length) + this.length) % this.length
      : clamp(s, 0, this.length);
    for (const seg of this.segments) {
      if (d <= seg.s0 + seg.len || seg === this.segments[this.segments.length - 1]) {
        const f = clamp((d - seg.s0) / seg.len, 0, 1);
        return {
          x: seg.a.x + f * (seg.b.x - seg.a.x),
          y: seg.a.y + f * (seg.b.y - seg.a.y),
          heading: Math.atan2(seg.b.y - seg.a.y, seg.b.x - seg.a.x),
        };
      }
    }
    const last = this.points[this.points.length - 1];
    return { x: last.x, y: last.y, heading: 0 };
  }

  /** Nearest point on the path to (x, y): arc length, distance, point. */
  nearest(x, y) {
    let best = { s: 0, distance: Infinity, x: 0, y: 0 };
    for (const seg of this.segments) {
      const abx = seg.b.x - seg.a.x;
      const aby = seg.b.y - seg.a.y;
      const t = clamp(((x - seg.a.x) * abx + (y - seg.a.y) * aby) / (seg.len * seg.len), 0, 1);
      const px = seg.a.x + t * abx;
      const py = seg.a.y + t * aby;
      const dist = Math.hypot(x - px, y - py);
      if (dist < best.distance) {
        best = { s: seg.s0 + t * seg.len, distance: dist, x: px, y: py };
      }
    }
    return best;
  }
}

export const DEFAULT_CONTROLLER_PARAMS = Object.freeze({
  wheelbaseM: 1.6,
  cruiseSpeedMps: 4.2,
  maxLatAccelMps2: 2.4,       // curve speed limit from lateral accel
  lookaheadBaseM: 2.2,        // Ld = base + gain * speed, clamped
  lookaheadGain: 0.85,
  lookaheadMinM: 2.6,
  lookaheadMaxM: 8.0,
  yieldCorridorHalfWidthM: 3.1, // obstacle this close to future path = conflict
  yieldHorizonM: 24,            // how far ahead to scan for conflicts
  stopGapM: 6.2,                // centre-to-centre stop gap: vehicle is
                                // 4.4 m long, so this leaves ~1.8 m clear
  comfortableDecelMps2: 1.2,    // braking profile used for the yield ramp
  maxSteerRateRadS: 1.4,        // steering slew limit (anti-oscillation)
});

export class PurePursuitController {
  constructor(waypoints = [], params = {}) {
    this.params = { ...DEFAULT_CONTROLLER_PARAMS, ...params };
    this.path = new Path(waypoints, { loop: true });
    this.prevSteeringAngle = 0;
  }

  setWaypoints(waypoints) {
    this.path.setPoints(waypoints);
  }

  /** Speed-dependent steering bound: full lock at crawl, tight at speed. */
  maxSteeringAngle(speedMps) {
    return clamp(0.62 - 0.055 * Math.abs(speedMps), 0.24, 0.62);
  }

  lookaheadDistance(speedMps) {
    const p = this.params;
    return clamp(p.lookaheadBaseM + p.lookaheadGain * Math.abs(speedMps),
      p.lookaheadMinM, p.lookaheadMaxM);
  }

  /**
   * Scan the ego path ahead for an obstacle conflict.
   * Returns the arc-length gap to the first conflict point, or Infinity.
   * Sampling the future path (instead of only the ego forward axis) is
   * what makes the vehicle yield to cross traffic at an intersection.
   */
  yieldGap(egoS, obstacles) {
    return this.yieldScan(egoS, obstacles).gap;
  }

  /**
   * Like yieldGap, but also reports the conflicting obstacle's speed and
   * predicts moving obstacles forward: cross traffic that will reach the
   * ego path at about the same time as the ego is a conflict now, not
   * only once it physically enters the corridor (by then it is too late
   * to stop clear of the intersection).
   */
  yieldScan(egoS, obstacles, egoSpeedMps = 0) {
    const p = this.params;
    let gap = Infinity;
    let obstacleSpeedMps = 0;
    const consider = (d, ob) => {
      if (d < gap) {
        gap = d;
        obstacleSpeedMps = Number.isFinite(ob.speedMps) ? ob.speedMps : 0;
      }
    };
    for (const ob of obstacles) {
      const moving = Number.isFinite(ob.speedMps) && ob.speedMps > 0.5;
      const radius = Math.max((ob.radius ?? 1.4) + p.yieldCorridorHalfWidthM - 1.4, 2.4) +
        (moving ? 1.7 : 0); // wider envelope for cross traffic
      for (let d = 0; d <= p.yieldHorizonM; d += 0.8) {
        const pt = this.path.pointAt(egoS + d);
        if (Math.hypot(ob.x - pt.x, ob.y - pt.y) <= radius) {
          consider(d, ob);
          break;
        }
      }
      // Predictive pass for moving obstacles with a known heading.
      const obSpeed = Number.isFinite(ob.speedMps) ? ob.speedMps : 0;
      if (obSpeed > 0.5 && Number.isFinite(ob.heading)) {
        for (let ft = 0.4; ft <= 6.0; ft += 0.4) {
          const fx = ob.x + Math.cos(ob.heading) * obSpeed * ft;
          const fy = ob.y + Math.sin(ob.heading) * obSpeed * ft;
          const near = this.path.nearest(fx, fy);
          if (near.distance > radius) continue;
          let ahead = near.s - egoS;
          if (this.path.loop) {
            ahead = ((ahead % this.path.length) + this.path.length) % this.path.length;
          }
          if (ahead < 0 || ahead > p.yieldHorizonM) continue;
          const egoEtaS = ahead / Math.max(egoSpeedMps, 1.5);
          const stoppedAtYield = egoSpeedMps < 0.3 && ahead <= p.stopGapM + 2;
          if (Math.abs(egoEtaS - ft) <= 1.6 || stoppedAtYield) {
            consider(ahead, ob);
            break;
          }
        }
      }
    }
    return { gap, obstacleSpeedMps };
  }

  /**
   * One control step.
   * @param {{x,y,heading}} pose ego pose [m, m, rad]
   * @param {number} speedMps current ego speed [m/s]
   * @param {Array<{x,y,radius?}>} obstacles obstacle vehicle centres
   * @returns control output incl. cmdVelRaw before BMS derating
   */
  step(pose, speedMps, obstacles = [], dt = 0.02) {
    const p = this.params;
    const poseValid = Number.isFinite(pose?.x) && Number.isFinite(pose?.y) &&
      Number.isFinite(pose?.heading) && Number.isFinite(speedMps);
    if (!poseValid) {
      // Never command motion from a corrupt pose estimate.
      return {
        cmdVelRaw: 0, steeringAngle: 0, curvature: 0, latAccelMps2: 0,
        trackingErrorM: 0, targetPoint: { x: 0, y: 0 },
        lookaheadM: 0, yieldActive: false, yieldGapM: Infinity,
        pathS: 0, reason: 'invalid pose telemetry',
      };
    }
    obstacles = (obstacles ?? []).filter(
      (o) => Number.isFinite(o?.x) && Number.isFinite(o?.y));
    if (!this.path.valid) {
      return {
        cmdVelRaw: 0, steeringAngle: 0, curvature: 0, latAccelMps2: 0,
        trackingErrorM: 0, targetPoint: { x: pose.x, y: pose.y },
        lookaheadM: 0, yieldActive: false, yieldGapM: Infinity,
        pathS: 0, reason: 'no valid path',
      };
    }

    const near = this.path.nearest(pose.x, pose.y);
    const lookahead = this.lookaheadDistance(speedMps);
    const target = this.path.pointAt(near.s + lookahead);

    // Pure-pursuit curvature from bearing error to the lookahead point.
    const alpha = wrapAngle(Math.atan2(target.y - pose.y, target.x - pose.x) - pose.heading);
    const curvature = (2 * Math.sin(alpha)) / lookahead;
    const steerBound = this.maxSteeringAngle(speedMps);
    const steerTarget = clamp(Math.atan(p.wheelbaseM * curvature), -steerBound, steerBound);
    // Slew-limit the steering command so sharp waypoint corners cannot
    // excite tick-to-tick oscillation/overshoot in the bicycle model.
    const maxDelta = p.maxSteerRateRadS * clamp(Number.isFinite(dt) ? dt : 0.02, 0, 0.1);
    const steeringAngle = this.prevSteeringAngle +
      clamp(steerTarget - this.prevSteeringAngle, -maxDelta, maxDelta);
    this.prevSteeringAngle = steeringAngle;
    const latAccelMps2 = speedMps * speedMps * curvature;

    // Speed command: cruise, limited by curve lateral acceleration, then
    // limited again by the yield braking profile v = sqrt(2*a*gap).
    let cmd = p.cruiseSpeedMps;
    let reason = 'cruise';
    if (Math.abs(curvature) > 1e-4) {
      const curveLimit = Math.sqrt(p.maxLatAccelMps2 / Math.abs(curvature));
      if (curveLimit < cmd) {
        cmd = Math.max(curveLimit, 1.1);
        reason = 'curve lateral-accel limit';
      }
    }

    const { gap, obstacleSpeedMps } = this.yieldScan(near.s, obstacles, speedMps);
    const yieldActive = Number.isFinite(gap);
    if (yieldActive) {
      const brakingGap = Math.max(gap - p.stopGapM, 0);
      // sqrt profile plus a proportional cap so plant lag cannot carry
      // the ego past the stop point into the obstacle's swept path.
      const yieldLimit = Math.min(
        Math.sqrt(2 * p.comfortableDecelMps2 * brakingGap), brakingGap * 0.8);
      if (yieldLimit < cmd) {
        cmd = yieldLimit;
        reason = gap <= p.stopGapM ? 'yield: holding for obstacle' : 'yield: braking for obstacle';
      }
    }

    return {
      // Hard no-reverse guarantee: yield logic can only slow to a stop,
      // never command motion backward into a blocking vehicle.
      cmdVelRaw: clamp(cmd, 0, p.cruiseSpeedMps),
      steeringAngle,
      curvature,
      latAccelMps2,
      trackingErrorM: near.distance,
      targetPoint: target,
      lookaheadM: lookahead,
      yieldActive,
      yieldGapM: gap,
      pathS: near.s,
      reason,
    };
  }
}

/** Constant-speed follower that drives an obstacle vehicle along a Path. */
export class PathFollower {
  constructor(waypoints, { speedMps = 2, startDistanceM = 0, loop = true } = {}) {
    this.path = new Path(waypoints, { loop });
    this.speedMps = speedMps;
    this.s = startDistanceM;
    this.stopped = false;
    this.pose = this.path.pointAt(this.s);
  }

  setWaypoints(waypoints) {
    this.path.setPoints(waypoints);
    this.pose = this.path.pointAt(this.s);
  }

  step(dt) {
    if (!this.stopped && this.path.valid) this.s += this.speedMps * dt;
    this.pose = this.path.pointAt(this.s);
    return this.pose;
  }
}
