import type { AnalysisResult } from "../../types/analysis";
import { FEET } from "../../types/common";
import type { Foot } from "../../types/common";
import { contactAt } from "../analysis/series";
import { logicalContacts, logicalContactsForFoot } from "../analysis/loop";

/** Body-center motion implied by the planted soles, measured against the shared ground. */
export interface ContactBodyTrack {
  times: Float32Array;
  /** World XY velocity, 2 floats per sample. */
  velocity: Float32Array;
  /** World XY displacement integrated from the velocity, 2 floats per sample. */
  displacement: Float32Array;
  /** Unit travel direction in world XY. */
  direction: [number, number];
  /** Peak measured speed, m/s; zero when the clip has no usable sole motion. */
  peakSpeedMps: number;
}

/** Optional overrides for the shared ground and body travel axis. */
export interface ContactBodyOptions {
  /** Shared ground velocity resolved by the contact pin solve, world XY, m/s. */
  ground?: [number, number] | null;
  /** Unit body travel direction, world XY. */
  direction?: readonly [number, number] | null;
  /** True when the clip repeats, so one constant treadmill speed holds every frame. */
  loop?: boolean;
}

/** Minimum speed that counts as a real contact-implied body motion. */
const MIN_CONTACT_SPEED_MPS = 0.05;
/** Shared-ground speed below this cannot define a treadmill. */
const MIN_GROUND_SPEED_MPS = 1e-6;

function normalize2(value: readonly [number, number]): [number, number] | null {
  const length = Math.hypot(value[0], value[1]);
  if (!(length > 1e-9)) return null;
  return [value[0] / length, value[1] / length];
}

/**
 * Body travel direction the planted feet imply, world XY.
 *
 * A stance pin is the constant translation of the foot patch: the body moves opposite it, and the
 * foot's own yaw cancels in the fit. The duration-weighted sum is a vote, so a stance that merely
 * twists in place cancels instead of tilting the axis toward its probe arc. A clip whose stances
 * cancel to zero has no travel axis, which is the correct answer for a pure pivot.
 */
export function measurePinTravelDirection(analysis: AnalysisResult): [number, number] | null {
  if (analysis.rootMotionDetected === "root-motion") {
    const series = analysis.series;
    const last = series.sampleCount - 1;
    if (last < 1) return null;
    return normalize2([
      (series.rootPosition[last * 3] ?? 0) - (series.rootPosition[0] ?? 0),
      (series.rootPosition[last * 3 + 1] ?? 0) - (series.rootPosition[1] ?? 0),
    ]);
  }
  let x = 0;
  let y = 0;
  for (const stance of logicalContacts(analysis.contacts)) {
    const pin = stance.anchor.pinVelocity;
    if (pin === undefined || stance.anchor.pinValid !== true) continue;
    const weight = Math.max(0, stance.anchor.durationS);
    x -= pin[0] * weight;
    y -= pin[1] * weight;
  }
  return normalize2([x, y]);
}

/** Shared travel direction: opposite the shared ground, or the root net direction. */
function travelDirection(
  analysis: AnalysisResult,
  ground: readonly [number, number],
): [number, number] {
  const series = analysis.series;
  if (analysis.rootMotionDetected === "root-motion" && series.sampleCount > 1) {
    const last = series.sampleCount - 1;
    const root = normalize2([
      (series.rootPosition[last * 3] ?? 0) - (series.rootPosition[0] ?? 0),
      (series.rootPosition[last * 3 + 1] ?? 0) - (series.rootPosition[0] ?? 0),
    ]);
    if (root !== null) return root;
  }
  const backward = normalize2([-ground[0], -ground[1]]);
  return backward ?? [1, 0];
}

/**
 * Body speed the loaded feet imply at one sample of a one-shot clip, m/s.
 *
 * The lower contact probe is the point the generator fits, so the replay and the rows read one
 * speed. The slowest loaded foot is the one most nearly planted; in double support the other foot
 * may already roll or lift. A one-shot has no single treadmill, so the clip-wide shared ground
 * cannot set this speed: its stable plant may be a much faster push than the entry step.
 */
function oneShotProbeSpeedAt(
  analysis: AnalysisResult,
  index: number,
  direction: readonly [number, number],
): number | null {
  const series = analysis.series;
  const count = series.sampleCount;
  const before = Math.max(0, index - 1);
  const after = Math.min(count - 1, index + 1);
  const span = (series.times[after] ?? 0) - (series.times[before] ?? 0);
  if (!(span > 0)) return null;
  const speeds: number[] = [];
  for (const foot of FEET) {
    if (series.feet[foot].contact[index] !== 1) continue;
    // The pivot series is the foot's translation; the pose yaw is already removed. Reading the
    // raw probe position would fold the foot's twist into the body speed.
    const pivot = series.feet[foot].pivotVelocity;
    if (pivot !== undefined) {
      const speed = -(pivot[index * 2]! * direction[0] + pivot[index * 2 + 1]! * direction[1]);
      if (Number.isFinite(speed)) speeds.push(Math.max(0, speed));
      continue;
    }
    const position = series.feet[foot].position;
    const vx = ((position[after * 3] ?? 0) - (position[before * 3] ?? 0)) / span;
    const vy = ((position[after * 3 + 1] ?? 0) - (position[before * 3 + 1] ?? 0)) / span;
    const speed = -(vx * direction[0] + vy * direction[1]);
    if (Number.isFinite(speed)) speeds.push(Math.max(0, speed));
  }
  return speeds.length === 0 ? null : Math.min(...speeds);
}

/** One loaded foot at a sample: its robust pin speed along the travel axis. */
function pinSpeedAt(
  analysis: AnalysisResult,
  foot: Foot,
  time: number,
  direction: readonly [number, number],
): number | null {
  const interval = contactAt(analysis, foot, time);
  if (interval === null) return null;
  // A wrapped stance has two raw fragments; the anchor carries the real touchdown pin. Reading
  // the head fragment's own pin would make the target step inside one contact.
  const stance = logicalContactsForFoot(analysis.contacts, foot)
    .find((entry) => entry.fragments.includes(interval));
  const pin = stance?.anchor.pinVelocity ?? interval.pinVelocity;
  if (pin === undefined) return null;
  // The pin is the sole retreat; the body moves opposite it.
  return -(pin[0] * direction[0] + pin[1] * direction[1]);
}

/**
 * Body speed implied by the grounded sole points over one loop cycle.
 *
 * A lateral walk or jog does not keep one constant body speed: the trailing foot can retreat
 * slower or faster than the leading one, and a jog can brake on one stance while the other drives.
 * The lowest skinned sole point is the material point on the floor, so its per-sample motion is the
 * body speed that keeps it planted. Landing and lift-off frames are trimmed (the contact point
 * hands off there), the flight between stances interpolates, and a circular median removes the
 * remaining probe noise. This profile, not one constant treadmill speed, is the reference the
 * generated rows must reproduce.
 */
export function measureLoopSpeedProfile(
  analysis: AnalysisResult,
  direction: readonly [number, number],
): Float64Array | null {
  const series = analysis.series;
  const count = series.sampleCount;
  const dt = series.sampleRate > 0 ? 1 / series.sampleRate : 0;
  if (count < 2 || !(dt > 0)) return null;
  const raw = new Float64Array(count);
  raw.fill(Number.NaN);
  let measured = 0;
  for (const contact of logicalContacts(analysis.contacts)) {
    const samples = series.feet[contact.foot];
    const pivot = samples.pivotVelocity;
    if (pivot === undefined) continue;
    for (const fragment of contact.fragments) {
      const length = fragment.endIndex - fragment.startIndex + 1;
      if (length < 3) continue;
      // A landing or lift-off frame reads the rolling edge of the foot, not the floor. Trim up to
      // one source frame at each end; short contacts keep their middle half.
      const trim = Math.min(4, Math.max(1, Math.floor(length * 0.25)));
      for (let index = fragment.startIndex + trim; index <= fragment.endIndex - trim; index += 1) {
        const speed = -(pivot[index * 2]! * direction[0] + pivot[index * 2 + 1]! * direction[1]);
        if (!Number.isFinite(speed)) continue;
        const current = raw[index] ?? Number.NaN;
        raw[index] = Number.isFinite(current) ? (current + speed) * 0.5 : speed;
        measured += 1;
      }
    }
  }
  if (measured === 0) return null;
  // Interpolate every flight and trim gap between the nearest known stance samples. A loop is
  // circular, so the leading gap interpolates from the last known sample of the cycle.
  const known: number[] = [];
  for (let index = 0; index < count; index += 1) {
    if (Number.isFinite(raw[index] ?? Number.NaN)) known.push(index);
  }
  if (known.length === 0) return null;
  for (let position = 0; position < known.length; position += 1) {
    const from = known[position] as number;
    const to = known[(position + 1) % known.length] as number;
    const span = (to - from + count) % count;
    if (span <= 1) continue;
    const fromValue = raw[from] ?? 0;
    const toValue = raw[to] ?? fromValue;
    for (let step = 1; step < span; step += 1) {
      const index = (from + step) % count;
      raw[index] = fromValue + (toValue - fromValue) * (step / span);
    }
  }
  // Circular five-sample median smooths a single probe hand-off without flattening a stance ramp.
  const filtered = new Float64Array(count);
  for (let index = 0; index < count; index += 1) {
    const window: number[] = [];
    for (let offset = -2; offset <= 2; offset += 1) {
      window.push(raw[(index + offset + count) % count] ?? 0);
    }
    window.sort((left, right) => left - right);
    filtered[index] = window[Math.floor(window.length / 2)] ?? 0;
  }
  return filtered;
}

/** Mean of a per-sample speed profile. */
export function meanProfileSpeed(profile: ArrayLike<number>): number {
  let total = 0;
  for (let index = 0; index < profile.length; index += 1) {
    const speed = profile[index];
    if (speed === undefined || !Number.isFinite(speed)) continue;
    total += speed;
  }
  return profile.length > 0 ? total / profile.length : 0;
}

/**
 * Reference speed of a drive/support loop that CBL can actually replay.
 *
 * Used when only the faster stance is a stable pin and the slow support pin is far below it. The
 * measured profile interpolates during flight, but CBL has no air impulse: the body keeps the
 * speed it left the stance with. Blending with a held-exit profile keeps each stance's own speed
 * and makes the cycle the mean of the interpolated and held integrals, so the support can brake
 * after touchdown instead of sliding the whole speed difference.
 */
function blendRoleProfile(profile: Float64Array, analysis: AnalysisResult): Float64Array {
  const count = profile.length;
  const plateau = new Float64Array(count);
  const active = new Uint8Array(count);
  for (const contact of logicalContacts(analysis.contacts)) {
    const values: number[] = [];
    for (const fragment of contact.fragments) {
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        const value = profile[index];
        if (value !== undefined && Number.isFinite(value)) values.push(value);
      }
    }
    if (values.length === 0) continue;
    values.sort((left, right) => left - right);
    const stanceSpeed = values[Math.floor(values.length / 2)] ?? 0;
    for (const fragment of contact.fragments) {
      for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
        plateau[index] = stanceSpeed;
        active[index] = 1;
      }
    }
  }
  // A wrapped stance is active at the clip start, so seed the held speed from the last active
  // sample of the previous cycle.
  let held = 0;
  for (let index = count - 1; index >= 0; index -= 1) {
    if (active[index] === 1) {
      held = plateau[index] ?? 0;
      break;
    }
  }
  const blended = new Float64Array(count);
  for (let index = 0; index < count; index += 1) {
    if (active[index] === 1) held = plateau[index] ?? held;
    blended[index] = ((profile[index] ?? 0) + held) * 0.5;
  }
  return blended;
}

/**
 * True when the stances demand materially different body speeds.
 *
 * A symmetric walk's two stances share one speed within noise; a jog can brake on one stance and
 * drive on the other. The reference for a symmetric loop stays one constant treadmill speed so
 * the rows keep the gait symmetric.
 */
export function isRoleLoop(means: readonly number[]): boolean {
  if (means.length < 2) return false;
  const strongest = Math.max(...means);
  const weakest = Math.min(...means);
  return strongest > weakest * 1.15 && strongest - weakest > 0.05;
}

/**
 * Build the body-center speed that keeps the loaded sole still against the shared ground.
 *
 * A repeating in-place clip is a treadmill: the planted sole follows the shared ground. A
 * symmetric loop holds one constant speed; a drive/support loop carries a different speed per
 * stance, because the body brakes through the support and re-accelerates through the drive. A role
 * reference follows the measured profile; when only the faster stance is a stable pin and the
 * support pin is far slower, it blends in a held-exit profile so the cycle is reachable by CBL:
 * the replay has no air impulse and cannot interpolate between stance speeds. A single
 * stance pin is only a noisy witness; on backward and strafe plants a secondary or unstable pin
 * can differ from the floor by more than the body moves, and using it turns measurement error
 * into a large per-limb impulse.
 *
 * A one-shot clip is not periodic and has no single treadmill: an entry step, a push, and a turn
 * each imply a different speed. Its reference therefore reads the loaded feet at every sample and
 * keeps the slowest one, which is the foot that must stay planted; the shared ground supplies only
 * the direction. A flight gap holds the speed the body left with, because CBL has no air impulse.
 * The first pose's speed is therefore its entry step's speed, not a later push plant's speed.
 */
export function buildContactBodyTrack(
  analysis: AnalysisResult,
  options: ContactBodyOptions = {},
): ContactBodyTrack | null {
  const series = analysis.series;
  const count = series.sampleCount;
  if (count < 2) return null;
  const ground = options.ground ?? analysis.groundVelocity ?? [0, 0];
  const loop = options.loop ?? analysis.loop.mode === "loop";
  // A one-shot's plants need not share one ground, so the shared ground cannot name its travel
  // axis: a slow support plant would drag the axis of the later push. Vote over the stance pins
  // instead, and fall back to the shared ground when the plants cancel (a pivot).
  const measuredDirection = !loop && analysis.rootMotionDetected === "in-place"
    ? measurePinTravelDirection(analysis)
    : null;
  const direction = normalize2(options.direction ?? measuredDirection ?? travelDirection(analysis, ground));
  if (direction === null) return null;
  const groundSpeed = Math.hypot(ground[0], ground[1]);
  const groundedSpeed = -(ground[0] * direction[0] + ground[1] * direction[1]);
  const constantTreadmill =
    loop &&
    analysis.rootMotionDetected !== "root-motion" &&
    groundSpeed > MIN_GROUND_SPEED_MPS &&
    groundedSpeed > MIN_GROUND_SPEED_MPS;
  // A loop is not necessarily one constant treadmill speed. When the skinned sole points are
  // available, their grounded-point motion gives the per-sample reference the rows must follow;
  // a lateral walk and a drive/support jog both vary speed inside the cycle.
  const profile = loop && analysis.rootMotionDetected !== "root-motion"
    ? measureLoopSpeedProfile(analysis, direction)
    : null;
  // Classify on the per-stance profile mean, not the pin slope: a rolling sole biases the slope,
  // and a sign flip in one wrapped pin would fake a huge split. The mean is the body speed the
  // stance actually needs.
  const stanceMeans: number[] = [];
  if (profile !== null) {
    for (const contact of logicalContacts(analysis.contacts)) {
      let total = 0;
      let count = 0;
      for (const fragment of contact.fragments) {
        for (let index = fragment.startIndex; index <= fragment.endIndex; index += 1) {
          const speed = profile[index];
          if (speed === undefined || !Number.isFinite(speed)) continue;
          total += speed;
          count += 1;
        }
      }
      if (count > 0) stanceMeans.push(total / count);
    }
  }
  // A non-role loop keeps one treadmill speed. When exactly one stance is a stable plant, its
  // pin is the only clean witness of the floor; otherwise average the stance means. A role loop
  // ignores that single speed and follows its measured stance profile, or the blend below.
  const stablePins: number[] = [];
  const unstablePins: number[] = [];
  for (const contact of logicalContacts(analysis.contacts)) {
    const pin = contact.anchor.pinVelocity;
    if (pin === undefined) continue;
    const speed = -(pin[0] * direction[0] + pin[1] * direction[1]);
    if (!Number.isFinite(speed) || !(speed > 0.05)) continue;
    if (contact.anchor.stable === true) stablePins.push(speed);
    else unstablePins.push(speed);
  }
  // A role loop follows the measured stance speeds even when only one foot is a stable pin.
  // Pinning the whole loop to that foot would make the other stance slide by the speed
  // difference, which is the single-leg slide the role fit exists to remove.
  const roleLoop = profile !== null && isRoleLoop(stanceMeans);
  // The profile interpolates between the two stance speeds during flight. That model is reachable
  // while both stances are clean plants; when the only stable pin is the faster stance and the
  // other pin is far slower, the interpolation asks the body to change speed without a plant.
  // Blend in the held-exit model there, so the support brakes after touchdown instead of sliding.
  const unstableSupport = stablePins.length === 1 &&
    unstablePins.length > 0 &&
    Math.max(...stablePins) > Math.max(...unstablePins) * 1.5;
  const roleReference = roleLoop && profile !== null
    ? unstableSupport ? blendRoleProfile(profile, analysis) : profile
    : null;
  // The analyzer refines the floor when every stance reads unstable; that refined speed is the
  // contact-mean witness and must win over a single stable pin, which on a wrapped backward walk is
  // the short seam fragment of a rolling stance and reads far below the treadmill.
  if (profile === null && !constantTreadmill && !analysis.contacts.some(
    (contact) => contact.pinValid === true && contact.pinVelocity !== undefined,
  )) {
    return null;
  }
  const dtStart = series.times[1] ?? 0;
  const dt = dtStart > 0 ? dtStart : 1 / Math.max(1, series.sampleRate);
  const raw = new Float64Array(count);
  const oneShotReference = !loop && analysis.rootMotionDetected !== "root-motion";
  // A clip that opens in flight carries the first plant's speed into that flight; the shared
  // ground of a different, later plant would start it at the wrong speed.
  let firstProbeSpeed = Math.max(0, groundedSpeed);
  if (oneShotReference) {
    for (let index = 0; index < count; index += 1) {
      const probe = oneShotProbeSpeedAt(analysis, index, direction);
      if (probe === null) continue;
      firstProbeSpeed = probe;
      break;
    }
  }

  for (let index = 0; index < count; index += 1) {
    if (roleReference !== null) {
      raw[index] = roleReference[index] ?? 0;
      continue;
    }
    if (profile !== null) {
      // The animation does not hold one treadmill speed: a strafe or a backward walk can run 4 m/s
      // and then 2 m/s inside one cycle. The measured per-sample profile is the body motion the
      // rows must reproduce, so it is the reference for every loop, not one constant speed.
      raw[index] = profile[index] ?? 0;
      continue;
    }
    if (constantTreadmill) {
      raw[index] = groundedSpeed;
      continue;
    }
    if (oneShotReference) {
      const probe = oneShotProbeSpeedAt(analysis, index, direction);
      raw[index] = probe === null
        ? index > 0 ? raw[index - 1] ?? 0 : firstProbeSpeed
        : probe;
      continue;
    }
    const time = series.times[index] ?? index * dt;
    const speeds: number[] = [];
    for (const foot of FEET) {
      const speed = pinSpeedAt(analysis, foot, time, direction);
      if (speed !== null) speeds.push(speed);
    }
    let speed: number;
    if (speeds.length === 1) {
      speed = speeds[0] as number;
    } else if (speeds.length >= 2) {
      // The two feet disagree; use the shared ground, as the contact model does.
      speed = groundedSpeed;
    } else {
      speed = index > 0 ? raw[index - 1] ?? 0 : groundedSpeed;
    }
    raw[index] = Number.isFinite(speed) ? speed : 0;
  }

  // A three-sample median removes the single-frame probe jump without erasing the touchdown dip.
  const filtered = new Float64Array(count);
  for (let index = 0; index < count; index += 1) {
    const a = raw[Math.max(0, index - 1)] ?? 0;
    const b = raw[index] ?? 0;
    const c = raw[Math.min(count - 1, index + 1)] ?? 0;
    filtered[index] = Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
  }

  const velocity = new Float32Array(count * 2);
  const displacement = new Float32Array(count * 2);
  let x = 0;
  let y = 0;
  let previousX = 0;
  let previousY = 0;
  let peak = 0;
  for (let index = 0; index < count; index += 1) {
    const speed = filtered[index] ?? 0;
    const vx = direction[0] * speed;
    const vy = direction[1] * speed;
    velocity[index * 2] = vx;
    velocity[index * 2 + 1] = vy;
    peak = Math.max(peak, Math.abs(speed));
    if (index > 0) {
      const step = (series.times[index] ?? index * dt) - (series.times[index - 1] ?? (index - 1) * dt);
      x += (previousX + vx) * 0.5 * step;
      y += (previousY + vy) * 0.5 * step;
    }
    displacement[index * 2] = x;
    displacement[index * 2 + 1] = y;
    previousX = vx;
    previousY = vy;
  }
  return {
    times: series.times,
    velocity,
    displacement,
    direction,
    peakSpeedMps: peak >= MIN_CONTACT_SPEED_MPS ? peak : 0,
  };
}