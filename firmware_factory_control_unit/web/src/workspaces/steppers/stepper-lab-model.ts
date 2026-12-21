// The stepper test bench's logic without the DOM (stepper-lab-app.ts): what the TMC2209 status
// registers say, and the speed profile of a move as the firmware runs it (rto5s ProfileStepper:
// the same formulas). TMC2209 datasheet rev. 1.09.

export const TMC_CLOCK_HZ = 12_000_000;  // internal oscillator
export const TSTEP_STANDSTILL = 0xfffff;

/** DRV_STATUS (5.5.3). */
export interface DrvStatus {
	csActual: number;  // 0..31: the current the driver uses now, (cs+1)/32 of the full scale
	standstill: boolean;  // stst
	stealth: boolean;  // StealthChop is working
	overtemp: boolean;  // ot: shut down
	overtempWarning: boolean;  // otpw
	shortToGround: boolean;  // s2ga | s2gb
	shortLowSide: boolean;  // s2vsa | s2vsb
	openLoad: boolean;  // ola | olb (also shown in fast motion and at standstill: a hint only)
	temperature: string;  // the highest reached threshold: "<120 °C", ">120 °C" ...
}

export function decodeDrvStatus(v: number): DrvStatus {
	const bit = (n: number) => ((v >>> n) & 1) === 1;
	const t = bit(11) ? "> 157 °C" : bit(10) ? "> 150 °C" : bit(9) ? "> 143 °C" : bit(8) ? "> 120 °C" : "< 120 °C";
	return {
		csActual: (v >>> 16) & 0x1f,
		standstill: bit(31),
		stealth: bit(30),
		overtemp: bit(1),
		overtempWarning: bit(0),
		shortToGround: bit(2) || bit(3),
		shortLowSide: bit(4) || bit(5),
		openLoad: bit(6) || bit(7),
		temperature: t,
	};
}

/** PWM_SCALE (5.6): the StealthChop amplitude (pwm_scale_sum 0..255) and its automatic part (signed 9 bit). */
export function decodePwmScale(v: number): { sum: number; auto: number } {
	const a = (v >>> 16) & 0x1ff;
	return { sum: v & 0xff, auto: a >= 0x100 ? a - 0x200 : a };
}

/** Full steps per second from TSTEP (the time per 1/256 micro step in clocks); 0 at standstill. */
export function fullStepsPerSecond(tstep: number): number {
	if (tstep === 0 || tstep >= TSTEP_STANDSTILL) return 0;
	return TMC_CLOCK_HZ / (tstep * 256);
}

/** TSTEP of a velocity in full steps/s (for TPWMTHRS, TCOOLTHRS: thresholds are TSTEP values). */
export function tstepOf(fullStepsPerSecond: number): number {
	return fullStepsPerSecond <= 0 ? 0 : Math.min(TSTEP_STANDSTILL, Math.round(TMC_CLOCK_HZ / (fullStepsPerSecond * 256)));
}

/** IRUN/IHOLD/CS_ACTUAL as a share of the full scale current. */
export const currentShare = (cs: number) => (cs + 1) / 32;
/** TPOWERDOWN and IHOLDDELAY count 2^18 clocks: 21.8 ms each. */
export const delayUnitMs = (2 ** 18 / TMC_CLOCK_HZ) * 1000;

export type Shape = "linear" | "sigmoid";

export interface MoveProfile {
	startHz: number;
	cruiseHz: number;
	accel: number;  // steps/s^2 of the linear ramp; the sigmoid takes the same time and distance
	shape: Shape;
	steepness?: number;
}

/** Steps of a full ramp from the start to the cruise rate (ProfileStepper::ramp_steps). */
export function rampSteps(p: MoveProfile): number {
	return Math.ceil((p.cruiseHz ** 2 - p.startHz ** 2) / (2 * p.accel));
}

/** The step rate at ramp step s (ProfileStepper::rate). */
export function rampRate(p: MoveProfile, s: number): number {
	const S = rampSteps(p);
	if (s >= S) return p.cruiseHz;
	if (p.shape === "linear") return Math.sqrt(p.startHz ** 2 + 2 * p.accel * s);
	// The sigmoid runs over the linear ramp's time T = (vc - v0) / a and covers the same S steps:
	// find u = t/T at which s steps are done (Newton from the linear ramp's u), the rate there.
	const k = p.steepness ?? 10;
	const v0 = p.startHz, dv = p.cruiseHz - p.startHz, T = dv / p.accel;
	const sig = (x: number) => 1 / (1 + Math.exp(-x));
	const softplus = (x: number) => (x > 0 ? x + Math.log1p(Math.exp(-x)) : Math.log1p(Math.exp(x)));
	const lo = sig(-k / 2), span = sig(k / 2) - lo;
	const share = (u: number) => (sig(k * u - k / 2) - lo) / span;
	const integral = (u: number) => ((softplus(k * u - k / 2) - softplus(-k / 2)) / k - lo * u) / span;
	let u = (Math.sqrt(v0 ** 2 + 2 * p.accel * s) - v0) / p.accel / T;
	for (let i = 0; i < 6; i++) {
		u -= (T * (v0 * u + dv * integral(u)) - s) / (T * (v0 + dv * share(u)));
		u = Math.min(1, Math.max(0, u));
	}
	return v0 + dv * share(u);
}

/** The rate of every step of a move of n steps: up the ramp, cruise, down the same ramp (a
 *  triangle if n is short). */
export function moveRate(p: MoveProfile, n: number, k: number): number {
	const ramp = Math.min(rampSteps(p), Math.floor(n / 2));
	if (k < ramp) return rampRate(p, k);
	if (k >= n - ramp) return rampRate(p, n - 1 - k);
	return ramp < rampSteps(p) ? rampRate(p, ramp) : p.cruiseHz;
}

/** The speed over time of a move of n steps: about `points` samples (t in s, v in steps/s), and
 *  its duration. */
export function moveCurve(p: MoveProfile, n: number, points = 300): { t: number; v: number }[] {
	const out: { t: number; v: number }[] = [];
	const every = Math.max(1, Math.floor(n / points));
	let t = 0;
	for (let k = 0; k < n; k++) {
		const v = moveRate(p, n, k);
		if (k % every === 0 || k === n - 1) out.push({ t, v });
		t += 1 / v;
	}
	out.push({ t, v: 0 });
	return out;
}

/** What the firmware refuses (rto5s ProfileStepper::configure with a 1 MHz step timer): null if fine. */
export function profileProblem(p: MoveProfile, tickHz = 1_000_000, maxTicks = 0xffff): string | null {
	if (!(p.startHz > 0) || p.cruiseHz < p.startHz) return "Startfrequenz > 0 und ≤ Zielfrequenz";
	if (!(p.accel > 0)) return "Beschleunigung > 0";
	if (tickHz / p.cruiseHz < 10) return "Zielfrequenz zu hoch für den Schritt-Timer";
	if (Math.round(tickHz / p.startHz) > maxTicks) return `Startfrequenz zu niedrig (mindestens ${Math.ceil(tickHz / maxTicks)} Mikroschritte/s)`;
	return null;
}

// ---- sensorless homing (rto5s Tmc2209 start_homing/tick_homing, src/features/steppers/axis_config.hpp) ----

/** Full scale RMS current of the FCU's TMC2209 (Rsense 100 mOhm, vsense 0): (IRUN+1)/32 of it. */
export const FULL_SCALE_A = 1.92;
/** TCOOLTHRS during the homing: StallGuard reaches DIAG only while TSTEP <= 450. */
export const HOMING_TCOOLTHRS = 450;
/** The homing speed from which DIAG reports the stall (below it only the UART poll does): about 104 full steps/s. */
export const DIAG_MIN_SPEED = TMC_CLOCK_HZ / (HOMING_TCOOLTHRS * 256);
/** The homing first backs off for this long, then ignores StallGuard for the dead time. */
export const HOMING_BACK_OFF_MS = 800;
export const HOMING_DEAD_TIME_MS = 300;

/** RMS current of an IRUN/IHOLD value in A. */
export const rmsCurrentA = (cs: number) => currentShare(cs) * FULL_SCALE_A;

/** The IRUN for a share (default 75 %) of the motor's rated current, 0..31. */
export function irunFor(ratedA: number, share = 0.75): number {
	return Math.max(0, Math.min(31, Math.round((ratedA * share * 32) / FULL_SCALE_A - 1)));
}

/** SGTHRS between the free run and the end stop: the stall fires at SG_RESULT <= 2·SGTHRS, so the
 *  threshold sits halfway between SG_free and SG_stall: 2·SGTHRS = (SG_free + SG_stall) / 2. */
export function sgThrsSuggestion(sgFree: number, sgStall: number): number {
	return Math.max(0, Math.min(255, Math.round((sgFree + sgStall) / 4)));
}

/** A homing timeout for a stroke: travel at the homing speed plus back-off and dead time, 30 % margin,
 *  rounded up to 500 ms. */
export function homingTimeoutMs(strokeMm: number, mmPerRev: number, speedFs: number, fullStepsPerRev = 200): number {
	const mmPerS = (Math.abs(speedFs) / fullStepsPerRev) * mmPerRev;
	if (!(mmPerS > 0)) return 0;
	const ms = ((strokeMm / mmPerS) * 1000 + HOMING_BACK_OFF_MS + HOMING_DEAD_TIME_MS) * 1.3;
	return Math.ceil(ms / 500) * 500;
}

export interface HomingParams {
	speed: number;  // full steps/s, sign: direction as a manual move (negative: as negative steps)
	sgThrs: number;
	timeoutMs: number;
}

/** What the firmware refuses (homing_problem in axis_config.hpp): null if fine. */
export function homingProblem(h: HomingParams): string | null {
	if (h.speed === 0) return "Geschwindigkeit 0";
	if (Math.abs(h.speed) > 2000) return "Geschwindigkeit über 2000 VS/s";
	if (h.timeoutMs < 500) return "Timeout unter 500 ms";
	if (h.timeoutMs > 0xffff) return "Timeout über 65535 ms";
	return null;
}

/** Why the stall stop does not watch a move with this cruise speed (stall_stop_watches in axis_config.hpp):
 *  null if it does, or if it is off. */
export function stallStopHint(on: boolean, minFs: number, cruiseFs: number): string | null {
	if (!on || cruiseFs >= minFs) return null;
	return `Das Fahrprofil fährt mit ${Math.round(cruiseFs)} VS/s, langsamer als die Mindestgeschwindigkeit ${minFs} VS/s: der Blockade-Stopp wertet diese Fahrten nicht aus.`;
}

/** What a SG_RESULT recording of a homing (or measurement) shows: the lowest value, when it first fell to
 *  the stall threshold (SG_RESULT <= 2·SGTHRS; null: never), and how many points were at or below it. */
export interface TraceSummary {
	min: number;
	max: number;
	firstStallMs: number | null;
	stallPoints: number;
}
export function traceSummary(tMs: readonly number[], sg: readonly number[], sgThrs: number): TraceSummary {
	const limit = 2 * sgThrs;
	let min = Infinity, max = -Infinity, firstStallMs: number | null = null, stallPoints = 0;
	sg.forEach((v, i) => {
		min = Math.min(min, v);
		max = Math.max(max, v);
		if (v <= limit) {
			stallPoints++;
			if (firstStallMs === null) firstStallMs = tMs[i];
		}
	});
	return sg.length ? { min, max, firstStallMs, stallPoints } : { min: 0, max: 0, firstStallMs: null, stallPoints: 0 };
}

/** The software limits in full steps for the page, from the status (micro steps). */
export function strokeText(limited: boolean, minUs: number, maxUs: number, micro: number): string {
	return limited ? `${Math.round(minUs / micro)} … ${Math.round(maxUs / micro)} VS` : "keine";
}