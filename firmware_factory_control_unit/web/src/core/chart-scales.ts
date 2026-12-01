// The fixed scales of the charts (docs: every chart has a fixed scale - the axis never follows the values, so a
// curve keeps its meaning while it is watched). One place, so the dashboard and the detail pages agree.
// Logarithmic where a quantity spans decades: the network from idle to a burst, current and power from the
// idle board (about 0.1 A, 2 W) to the motors and compressor.

export interface FixedScale {
	min: number;
	max: number;
	log?: boolean;
}

export const SCALES = {
	/** Supply voltage [V]: USB-PD up to 20 V, external up to 24 V (INA226 bus voltage). */
	voltage: { min: 0, max: 30 },
	/** Supply current [A]: the INA226 measures up to 8 A (src/hardware.hpp). */
	current: { min: 0.01, max: 10, log: true },
	/** Supply power [W]. */
	power: { min: 0.1, max: 100, log: true },
	/** Network packets/s (received + sent). */
	packets: { min: 1, max: 10_000, log: true },
	/** Chip temperature [°C], as the ring of the dashboard. */
	temperature: { min: 20, max: 100 },
} as const satisfies Record<string, FixedScale>;
