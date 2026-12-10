// The USB charging protocol of the supply (register PWR_PD_PROTOCOL, the layout of the CH224Q's status
// register 0x09: bit 0 BC, 1 QC2, 2 QC3, 3 PD, 4 EPR handshaken; bit 5 the adapter offers EPR, bit 6 AVS)
// as a line for the dashboard.

const HANDSHAKEN: readonly [number, string][] = [[4, "PD EPR"], [3, "PD"], [2, "QC3"], [1, "QC2"], [0, "BC 1.2"]];

/** PWR_PD_STATUS as words: 0 contract held, 1 connected but the voltage not set, 2 no USB-PD adapter. */
export function pdStatusText(status: number | undefined): string {
	return status === 0 ? "Vertrag steht" : status === 1 ? "verbunden, Spannung nicht einstellbar" : status === 2 ? "kein USB-PD-Netzteil" : "–";
}

/** "PD", "PD EPR", "QC3", ... and what the adapter offers besides; "–" without a value, "keines" for none. */
export function chargeProtocolText(bits: number | undefined): string {
	if (bits === undefined) return "–";
	const active = HANDSHAKEN.find(([bit]) => (bits & (1 << bit)) !== 0)?.[1] ?? "keines";
	const offers = [(bits & (1 << 5)) !== 0 ? "EPR" : "", (bits & (1 << 6)) !== 0 ? "AVS" : ""].filter(Boolean);
	return offers.length ? `${active} (Netzteil bietet ${offers.join(", ")})` : active;
}
