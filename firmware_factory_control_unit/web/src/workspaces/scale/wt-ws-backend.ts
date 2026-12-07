// The WT-40 of the FCU: its register block 400..499 (schema/register_map/WeighingTransmitter.cs) over the
// binary WebSocket (core/registers.ts). Only this file knows the register names.
import { modbus } from "../../../generated/ws-protocol.ts";
import { regValue, writeRegister, type RegisterValues } from "../../core/registers.ts";
import { wsRequest } from "../../core/ws-client.ts";
import type { Config } from "./wt-core.ts";
import type { CommandArgs, WtBackend, WtView } from "./wt-device.ts";

const CFG: [keyof Config | `${"setpoint" | "hysteresis" | "outCfg"}${0 | 1 | 2}`, string][] = [
	["fullScale", "WT_FULL_SCALE"], ["sensitivity", "WT_SENSITIVITY"], ["division", "WT_DIVISION"], ["unit", "WT_UNIT"],
	["maxCapacity", "WT_MAX_CAPACITY"], ["filter", "WT_FILTER"], ["stabRange", "WT_STABILITY_RANGE"], ["stabTime", "WT_STABILITY_TIME"],
	["zeroRange", "WT_ZERO_RANGE"], ["zeroTracking", "WT_ZERO_TRACKING"], ["powerOnZero", "WT_POWER_ON_ZERO"], ["underload", "WT_UNDERLOAD"],
	["setpoint0", "WT_SETPOINT1"], ["setpoint1", "WT_SETPOINT2"], ["setpoint2", "WT_SETPOINT3"],
	["hysteresis0", "WT_HYSTERESIS1"], ["hysteresis1", "WT_HYSTERESIS2"], ["hysteresis2", "WT_HYSTERESIS3"],
	["outCfg0", "WT_OUTPUT1_CONFIG"], ["outCfg1", "WT_OUTPUT2_CONFIG"], ["outCfg2", "WT_OUTPUT3_CONFIG"],
	["inCfg", "WT_INPUT_CONFIG"], ["analogCfg", "WT_ANALOG_CONFIG"], ["analogZero", "WT_ANALOG_ZERO"], ["analogFull", "WT_ANALOG_FULL_SCALE"],
];

function getCfg(c: Config, key: string): number {
	const m = /^(setpoint|hysteresis|outCfg)(\d)$/.exec(key);
	return m ? (c[m[1] as "setpoint"] as number[])[Number(m[2])] : (c[key as keyof Config] as number);
}
function setCfg(c: Config, key: string, v: number): void {
	const m = /^(setpoint|hysteresis|outCfg)(\d)$/.exec(key);
	if (m) (c[m[1] as "setpoint"] as number[])[Number(m[2])] = v;
	else (c as unknown as Record<string, number>)[key] = v;
}

const BLOCK_START = 400, BLOCK_COUNT = 100;

/** Only the block 400..499 of both tables, in one request (the page is polled every 200 ms; all registers
 *  would take two requests of 1.2 kB each). The arrays keep the absolute addresses, so regValue() works. */
async function fetchBlock(): Promise<RegisterValues> {
	const resp = await wsRequest(
		modbus.NAMESPACE_ID,
		(correlationId) => modbus.GetRegistersRequest.encode({ holdingStart: BLOCK_START, holdingCount: BLOCK_COUNT, inputStart: BLOCK_START, inputCount: BLOCK_COUNT }, correlationId),
		modbus.RegistersMessage,
	);
	const holding: number[] = [], input: number[] = [];
	holding.length = BLOCK_START; input.length = BLOCK_START;
	holding.push(...resp.holding);
	input.push(...resp.input);
	return { holding, input };
}

export class WtWsBackend implements WtBackend {
	readonly kind = "fcu";
	private last: RegisterValues | null = null;
	private t0 = performance.now();

	async read(): Promise<WtView> {
		const r = await fetchBlock();
		this.last = r;
		const v = (name: string) => regValue(r, name) ?? 0;
		const status = v("WT_STATUS");
		const cfg = {} as Config;
		cfg.setpoint = [0, 0, 0]; cfg.hysteresis = [0, 0, 0]; cfg.outCfg = [0, 0, 0];
		for (const [key, name] of CFG) setCfg(cfg, key, v(name));
		return {
			online: true, status, ext: v("WT_EXT_STATUS"),
			gross: v("WT_GROSS_SIGNED"), net: v("WT_NET_SIGNED"), raw: v("WT_RAW_COUNTS"), signal: v("WT_SIGNAL"), analog: v("WT_ANALOG_VALUE"),
			outputs: v("WT_OUTPUTS"), inputs: v("WT_INPUTS"), result: v("WT_COMMAND_RESULT"),
			calZero: v("WT_CALIBRATION_ZERO"), calSpan: v("WT_CALIBRATION_SPAN"), zeroOffset: v("WT_ZERO_OFFSET"), tare: v("WT_TARE"),
			exchange: v("WT_EXCHANGE"), calWeight: v("WT_CALIBRATION_WEIGHT"), presetTare: v("WT_PRESET_TARE"),
			signalSource: v("WT_SIGNAL_SOURCE"), faults: v("WT_FAULT_SIMULATION"), terminals: v("WT_INPUT_TERMINALS"),
			cfg, t: (performance.now() - this.t0) / 1000,
		};
	}

	async command(code: number, a: CommandArgs = {}): Promise<void> {
		if (a.calWeight !== undefined) await writeRegister("WT_CALIBRATION_WEIGHT", a.calWeight);
		if (a.presetTare !== undefined) await writeRegister("WT_PRESET_TARE", a.presetTare);
		if (a.exchange !== undefined) await writeRegister("WT_EXCHANGE", a.exchange);
		await writeRegister("WT_COMMAND", code);
	}

	/** Writes only the settings that changed (each one register write; the FCU checks and restores invalid ones). */
	async setConfig(c: Config): Promise<void> {
		const cur = this.last;
		for (const [key, name] of CFG) {
			const want = getCfg(c, key);
			if (cur && regValue(cur, name) === want) continue;
			await writeRegister(name, want);
		}
	}
	setTerminals(bits: number) { return writeRegister("WT_INPUT_TERMINALS", bits); }
	setFaults(bits: number) { return writeRegister("WT_FAULT_SIMULATION", bits); }
	setSignalSource(s: number) { return writeRegister("WT_SIGNAL_SOURCE", s); }
	setSimulatedRaw(raw: number) { return writeRegister("WT_SIMULATED_RAW", raw); }
	setRemoteOutputs(bits: number) { return writeRegister("WT_OUTPUTS", bits); }
}
