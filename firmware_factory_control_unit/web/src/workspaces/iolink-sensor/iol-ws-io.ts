// The register block 500..599 over the FCU's WebSocket (GetRegisters with start and count, src/web.cpp; writes
// through core/registers.ts).
import { modbus } from "../../../generated/ws-protocol.ts";
import { wsRequest } from "../../core/ws-client.ts";
import { writeHolding } from "../../core/registers.ts";
import { BASE, HOLDING_COUNT, INPUT_COUNT, type RegisterIo } from "./iol-device.ts";

export const wsRegisterIo: RegisterIo = {
	async read() {
		const r = await wsRequest(
			modbus.NAMESPACE_ID,
			(correlationId) => modbus.GetRegistersRequest.encode({ holdingStart: BASE, holdingCount: HOLDING_COUNT, inputStart: BASE, inputCount: INPUT_COUNT }, correlationId),
			modbus.RegistersMessage,
		);
		if (r.holding.length < HOLDING_COUNT || r.input.length < INPUT_COUNT) throw new Error("Firmware ohne IO-Link-Sensor (Register 500..599 fehlen)");
		return { holding: r.holding, input: r.input };
	},
	write: writeHolding,
};
