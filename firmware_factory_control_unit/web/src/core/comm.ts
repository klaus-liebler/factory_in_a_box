// The communication links of the device (schema/best_binary_buffers/comm.cs, src/comm.cpp): names and states
// as text, and the message rates, which the browser computes from two answers.
import { comm, mqtt } from "../../generated/ws-protocol.ts";
import { alStateText } from "./ethercat.ts";
import { mqttStatusText } from "./mqtt.ts";
import { wsRequest } from "./ws-client.ts";

export type CommStatus = comm.StatusResponse.Payload;
export type CommLink = CommStatus["links"][number];
export type CommClient = CommStatus["clients"][number];

export function fetchCommStatus(): Promise<CommStatus> {
	return wsRequest(comm.NAMESPACE_ID, (id) => comm.StatusRequest.encode({}, id), comm.StatusResponse);
}

export const PROTOCOL_NAMES: Record<number, string> = {
	[comm.Protocol.EtherCat]: "EtherCAT",
	[comm.Protocol.CanOpen]: "CANopen",
	[comm.Protocol.OpcUa]: "OPC UA",
	[comm.Protocol.ModbusTcp]: "Modbus TCP",
	[comm.Protocol.ModbusRtu]: "Modbus RTU",
	[comm.Protocol.Mqtt]: "MQTT",
	[comm.Protocol.Bacnet]: "BACnet/IP",
	[comm.Protocol.Https]: "Web-Oberfläche",
};

export const TRANSPORT_NAMES: Record<number, string> = {
	[comm.Transport.None]: "–",
	[comm.Transport.Ethernet]: "Ethernet",
	[comm.Transport.UsbNcm]: "USB-NCM",
	[comm.Transport.UsbCdc]: "USB-CDC",
	[comm.Transport.Can]: "CAN",
	[comm.Transport.EtherCatPorts]: "EtherCAT-Ports",
};

export const STATE_NAMES: Record<number, string> = {
	[comm.LinkState.Off]: "aus",
	[comm.LinkState.Down]: "getrennt",
	[comm.LinkState.Ready]: "bereit",
	[comm.LinkState.Active]: "aktiv",
	[comm.LinkState.Error]: "Störung",
};

const NMT_STATES: Record<number, string> = { 0x00: "Initialisierung", 0x04: "STOPPED", 0x05: "OPERATIONAL", 0x7f: "PRE-OPERATIONAL" };

/** The protocol's own state ("" if it has none, or the link is off). */
export function detailText(l: CommLink): string {
	if (l.state === comm.LinkState.Off) return "";
	switch (l.protocol) {
		case comm.Protocol.EtherCat: return l.detail === 0 ? "" : alStateText(l.detail);
		case comm.Protocol.CanOpen: return NMT_STATES[l.detail] ?? "?";
		case comm.Protocol.Mqtt: return mqttStatusText({ state: l.detail as mqtt.State, lastError: 0, connections: 0, published: 0, received: 0 });
		default: return "";
	}
}

const NEVER = 0xffffffff;

/** "nie", "gerade eben", "vor 12 s", "vor 5 min", "vor 3 h" */
export function idleText(idleMs: number): string {
	if (idleMs === NEVER) return "nie";
	const s = Math.floor(idleMs / 1000);
	if (s < 2) return "gerade eben";
	if (s < 120) return `vor ${s} s`;
	if (s < 7200) return `vor ${Math.floor(s / 60)} min`;
	return `vor ${Math.floor(s / 3600)} h`;
}

export function ipText(address: number): string {
	return address === 0 ? "–" : [24, 16, 8, 0].map((shift) => (address >>> shift) & 0xff).join(".");
}

/** One link over time. MQTT changes its transport with the route to the broker, so it is not part of its key. */
export function linkKey(l: CommLink): string {
	return l.protocol === comm.Protocol.Mqtt ? `${l.protocol}` : `${l.protocol}/${l.transport}`;
}

export interface Rate {
	rx: number;
	tx: number;
}

/** Messages per second between two answers; the counters have 32 bits and wrap. Null for the first answer and
 * after a restart of the device (a counter smaller than before). */
export function rate(before: CommLink | undefined, now: CommLink, elapsedMs: number): Rate | null {
	if (!before || elapsedMs <= 0) return null;
	const rx = (now.rx - before.rx) >>> 0;
	const tx = (now.tx - before.tx) >>> 0;
	if (rx > 0x7fffffff || tx > 0x7fffffff) return null;
	return { rx: (rx * 1000) / elapsedMs, tx: (tx * 1000) / elapsedMs };
}

export function rateText(perSecond: number): string {
	return perSecond === 0 ? "0" : perSecond < 10 ? perSecond.toFixed(1).replace(".", ",") : Math.round(perSecond).toString();
}
