// The device's MQTT connection (docs/mqtt.md, src/mqtt.cpp): status, settings, and the registers that can be
// published. The names in the topics are those of the OPC UA address space.
import { mqtt } from "../../generated/ws-protocol.ts";
import { REGIONS, type RegisterDef } from "../../generated/register-map.ts";
import { wsRequest } from "./ws-client.ts";

export type MqttStatus = mqtt.StatusResponse.Payload;
export type MqttSettings = mqtt.SettingsResponse.Payload;

export function fetchMqttStatus(): Promise<MqttStatus> {
	return wsRequest(mqtt.NAMESPACE_ID, (id) => mqtt.StatusRequest.encode({}, id), mqtt.StatusResponse);
}

export function fetchMqttSettings(): Promise<MqttSettings> {
	return wsRequest(mqtt.NAMESPACE_ID, (id) => mqtt.SettingsRequest.encode({}, id), mqtt.SettingsResponse);
}

const REFUSED: Record<number, string> = {
	[mqtt.SetResult.Invalid]: "Broker, Port, Basis-Topic oder Intervall sind nicht gültig.",
	[mqtt.SetResult.PasswordNeeded]: "Broker oder Benutzer wurde geändert: bitte das Passwort neu eingeben.",
};

/** The stored password belongs to one broker and user: for another one the device wants it again. */
export function samePasswordOwner(a: MqttSettings, b: MqttSettings): boolean {
	return a.host === b.host && a.port === b.port && a.user === b.user;
}

/** Stores `next`; an empty `password` keeps the stored one, if it still belongs to the broker. Throws when refused. */
export async function saveMqttSettings(next: MqttSettings, stored: MqttSettings, password: string): Promise<void> {
	const { hasPassword, ...settings } = next;
	const keepPassword = password === "" && hasPassword && samePasswordOwner(next, stored);
	const { result } = await wsRequest(mqtt.NAMESPACE_ID, (id) => mqtt.SetSettingsRequest.encode({ ...settings, password, keepPassword }, id), mqtt.SetSettingsResponse);
	if (result !== mqtt.SetResult.Ok) throw new Error(REFUSED[result] ?? `Gerät meldet ${result}`);
}

const STATE_TEXT: Record<number, string> = {
	[mqtt.State.Stopped]: "ausgeschaltet",
	[mqtt.State.Waiting]: "wartet auf den nächsten Versuch",
	[mqtt.State.Resolving]: "sucht den Broker (DNS)",
	[mqtt.State.Connecting]: "verbindet",
	[mqtt.State.Handshake]: "meldet sich an",
	[mqtt.State.Online]: "verbunden",
};
const ERROR_TEXT: Record<number, string> = {
	[mqtt.Error.NoNetwork]: "kein Netzwerk",
	[mqtt.Error.UnknownHost]: "Name des Brokers unbekannt",
	[mqtt.Error.Unreachable]: "Broker nicht erreichbar",
	[mqtt.Error.Refused]: "Broker lehnt die Verbindung ab",
	[mqtt.Error.NotAuthorized]: "Benutzer oder Passwort falsch",
	[mqtt.Error.Timeout]: "Broker antwortet nicht",
	[mqtt.Error.ConnectionLost]: "Verbindung verloren",
	[mqtt.Error.Protocol]: "unverständliche Antwort des Brokers",
};

export function mqttErrorText(error: number): string {
	return ERROR_TEXT[error] ?? `Fehler ${error}`;
}

export function mqttStatusText(s: MqttStatus): string {
	const error = s.state !== mqtt.State.Online && s.state !== mqtt.State.Stopped ? ERROR_TEXT[s.lastError] : undefined;
	return (STATE_TEXT[s.state] ?? "?") + (error ? ` (zuletzt: ${error})` : "");
}

/** The registers MQTT knows: one or two words (not the chip ID), by region. */
export const MQTT_REGIONS = REGIONS
	.map((r) => ({ title: r.title, registers: r.registers.filter((x) => (x.combine?.count ?? 1) <= 2) }))
	.filter((r) => r.registers.length > 0);

/** CAN_TX_COUNT -> CanTxCount */
export function mqttName(reg: RegisterDef): string {
	return reg.name.split("_").map((w) => w.charAt(0) + w.slice(1).toLowerCase()).join("");
}

export function isSelected(s: MqttSettings, reg: RegisterDef): boolean {
	return ((s[reg.bank][reg.address >> 3] ?? 0) >> (reg.address & 7) & 1) === 1;
}

/** `s` with `regs` selected or not. */
export function select(s: MqttSettings, regs: readonly RegisterDef[], on: boolean): MqttSettings {
	const next = { ...s, holding: [...s.holding], input: [...s.input] };
	for (const { bank, address } of regs) {
		const bit = 1 << (address & 7);
		next[bank][address >> 3] = on ? next[bank][address >> 3] | bit : next[bank][address >> 3] & ~bit;
	}
	return next;
}
