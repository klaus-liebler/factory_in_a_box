import { describe, expect, it } from "vitest";
import { comm, mqtt } from "../../generated/ws-protocol.ts";
import { type CommLink, detailText, idleText, ipText, linkKey, rate } from "./comm.ts";

const link = (l: Partial<CommLink>): CommLink => ({ protocol: comm.Protocol.ModbusTcp, transport: comm.Transport.Ethernet, state: comm.LinkState.Ready, detail: 0, rx: 0, tx: 0, errors: 0, idleMs: 0xffffffff, peer: 0, ...l });

describe("communication links", () => {
	it("computes the rates across the counters' wrap, not across a restart", () => {
		expect(rate(undefined, link({}), 1000)).toBeNull();
		expect(rate(link({ rx: 10, tx: 4 }), link({ rx: 30, tx: 5 }), 2000)).toEqual({ rx: 10, tx: 0.5 });
		expect(rate(link({ rx: 0xfffffffe }), link({ rx: 8 }), 1000)).toEqual({ rx: 10, tx: 0 });
		expect(rate(link({ rx: 5000, tx: 5000 }), link({ rx: 3, tx: 3 }), 1000)).toBeNull();
	});

	it("says when the last message came", () => {
		expect([0xffffffff, 500, 12_000, 300_000, 3 * 3_600_000].map(idleText)).toEqual(["nie", "gerade eben", "vor 12 s", "vor 5 min", "vor 3 h"]);
	});

	it("shows addresses with the top bit set", () => {
		expect(ipText(0xc0a8ad02)).toBe("192.168.173.2");
		expect(ipText(0)).toBe("–");
	});

	it("shows the protocol's own state", () => {
		expect(detailText(link({ protocol: comm.Protocol.EtherCat, detail: 0x08 }))).toBe("OP");
		expect(detailText(link({ protocol: comm.Protocol.CanOpen, detail: 0x7f }))).toBe("PRE-OPERATIONAL");
		expect(detailText(link({ protocol: comm.Protocol.Mqtt, detail: mqtt.State.Online }))).toBe("verbunden");
		expect(detailText(link({ protocol: comm.Protocol.CanOpen, state: comm.LinkState.Off }))).toBe("");
		expect(detailText(link({}))).toBe("");
	});

	it("keeps MQTT one link when its route changes", () => {
		const a = link({ protocol: comm.Protocol.Mqtt, transport: comm.Transport.None });
		expect(linkKey(a)).toBe(linkKey({ ...a, transport: comm.Transport.UsbNcm }));
		expect(linkKey(link({}))).not.toBe(linkKey(link({ transport: comm.Transport.UsbNcm })));
	});
});
