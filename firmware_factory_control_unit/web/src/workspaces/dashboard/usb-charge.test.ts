// chargeProtocolText: PWR_PD_PROTOCOL (CH224Q register 0x09 layout) as the dashboard shows it.
import { describe, expect, it } from "vitest";
import { chargeProtocolText } from "./usb-charge.ts";

describe("chargeProtocolText", () => {
	it("names the handshaken protocol, the highest one first", () => {
		expect(chargeProtocolText(undefined)).toBe("–");
		expect(chargeProtocolText(0)).toBe("keines");
		expect(chargeProtocolText(0x01)).toBe("BC 1.2");
		expect(chargeProtocolText(0x04)).toBe("QC3");
		expect(chargeProtocolText(0x08)).toBe("PD");
		expect(chargeProtocolText(0x18)).toBe("PD EPR");
	});

	it("adds what the adapter offers besides", () => {
		expect(chargeProtocolText(0x28)).toBe("PD (Netzteil bietet EPR)");
		expect(chargeProtocolText(0x68)).toBe("PD (Netzteil bietet EPR, AVS)");
	});
});
