// The weighing transmitter's scenarios (wt-scenarios.txt), the same ones the firmware's host test runs
// (tests/host/weighing_transmitter_test.cpp).
import { describe, expect, it } from "vitest";
import scenarios from "./wt-scenarios.txt?raw";
import { runScenarios } from "./wt-scenario-runner.ts";

describe("weighing transmitter scenarios", () => {
	for (const r of runScenarios(scenarios)) {
		it(r.name, () => expect(r.failures).toEqual([]));
	}
});
