// Stands in for simulators.ts in a build without the simulated devices (FCU_DEVICE_SIMULATORS=0, vite.config.ts).
import type { AddWorkspace } from "./simulators.ts";

export function addSimulators(_add: AddWorkspace): void {}
export function addFu20(_add: AddWorkspace): void {}
