// The simulated devices of the firmware (FU-20, WT-40, IO-Link sensor) as workspaces. A build without them
// (FCU_DEVICE_SIMULATORS=0, the small "640K" image, firmware CMake option of the same name) gets
// simulators-none.ts instead (vite.config.ts).
import "./scale/scale-app.ts";
import "./fu20/fu20-app.ts";
import "./iolink-sensor/iolink-sensor-app.ts";

export type AddWorkspace = (path: string, title: string, icon: "chart" | "sensor" | "actuator", tag: string, description: string) => void;

export function addSimulators(add: AddWorkspace): void {
	add("/waage", "Wägetransmitter", "chart", "scale-app", "WT-40: Waage kalibrieren, tarieren, Grenzwerte, Störungen");
	add("/iolink-sensor", "IO-Link-Sensor", "sensor", "iolink-sensor-app", "Lichtschranke RL-16 IOL: Teach-in, Parameter, ISDU, Ereignisse (Simulation)");
}

export function addFu20(add: AddWorkspace): void {
	add("/vfd-conveyor", "FU Förderband", "actuator", "vfd-conveyor-app", "FU-20: Umrichter für das Förderband, Bedienfeld und Inbetriebnahme");
	add("/vfd-compressor", "FU Kompressor", "actuator", "vfd-compressor-app", "FU-20: Umrichter für den Kompressor, Bedienfeld und Inbetriebnahme");
}
