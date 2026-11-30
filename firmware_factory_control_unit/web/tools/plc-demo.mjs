// Rewrites the example projects of the demo SD card (tools/demo-sd/*.fcuplc.json, used by
// tools/run-renode-fcu.py --demo) from web_packages/plc/src/ide/examples.ts:
// web_packages/plc/src/ide/examples.test.ts with PLC_DEMO_UPDATE=1.
import { spawnSync } from "node:child_process";
import path from "node:path";

const env = { ...process.env, PLC_DEMO_UPDATE: "1" };
const plc = path.resolve(import.meta.dirname, "..", "..", "web_packages", "plc");
const r = spawnSync("npx", ["vitest", "run", "src/ide/examples.test.ts"], { cwd: plc, stdio: "inherit", shell: true, env });
process.exit(r.status ?? 1);
