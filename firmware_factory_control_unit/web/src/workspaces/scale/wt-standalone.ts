// Entry of the offline WT-40 simulator (one HTML file, no FCU, no network): the same user interface as the
// FCU workspace (wt-ui.ts), with the transmitter logic and the plant running in the browser (wt-sim-backend.ts,
// behaving like src/features/weighing/weighing.cpp). Built with esbuild, see docs/waegetransmitter.md.
import "../devsim.css";
import "./wt.css";
import { WtSimBackend } from "./wt-sim-backend.ts";
import { WtUi } from "./wt-ui.ts";

const root = document.getElementById("wt-root");
if (root) {
	const ui = new WtUi(root, new WtSimBackend());
	ui.start();
	(window as unknown as { wt: WtUi }).wt = ui; // for the lesson's console experiments
}
