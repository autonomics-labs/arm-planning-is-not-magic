/**
 * Single ES module entrypoint built into `web/dist/widgets.js` for MkDocs Pages embed.
 *
 * Registers custom elements when loaded in a browser environment.
 */

export * from "./core/index";
export { CSpaceTwinElement, registerCSpaceTwin } from "./widgets/cspace-twin";
export { EdgeTunnelElement, registerEdgeTunnel } from "./widgets/edge-tunnel";
export { PathSmoothingElement, registerPathSmoothing } from "./widgets/path-smoothing";
export { ToppraPhasePlaneElement, registerToppraPhasePlane } from "./widgets/toppra-phase-plane";
export { Ur5ViewerElement, registerUr5Viewer } from "./widgets/ur5-viewer";
export { PlannerStepperElement, registerPlannerStepper } from "./widgets/planner-stepper";
export { JacobianEllipseElement, registerJacobianEllipse } from "./widgets/jacobian-ellipse";
export { TrackingControllerElement, registerTrackingController } from "./widgets/tracking-controller";
export { TrajectoryScrubberElement, registerTrajectoryScrubber } from "./widgets/trajectory-scrubber";
export { RuckigVsToppraElement, registerRuckigVsToppra } from "./widgets/ruckig-vs-toppra";

import { registerCSpaceTwin } from "./widgets/cspace-twin";
import { registerEdgeTunnel } from "./widgets/edge-tunnel";
import { registerPathSmoothing } from "./widgets/path-smoothing";
import { registerToppraPhasePlane } from "./widgets/toppra-phase-plane";
import { registerUr5Viewer } from "./widgets/ur5-viewer";
import { registerPlannerStepper } from "./widgets/planner-stepper";
import { registerJacobianEllipse } from "./widgets/jacobian-ellipse";
import { registerTrackingController } from "./widgets/tracking-controller";
import { registerTrajectoryScrubber } from "./widgets/trajectory-scrubber";
import { registerRuckigVsToppra } from "./widgets/ruckig-vs-toppra";

registerCSpaceTwin();
registerEdgeTunnel();
registerPathSmoothing();
registerToppraPhasePlane();
registerUr5Viewer();
registerPlannerStepper();
registerJacobianEllipse();
registerTrackingController();
registerTrajectoryScrubber();
registerRuckigVsToppra();
