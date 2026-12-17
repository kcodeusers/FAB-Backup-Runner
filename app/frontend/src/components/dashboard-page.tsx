import {DashboardRuntime} from "./dashboard-runtime";
import {ControlBar} from "./control-bar";
import {OverviewPanels} from "./overview-panels";
import {ScenePanel} from "./scene-panel";
import {ActivityPanels} from "./activity-panels";

export function DashboardPage({mapMode}: {mapMode: "2d" | "3d"}) {
  return (
    <DashboardRuntime mapMode={mapMode}>
      <ControlBar mapMode={mapMode} />
      <main className="dashboard-grid">
        <OverviewPanels />
        <ScenePanel mapMode={mapMode} />
        <ActivityPanels />
      </main>
    </DashboardRuntime>
  );
}
