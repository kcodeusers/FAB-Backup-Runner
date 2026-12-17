import {DashboardRuntime} from "./dashboard-runtime";
import {ControlBar} from "./control-bar";
import {OverviewPanels} from "./overview-panels";
import {ScenePanel} from "./scene-panel";
import {ActivityPanels} from "./activity-panels";

export function DashboardPage() {
  return (
    <DashboardRuntime>
      <ControlBar />
      <main className="dashboard-grid">
        <OverviewPanels />
        <ScenePanel />
        <ActivityPanels />
      </main>
    </DashboardRuntime>
  );
}
