import type { Metadata } from "next";
import { DashboardPage } from "../../src/components/dashboard-page";

export const metadata: Metadata = {title: "FabFlow 2D 관제실"};

export default function Page() {
  return <DashboardPage mapMode="2d" />;
}
