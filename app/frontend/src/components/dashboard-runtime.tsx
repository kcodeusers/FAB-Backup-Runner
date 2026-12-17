"use client";

import {useEffect, useRef, type ReactNode} from "react";

export function DashboardRuntime({children, mapMode}: {children: ReactNode; mapMode: "2d" | "3d"}) {
  const dashboard = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const root = dashboard.current;
    if (!root) return;
    let active = true;
    let stop: (() => void) | undefined;
    import("../dashboard-controller").then(({startDashboard}) => {
      if (active) stop = startDashboard(root, mapMode);
    }).catch(error => {
      if (!active) return;
      const loading = root.querySelector("#loading");
      if (loading) loading.textContent = "관제 화면을 시작하지 못했습니다. " + (error instanceof Error ? error.message : String(error));
      console.error(error);
    });

    return () => {
      active = false;
      stop?.();
    };
  }, [mapMode]);

  return <div className="grid h-dvh w-full grid-rows-[auto_minmax(0,1fr)] gap-[8px] px-[10px] pt-[8px] pb-[10px] max-[600px]:gap-[4px] max-[600px]:p-[4px]" ref={dashboard}>{children}</div>;
}
