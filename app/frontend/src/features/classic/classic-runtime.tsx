"use client";

import {useEffect, useRef, type ReactNode} from "react";
import {startClassicDashboard} from "./dashboard";
import "./classic.css";

export function ClassicRuntime({children}: {children: ReactNode}) {
  const container = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (container.current) return startClassicDashboard(container.current);
  }, []);

  return <div className="classic-dashboard" ref={container}>{children}</div>;
}
