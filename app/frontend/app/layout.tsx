import type {Metadata} from "next";
import type {ReactNode} from "react";
import "../src/globals.css";

export const metadata: Metadata = {
  title: "FabFlow 3D 관제 시스템",
  description: "반도체 팹 자율물류 통합 관제",
};

export default function RootLayout({children}: {children: ReactNode}) {
  return (
    <html lang="ko">
      <body>{children}</body>
    </html>
  );
}
