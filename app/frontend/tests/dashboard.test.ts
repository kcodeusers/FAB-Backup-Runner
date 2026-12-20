import assert from "node:assert/strict";
import {readFileSync} from "node:fs";
import {createRequire} from "node:module";
import {test} from "node:test";
import {createElement, type ComponentType} from "react";
import {renderToStaticMarkup} from "react-dom/server";
import ts from "typescript";

function loadComponents(file: URL): Record<string, ComponentType> {
  const source = readFileSync(file, "utf8");
  const {outputText} = ts.transpileModule(source, {
    compilerOptions: {jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS},
  });
  const exports: Record<string, ComponentType> = {};
  const require = createRequire(file);
  new Function("exports", "require", outputText)(exports, (specifier: string) =>
    specifier.startsWith("./") ? loadComponents(new URL(`${specifier}.tsx`, file)) : require(specifier),
  );
  return exports;
}

function renderComponent(file: string, name: string) {
  return renderToStaticMarkup(createElement(loadComponents(new URL(file, import.meta.url))[name]));
}

test("dashboard uses the 3DX map and keeps its built-in top view", () => {
  const controls = renderComponent("../src/components/control-bar.tsx", "ControlBar");
  assert.match(controls, /id="btn-demo"/);
  assert.match(controls, /id="btn-launch-start"/);
  assert.match(controls, /id="btn-launch-stop"/);
  assert.match(controls, /id="cfg-parked"/);
  assert.doesNotMatch(controls, /href="\/(?:classic|v2-2d)/);

  const map = renderComponent("../src/components/scene-panel.tsx", "ScenePanel");
  assert.match(map, /id="viewport"/);
  assert.match(map, /id="view-top"/);
  assert.match(map, /id="play"/);
  assert.doesNotMatch(map, /id="fab-svg"/);
});

test("the simulation launcher sits beside demo mode and defers loading the replays", () => {
  const controls = renderComponent("../src/components/control-bar.tsx", "ControlBar");
  assert.match(controls, /id="btn-demo"[^>]*>데모 모드<\/button><button[^>]*>시뮬 모드<\/button>/);
  assert.match(controls, /OHT 고장 · 메인 레일 정체/);
  assert.match(controls, /B5 레일 차단 · AMR 대체 운반/);
  assert.match(controls, /평상시 · 메인 레일 병목/);
  assert.doesNotMatch(controls, /<iframe/);
});
