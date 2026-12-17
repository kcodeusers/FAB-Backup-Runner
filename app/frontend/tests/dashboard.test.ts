import assert from "node:assert/strict";
import {existsSync, readFileSync} from "node:fs";
import {createRequire} from "node:module";
import {test} from "node:test";
import {createElement, type ComponentType} from "react";
import {renderToStaticMarkup} from "react-dom/server";
import ts from "typescript";

function renderComponent(file: string, name: string) {
  const source = readFileSync(new URL(file, import.meta.url), "utf8");
  const {outputText} = ts.transpileModule(source, {
    compilerOptions: {jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS},
  });
  const exports: Record<string, ComponentType> = {};
  new Function("exports", "require", outputText)(exports, createRequire(import.meta.url));
  return renderToStaticMarkup(createElement(exports[name]));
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

test("the 3DX page has a root App Router entry and no legacy entries", () => {
  assert.ok(existsSync(new URL("../app/page.tsx", import.meta.url)));

  for (const path of ["v2.html", "v2/html"]) {
    assert.ok(
      !existsSync(new URL(`../app/${path}/page.tsx`, import.meta.url)),
      `/${path} must not have a dashboard page`,
    );
  }
});
