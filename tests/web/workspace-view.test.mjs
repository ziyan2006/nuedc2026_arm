import test from 'node:test';
import assert from 'node:assert/strict';

import {
  WorkspaceView,
  createViewport,
  sampleReachablePoints,
  screenToWorld,
  worldToScreen,
} from '../../web/workspace-view.mjs';

class FakeElement {
  constructor(name) {
    this.name = name;
    this.attributes = new Map();
    this.children = [];
    this.viewBox = { baseVal: { width: 640, height: 640 } };
  }

  setAttribute(name, value) {
    this.attributes.set(name, String(value));
  }

  getAttribute(name) {
    return this.attributes.get(name) ?? null;
  }

  removeAttribute(name) {
    this.attributes.delete(name);
  }

  append(child) {
    this.children.push(child);
  }

  replaceChildren(...children) {
    this.children = children;
  }

  getBoundingClientRect() {
    return { left: 0, top: 0, width: 640, height: 640 };
  }
}

test('world and screen coordinates round trip with inverted Y', () => {
  const viewport = createViewport(640, 640);
  const screen = worldToScreen({ x: 120, y: 80 }, viewport);
  const world = screenToWorld(screen, viewport);
  assert.ok(Math.abs(world.x - 120) < 0.001);
  assert.ok(Math.abs(world.y - 80) < 0.001);
  assert.ok(screen.y < viewport.originY);
  assert.ok(viewport.originY > 580);
  assert.ok(worldToScreen({ x: 0, y: 0 }, viewport).y < 640);
});

test('reachable samples stay inside maximum radius', () => {
  const points = sampleReachablePoints(30);
  assert.ok(points.length > 20);
  assert.ok(points.every((point) => Number.isFinite(point.x) && Number.isFinite(point.y)));
  assert.ok(points.every((point) => Math.hypot(point.x, point.y) <= 303.881));
  assert.ok(points.every((point) => point.y >= -0.001));
  assert.ok(points.some((point) => point.y > 0));
  assert.ok(points.some((point) => point.x < 0));
  assert.ok(points.some((point) => point.x > 0));
});

test('workspace view renders actual and preview poses independently', () => {
  const previousDocument = globalThis.document;
  globalThis.document = {
    createElementNS: (_namespace, name) => new FakeElement(name),
  };

  try {
    const svg = new FakeElement('svg');
    const view = new WorkspaceView(svg);
    assert.equal(view.reachableBoundary.name, 'path');
    assert.equal(view.reachableBoundary.getAttribute('fill'), 'none');
    assert.match(view.reachableBoundary.getAttribute('stroke-dasharray'), /\d/);
    const initialBoundary = view.reachableBoundary.getAttribute('d');
    assert.match(initialBoundary, /M/);
    svg.viewBox.baseVal.width = 800;
    view.resize();
    assert.notEqual(view.reachableBoundary.getAttribute('d'), initialBoundary);
    assert.equal(view.actualA.getAttribute('hidden'), '');
    assert.equal(view.elbow.getAttribute('hidden'), '');
    assert.equal(view.end.getAttribute('hidden'), '');
    view.renderActual(0, 0);
    assert.equal(view.actualA.getAttribute('hidden'), null);
    assert.equal(view.elbow.getAttribute('hidden'), null);
    assert.equal(view.end.getAttribute('hidden'), null);
    assert.equal(view.end.getAttribute('cx'), String(worldToScreen({ x: 303.88, y: 0 }, view.viewport).x));
    assert.equal(view.previewA.getAttribute('hidden'), '');

    view.renderPreview({ x: 151.94, y: 151.94 }, { j1: 0, j2: 90 });
    assert.equal(view.previewA.getAttribute('hidden'), null);
    assert.equal(view.actualA.getAttribute('hidden'), null);
    assert.equal(view.target.getAttribute('hidden'), null);

    view.clearPreview();
    assert.equal(view.previewA.getAttribute('hidden'), '');
    assert.equal(view.actualA.getAttribute('hidden'), null);
  }
  finally {
    globalThis.document = previousDocument;
  }
});
