import { ARM_CONFIG } from './arm-config.mjs';
import { forwardKinematics } from './arm-kinematics.mjs';

const SVG_NAMESPACE = 'http://www.w3.org/2000/svg';

export function createViewport(width, height) {
  const maximumReach = ARM_CONFIG.link1Mm + ARM_CONFIG.link2Mm;
  const reach = maximumReach + ARM_CONFIG.workspace.paddingMm;
  const scale = Math.min(width / (reach * 2), height / reach);
  return {
    width,
    height,
    scale,
    originX: width / 2,
    originY: height - ARM_CONFIG.workspace.paddingMm * scale,
  };
}

export function worldToScreen({ x, y }, viewport) {
  return {
    x: viewport.originX + x * viewport.scale,
    y: viewport.originY - y * viewport.scale,
  };
}

export function screenToWorld({ x, y }, viewport) {
  return {
    x: (x - viewport.originX) / viewport.scale,
    y: (viewport.originY - y) / viewport.scale,
  };
}

export function sampleReachablePoints(
  stepDeg = ARM_CONFIG.workspace.sampleStepDeg,
) {
  const points = [];
  for (
    let j1 = ARM_CONFIG.shoulderDeg.min;
    j1 <= ARM_CONFIG.shoulderDeg.max;
    j1 += stepDeg
  ) {
    for (
      let j2 = ARM_CONFIG.elbowDeg.min;
      j2 <= ARM_CONFIG.elbowDeg.max;
      j2 += stepDeg
    ) {
      const point = forwardKinematics(j1, j2).end;
      if (point.y >= -0.001) {
        points.push(point);
      }
    }
  }
  return points;
}

function sampleReachableBoundary(stepDeg = 1) {
  const angleStepDeg = stepDeg / 2;
  const extremaByAngle = new Map();

  for (const point of sampleReachablePoints(stepDeg)) {
    const angleDeg = Math.atan2(point.y, point.x) * 180 / Math.PI;
    const angleKey = Math.round(angleDeg / angleStepDeg) * angleStepDeg;
    const radius = Math.hypot(point.x, point.y);
    const extrema = extremaByAngle.get(angleKey);

    if (extrema) {
      if (radius < extrema.inner.radius) extrema.inner = { point, radius };
      if (radius > extrema.outer.radius) extrema.outer = { point, radius };
    }
    else {
      extremaByAngle.set(angleKey, {
        inner: { point, radius },
        outer: { point, radius },
      });
    }
  }

  const slices = [...extremaByAngle.entries()]
    .filter(([angleDeg]) => angleDeg >= -0.001 && angleDeg <= 180.001)
    .sort(([left], [right]) => left - right)
    .map(([, extrema]) => extrema);

  return {
    inner: slices.map(({ inner }) => inner.point),
    outer: slices.map(({ outer }) => outer.point),
  };
}

function pathForPoints(points, viewport) {
  return points.map((point, index) => {
    const screen = worldToScreen(point, viewport);
    return (index === 0 ? 'M' : 'L') + screen.x.toFixed(1) + ' ' + screen.y.toFixed(1);
  }).join(' ');
}

export class WorkspaceView {
  constructor(svgElement) {
    this.svg = svgElement;
    this.buildLayers();
    this.resize();
  }

  make(name, attributes = {}, parent = this.svg) {
    const node = document.createElementNS(SVG_NAMESPACE, name);
    for (const [key, value] of Object.entries(attributes)) {
      node.setAttribute(key, String(value));
    }
    parent.append(node);
    return node;
  }

  buildLayers() {
    this.grid = this.make('g', { 'aria-hidden': 'true' });
    this.reachable = this.make('path', {
      fill: 'none',
      stroke: '#70aa95',
      'stroke-width': 2.5,
      opacity: 0.34,
    });
    this.reachableBoundary = this.make('path', {
      fill: 'none',
      stroke: '#4e7895',
      'stroke-width': 1.8,
      'stroke-dasharray': '7 5',
      opacity: 0.85,
      'pointer-events': 'none',
    });
    this.paperOutline = this.make('path', {
      fill: '#2f80ed12',
      stroke: '#2f80ed',
      'stroke-width': 2.2,
      'stroke-dasharray': '10 6',
      opacity: 0.95,
      'pointer-events': 'none',
    });
    this.actualA = this.make('line', {
      stroke: '#f0a23b',
      'stroke-width': 12,
      'stroke-linecap': 'round',
    });
    this.actualB = this.make('line', {
      stroke: '#f0a23b',
      'stroke-width': 12,
      'stroke-linecap': 'round',
    });
    this.shoulder = this.make('circle', { r: 12, fill: '#253246' });
    this.elbow = this.make('circle', {
      r: 11,
      fill: '#ffd166',
      stroke: '#253246',
      'stroke-width': 3,
    });
    this.end = this.make('circle', { r: 9, fill: '#2f80ed' });
    this.previewA = this.make('line', {
      stroke: '#c73535',
      'stroke-width': 7,
      'stroke-dasharray': '8 6',
      opacity: 0.45,
    });
    this.previewB = this.make('line', {
      stroke: '#c73535',
      'stroke-width': 7,
      'stroke-dasharray': '8 6',
      opacity: 0.45,
    });
    this.target = this.make('circle', {
      r: 8,
      fill: 'none',
      stroke: '#c73535',
      'stroke-width': 3,
    });
    this.hideActual();
    this.clearPreview();
    this.clearPaperOutline();
  }

  hideActual() {
    for (const node of [this.actualA, this.actualB, this.elbow, this.end]) {
      node.setAttribute('hidden', '');
    }
  }

  resize() {
    const box = this.svg.viewBox.baseVal;
    this.viewport = createViewport(box.width, box.height);
    this.renderGrid();
    this.renderReachableArea();
    const origin = worldToScreen({ x: 0, y: 0 }, this.viewport);
    this.shoulder.setAttribute('cx', origin.x);
    this.shoulder.setAttribute('cy', origin.y);
  }

  renderGrid() {
    this.grid.replaceChildren();
    const reach = ARM_CONFIG.link1Mm + ARM_CONFIG.link2Mm;

    for (let value = -300; value <= 300; value += 50) {
      const verticalStart = worldToScreen({ x: value, y: 0 }, this.viewport);
      const verticalEnd = worldToScreen({ x: value, y: reach }, this.viewport);
      const stroke = value === 0 ? '#657386' : '#dfe5ec';
      const strokeWidth = value === 0 ? 1.5 : 1;

      this.make('line', {
        x1: verticalStart.x,
        y1: verticalStart.y,
        x2: verticalEnd.x,
        y2: verticalEnd.y,
        stroke,
        'stroke-width': strokeWidth,
      }, this.grid);
      if (value % 100 === 0) {
        const xLabel = this.make('text', {
          x: verticalStart.x + 4,
          y: this.viewport.originY - 5,
          fill: '#657386',
          'font-size': 11,
        }, this.grid);
        xLabel.textContent = String(value);
      }
    }

    for (let value = 0; value <= 300; value += 50) {
      const horizontalStart = worldToScreen({ x: -reach, y: value }, this.viewport);
      const horizontalEnd = worldToScreen({ x: reach, y: value }, this.viewport);
      const stroke = value === 0 ? '#657386' : '#dfe5ec';
      this.make('line', {
        x1: horizontalStart.x,
        y1: horizontalStart.y,
        x2: horizontalEnd.x,
        y2: horizontalEnd.y,
        stroke,
        'stroke-width': value === 0 ? 1.5 : 1,
      }, this.grid);
      if (value > 0 && value % 100 === 0) {
        const yLabel = this.make('text', {
          x: this.viewport.originX + 5,
          y: horizontalStart.y - 4,
          fill: '#657386',
          'font-size': 11,
        }, this.grid);
        yLabel.textContent = String(value);
      }
    }
  }

  renderReachableArea() {
    const path = sampleReachablePoints().map((point) => {
      const screen = worldToScreen(point, this.viewport);
      return `M${screen.x.toFixed(1)} ${screen.y.toFixed(1)}h.1`;
    }).join(' ');
    this.reachable.setAttribute('d', path);

    const boundary = sampleReachableBoundary();
    const leftEdge = [boundary.outer.at(-1), boundary.inner.at(-1)];
    const rightEdge = [boundary.outer[0], boundary.inner[0]];
    this.reachableBoundary.setAttribute('d', [
      pathForPoints(boundary.outer, this.viewport),
      pathForPoints(boundary.inner, this.viewport),
      pathForPoints(leftEdge, this.viewport),
      pathForPoints(rightEdge, this.viewport),
    ].join(' '));
  }

  eventToWorld(event) {
    const bounds = this.svg.getBoundingClientRect();
    return screenToWorld({
      x: (event.clientX - bounds.left) * this.viewport.width / bounds.width,
      y: (event.clientY - bounds.top) * this.viewport.height / bounds.height,
    }, this.viewport);
  }

  worldToElement(point) {
    const bounds = this.svg.getBoundingClientRect();
    const screen = worldToScreen(point, this.viewport);
    return {
      x: screen.x * bounds.width / this.viewport.width,
      y: screen.y * bounds.height / this.viewport.height,
    };
  }

  setLine(line, start, end) {
    line.setAttribute('x1', start.x);
    line.setAttribute('y1', start.y);
    line.setAttribute('x2', end.x);
    line.setAttribute('y2', end.y);
  }

  renderPaperOutline(corners) {
    const ordered = ['LB', 'RB', 'RT', 'LT']
      .map((name) => corners?.[name])
      .filter((point) => Number.isFinite(point?.x) && Number.isFinite(point?.y));
    if (ordered.length !== 4) {
      this.clearPaperOutline();
      return;
    }
    this.paperOutline.setAttribute(
      'd',
      `${pathForPoints([...ordered, ordered[0]], this.viewport)} Z`,
    );
    this.paperOutline.removeAttribute('hidden');
  }

  clearPaperOutline() {
    this.paperOutline.setAttribute('hidden', '');
    this.paperOutline.removeAttribute('d');
  }

  renderActual(j1, j2) {
    const pose = forwardKinematics(j1, j2);
    const origin = worldToScreen({ x: 0, y: 0 }, this.viewport);
    const elbow = worldToScreen(pose.elbow, this.viewport);
    const end = worldToScreen(pose.end, this.viewport);
    this.setLine(this.actualA, origin, elbow);
    this.setLine(this.actualB, elbow, end);
    this.elbow.setAttribute('cx', elbow.x);
    this.elbow.setAttribute('cy', elbow.y);
    this.end.setAttribute('cx', end.x);
    this.end.setAttribute('cy', end.y);
    for (const node of [this.actualA, this.actualB, this.elbow, this.end]) {
      node.removeAttribute('hidden');
    }
  }

  renderPreview(target, joints) {
    const pose = forwardKinematics(joints.j1, joints.j2);
    const origin = worldToScreen({ x: 0, y: 0 }, this.viewport);
    const elbow = worldToScreen(pose.elbow, this.viewport);
    const end = worldToScreen(pose.end, this.viewport);
    const targetScreen = worldToScreen(target, this.viewport);
    this.setLine(this.previewA, origin, elbow);
    this.setLine(this.previewB, elbow, end);
    this.target.setAttribute('cx', targetScreen.x);
    this.target.setAttribute('cy', targetScreen.y);
    for (const node of [this.previewA, this.previewB, this.target]) {
      node.removeAttribute('hidden');
    }
  }

  clearPreview() {
    for (const node of [this.previewA, this.previewB, this.target]) {
      node.setAttribute('hidden', '');
    }
  }
}
