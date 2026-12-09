// 基准用的程序化网格。接缝/极点处的重复顶点坐标逐位相同，焊接后是闭合流形。

export function sphere(rings, segments) {
  const positions = [];
  const indices = [];
  for (let r = 0; r <= rings; r++) {
    const theta = (r / rings) * Math.PI;
    for (let s = 0; s <= segments; s++) {
      const phi = (s / segments) * Math.PI * 2;
      const sinT = r === 0 || r === rings ? 0 : Math.sin(theta);
      const cosP = s === segments ? 1 : Math.cos(phi);
      const sinP = s === segments ? 0 : Math.sin(phi);
      positions.push(sinT * cosP, Math.cos(theta), sinT * sinP);
    }
  }
  for (let r = 0; r < rings; r++) {
    for (let s = 0; s < segments; s++) {
      const a = r * (segments + 1) + s;
      const b = a + segments + 1;
      if (r !== 0) indices.push(a, a + 1, b);
      if (r !== rings - 1) indices.push(a + 1, b + 1, b);
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
}

// (p, q) 环面结，管道截面为圆。曲率变化大，考验误差分配。
export function torusKnot(tubular, radial, p = 2, q = 3, tube = 0.25) {
  const curve = (u) => {
    const cu = Math.cos(u), su = Math.sin(u), quOverP = (q / p) * u;
    const cs = Math.cos(quOverP);
    return [2 * (2 + cs) * 0.5 * cu, 2 * (2 + cs) * su * 0.5, Math.sin(quOverP)];
  };
  const ring = [];
  for (let i = 0; i < tubular; i++) {
    const u = (i / tubular) * p * Math.PI * 2;
    const p1 = curve(u);
    const p2 = curve(u + 0.01);
    const t = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    const n = [p2[0] + p1[0], p2[1] + p1[1], p2[2] + p1[2]];
    const b = normalize(cross(t, n));
    const nn = normalize(cross(b, t));
    const verts = [];
    for (let j = 0; j < radial; j++) {
      const v = (j / radial) * Math.PI * 2;
      const cx = -tube * Math.cos(v);
      const cy = tube * Math.sin(v);
      verts.push([
        p1[0] + cx * nn[0] + cy * b[0],
        p1[1] + cx * nn[1] + cy * b[1],
        p1[2] + cx * nn[2] + cy * b[2],
      ]);
    }
    ring.push(verts);
  }
  // 首尾两圈共用同一份坐标数组，保证焊接后闭合。
  const positions = [];
  for (let i = 0; i <= tubular; i++) {
    for (let j = 0; j <= radial; j++) positions.push(...ring[i % tubular][j % radial]);
  }
  const indices = [];
  for (let i = 0; i < tubular; i++) {
    for (let j = 0; j < radial; j++) {
      const a = i * (radial + 1) + j;
      const b = a + radial + 1;
      indices.push(a, b, a + 1, b, b + 1, a + 1);
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
}

// 带起伏的开放地形，考验边界处理。
export function terrain(n) {
  const positions = [];
  const indices = [];
  for (let y = 0; y <= n; y++) {
    for (let x = 0; x <= n; x++) {
      const u = x / n, v = y / n;
      const h = 0.08 * Math.sin(u * 9) * Math.cos(v * 7) + 0.02 * Math.sin(u * 41 + v * 37);
      positions.push(u, h, v);
    }
  }
  for (let y = 0; y < n; y++) {
    for (let x = 0; x < n; x++) {
      const a = y * (n + 1) + x;
      const c = a + n + 1;
      indices.push(a, c + 1, a + 1, a, c, c + 1);
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
}

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function normalize(a) {
  const l = Math.hypot(a[0], a[1], a[2]);
  return [a[0] / l, a[1] / l, a[2] / l];
}
