const normalize = (frame) => (frame || "").replace(/^\/+/, "");
const identity = { r: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
function apply(tf, p) {
  return tf.t.map(
    (v, i) =>
      v + tf.r[i * 3] * p[0] + tf.r[i * 3 + 1] * p[1] + tf.r[i * 3 + 2] * p[2],
  );
}
function inverse(tf) {
  const r = [0, 3, 6, 1, 4, 7, 2, 5, 8].map((i) => tf.r[i]);
  return { r, t: apply({ r, t: [0, 0, 0] }, tf.t).map((v) => -v) };
}
function rigid(message) {
  const p = message.translation,
    q = message.rotation;
  if (!p || !q || ![p.x, p.y, p.z, q.x, q.y, q.z, q.w].every(Number.isFinite))
    return null;
  const n = Math.hypot(q.x, q.y, q.z, q.w);
  if (n < 1e-6) return null;
  const [x, y, z, w] = [q.x, q.y, q.z, q.w].map((v) => v / n);
  return {
    r: [
      1 - 2 * (y * y + z * z),
      2 * (x * y - z * w),
      2 * (x * z + y * w),
      2 * (x * y + z * w),
      1 - 2 * (x * x + z * z),
      2 * (y * z - x * w),
      2 * (x * z - y * w),
      2 * (y * z + x * w),
      1 - 2 * (x * x + y * y),
    ],
    t: [p.x, p.y, p.z],
  };
}
export function createRouteTransforms() {
  const edges = new Map();
  return {
    update(message, isStatic, now = Date.now()) {
      for (const item of message.transforms || []) {
        const parent = normalize(item.header?.frame_id),
          child = normalize(item.child_frame_id),
          tf = rigid(item.transform || {});
        if (parent && child && parent !== child && tf)
          edges.set(child, { parent, tf, isStatic, time: now });
      }
    },
    lookup(target, source, now = Date.now()) {
      target = normalize(target);
      source = normalize(source);
      if (!target || !source) return null;
      if (target === source) return (p) => apply(identity, p);
      const queue = [{ frame: source, chain: [] }],
        visited = new Set([source]);
      for (let i = 0; i < queue.length; i++) {
        const current = queue[i];
        for (const [child, edge] of edges) {
          if (!edge.isStatic && now - edge.time > 2000) continue;
          const next =
            current.frame === child
              ? edge.parent
              : current.frame === edge.parent
              ? child
              : null;
          if (!next || visited.has(next)) continue;
          const chain = [
            ...current.chain,
            current.frame === child ? edge.tf : inverse(edge.tf),
          ];
          if (next === target)
            return (p) => chain.reduce((point, tf) => apply(tf, point), p);
          visited.add(next);
          queue.push({ frame: next, chain });
        }
      }
      return null;
    },
  };
}
export function pathPoints(path, cloudFrame, transforms, now = Date.now()) {
  if (!path?.poses?.length) return new Float32Array();
  const frame = normalize(path.header?.frame_id);
  const transform = transforms.lookup(cloudFrame, frame, now);
  if (!transform) return null;
  const result = [];
  for (const entry of path.poses) {
    if (entry.header?.frame_id && normalize(entry.header.frame_id) !== frame)
      return null;
    const p = entry.pose?.position;
    if (!p || ![p.x, p.y, p.z].every(Number.isFinite)) return null;
    result.push(
      ...transform([p.x, p.y, p.z]).map((v, i) => v + (i === 2 ? 0.06 : 0)),
    );
  }
  return new Float32Array(result);
}
// A narrow square tube stays visible from above and at an oblique angle.
export function routeGeometry(points, radius = 0.04) {
  const result = [];
  for (let i = 3; i < points.length; i += 3) {
    const a = [...points.subarray(i - 3, i)],
      b = [...points.subarray(i, i + 3)];
    const delta = b.map((v, k) => v - a[k]),
      length = Math.hypot(...delta);
    if (length < 1e-6) continue;
    const d = delta.map((v) => v / length),
      h = Math.hypot(d[0], d[1]);
    const u = h > 1e-6 ? [-d[1] / h, d[0] / h, 0] : [1, 0, 0];
    const v = [
      d[1] * u[2] - d[2] * u[1],
      d[2] * u[0] - d[0] * u[2],
      d[0] * u[1] - d[1] * u[0],
    ];
    const corners = (p) =>
      [
        [1, 1],
        [-1, 1],
        [-1, -1],
        [1, -1],
      ].map(([s, t]) => p.map((n, k) => n + radius * (s * u[k] + t * v[k])));
    const start = corners(a),
      end = corners(b);
    for (let k = 0; k < 4; k++) {
      const j = (k + 1) % 4;
      result.push(
        ...start[k],
        ...start[j],
        ...end[j],
        ...start[k],
        ...end[j],
        ...end[k],
      );
    }
  }
  return new Float32Array(result);
}
