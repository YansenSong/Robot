// Lightweight TurtleBot4 model based on simulation/robot/turtlebot4 (metres).
// Wheel steering/rotation is illustrative; pose comes from fused base_link odometry.
const vertices = [];
function triangle(a, b, c, color) {
  for (const p of [a, b, c]) vertices.push(...p, ...color);
}
function box(cx, cy, cz, l, w, h, color) {
  const p = [
    [-1, -1, -1],
    [1, -1, -1],
    [1, 1, -1],
    [-1, 1, -1],
    [-1, -1, 1],
    [1, -1, 1],
    [1, 1, 1],
    [-1, 1, 1],
  ].map(([x, y, z]) => [cx + (x * l) / 2, cy + (y * w) / 2, cz + (z * h) / 2]);
  [
    [0, 3, 2, 1],
    [0, 1, 5, 4],
    [1, 2, 6, 5],
    [2, 3, 7, 6],
    [3, 0, 4, 7],
    [4, 5, 6, 7],
  ].forEach((face, i) => {
    const shade = color.map((v) => v * (0.6 + 0.08 * i));
    triangle(p[face[0]], p[face[1]], p[face[2]], shade);
    triangle(p[face[0]], p[face[2]], p[face[3]], shade);
  });
}
function cylinder(cx, cy, cz, radius, length, axis, color) {
  const point = (angle, end) =>
    axis === "y"
      ? [
          cx + radius * Math.cos(angle),
          cy + (end * length) / 2,
          cz + radius * Math.sin(angle),
        ]
      : [
          cx + radius * Math.cos(angle),
          cy + radius * Math.sin(angle),
          cz + (end * length) / 2,
        ];
  for (let i = 0; i < 16; i++) {
    const a = (i * Math.PI) / 8,
      b = ((i + 1) * Math.PI) / 8;
    const p = point(a, -1),
      q = point(b, -1),
      r = point(b, 1),
      s = point(a, 1);
    const shade = color.map((v) => v * (0.7 + 0.3 * Math.abs(Math.cos(a))));
    triangle(p, q, r, shade);
    triangle(p, r, s, shade);
    triangle(
      axis === "y" ? [cx, cy - length / 2, cz] : [cx, cy, cz - length / 2],
      q,
      p,
      color,
    );
    triangle(
      axis === "y" ? [cx, cy + length / 2, cz] : [cx, cy, cz + length / 2],
      s,
      r,
      color,
    );
  }
}
// Create 3 base, two drive wheels, upper plate and shared project sensors.
cylinder(0, 0, 0.0492, 0.17, 0.06, "z", [0.25, 0.7, 1]);
for (const y of [-0.1165, 0.1165])
  cylinder(0, y, 0.0402, 0.03575, 0.015, "y", [0.3, 0.34, 0.4]);
for (const x of [-0.076, 0.031])
  for (const y of [-0.09, 0.09])
    cylinder(x, y, 0.22, 0.007, 0.25, "z", [0.55, 0.62, 0.7]);
cylinder(0, 0, 0.348, 0.165, 0.008, "z", [0.4, 0.8, 1]);
cylinder(-0.04, 0, 0.38, 0.0325, 0.06, "z", [0.9, 0.95, 1]);
box(0.13, 0, 0.325, 0.04, 0.165, 0.043, [0.7, 0.75, 0.8]);
// Orange arrow identifies base_link +X on the upper plate.
triangle(
  [0.14, 0, 0.355],
  [0.06, 0.045, 0.355],
  [0.06, -0.045, 0.355],
  [1, 0.45, 0.08],
);
export const ROBOT_TRIANGLE_COUNT = vertices.length / 6;
const local = new Float32Array(vertices);

export function robotGeometry(pose) {
  const out = new Float32Array(local.length);
  const [qx, qy, qz, qw] = pose.orientation || [
    0,
    0,
    Math.sin(pose.yaw / 2),
    Math.cos(pose.yaw / 2),
  ];
  for (let i = 0; i < local.length; i += 6) {
    const x = local[i],
      y = local[i + 1],
      z = local[i + 2];
    const tx = 2 * (qy * z - qz * y),
      ty = 2 * (qz * x - qx * z),
      tz = 2 * (qx * y - qy * x);
    out[i] = x + qw * tx + (qy * tz - qz * ty) + pose.position[0];
    out[i + 1] = y + qw * ty + (qz * tx - qx * tz) + pose.position[1];
    out[i + 2] = z + qw * tz + (qx * ty - qy * tx) + pose.position[2];
    out.set(local.subarray(i + 3, i + 6), i + 3);
  }
  return out;
}

export function wheelZoomFactor(event) {
  const pixels =
    event.deltaY *
    (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? 600 : 1);
  return Math.exp(Math.max(-200, Math.min(200, pixels)) * 0.002);
}

// A screen-readable locator ring, separate from the true-scale vehicle model.
export function robotLocator(pose, radius) {
  const result = [];
  const point = (a) => [
    pose.position[0] + radius * Math.cos(a),
    pose.position[1] + radius * Math.sin(a),
    pose.position[2] + 0.22,
    1,
    0.55,
    0.12,
  ];
  for (let i = 0; i < 40; i++)
    result.push(
      ...point((i * Math.PI) / 20),
      ...point(((i + 1) * Math.PI) / 20),
    );
  result.push(
    ...point(pose.yaw),
    pose.position[0] + radius * 1.5 * Math.cos(pose.yaw),
    pose.position[1] + radius * 1.5 * Math.sin(pose.yaw),
    pose.position[2] + 0.22,
    1,
    0.55,
    0.12,
  );
  return new Float32Array(result);
}
