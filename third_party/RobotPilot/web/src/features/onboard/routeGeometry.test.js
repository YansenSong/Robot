import { expect, test } from "vitest";
import {
  createRouteTransforms,
  pathPoints,
  routeGeometry,
} from "./routeGeometry";
const tf = (parent, child, x, y, yaw = 0) => ({
  header: { frame_id: parent },
  child_frame_id: child,
  transform: {
    translation: { x, y, z: 0 },
    rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
  },
});
const path = {
  header: { frame_id: "map" },
  poses: [
    { pose: { position: { x: 10, y: 1, z: 0 } } },
    { pose: { position: { x: 10, y: 2, z: 0 } } },
  ],
};
test("path converts through inverse TF with translation and rotation", () => {
  const graph = createRouteTransforms();
  graph.update(
    { transforms: [tf("map", "odom", 10, 0, Math.PI / 2)] },
    true,
    0,
  );
  const points = pathPoints(path, "/odom", graph, 5000);
  expect(points[0]).toBeCloseTo(1);
  expect(points[1]).toBeCloseTo(0);
  expect(points[2]).toBeCloseTo(0.06);
  expect(points[3]).toBeCloseTo(2);
  expect(points[4]).toBeCloseTo(0);
});
test("composes multi-hop transforms and rejects missing or expired dynamic TF", () => {
  const graph = createRouteTransforms();
  expect(pathPoints(path, "odom", graph, 0)).toBeNull();
  graph.update({ transforms: [tf("map", "middle", 4, 0)] }, true, 0);
  graph.update({ transforms: [tf("middle", "odom", 6, 0)] }, false, 0);
  expect(pathPoints(path, "odom", graph, 100)[0]).toBeCloseTo(0);
  expect(pathPoints(path, "odom", graph, 2100)).toBeNull();
  expect(pathPoints({ poses: [] }, "odom", graph)).toHaveLength(0);
});
test("invalid points or mixed frames hide the route rather than drawing incorrect segments", () => {
  const graph = createRouteTransforms();
  expect(
    pathPoints(
      { ...path, poses: [{ pose: { position: { x: NaN, y: 0, z: 0 } } }] },
      "map",
      graph,
    ),
  ).toBeNull();
  expect(
    pathPoints(
      { ...path, poses: [{ ...path.poses[0], header: { frame_id: "odom" } }] },
      "map",
      graph,
    ),
  ).toBeNull();
});
test("tube geometry retains corners, tolerates repeated points and clears an empty path", () => {
  const mesh = routeGeometry(
    new Float32Array([0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 0]),
  );
  expect(mesh.length).toBe(2 * 4 * 6 * 3);
  expect([...mesh].every(Number.isFinite)).toBe(true);
  expect(routeGeometry(new Float32Array())).toHaveLength(0);
  const vertical = routeGeometry(new Float32Array([0, 0, 0, 0, 0, 1]));
  expect([...vertical].every(Number.isFinite)).toBe(true);
});
