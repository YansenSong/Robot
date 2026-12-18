import { expect, test } from "vitest";
import { cloudProjection } from "./cloudProjection";

function project(matrix, point) {
  const vector = [...point, 1];
  const clip = [0, 1, 2, 3].map((row) =>
    vector.reduce((sum, v, i) => sum + matrix[i * 4 + row] * v, 0),
  );
  return clip.slice(0, 3).map((v) => v / clip[3]);
}

test("orthographic top view keeps equal world distances equal in pixels at all aspect ratios", () => {
  for (const aspect of [0.5, 1, 2]) {
    const matrix = cloudProjection(
      [10, 20, 3],
      0,
      Math.PI / 2,
      10,
      aspect,
      false,
    );
    const origin = project(matrix, [10, 20, 3]);
    const x = project(matrix, [12, 20, 3]),
      y = project(matrix, [10, 22, 3]);
    expect(origin[0]).toBeCloseTo(0);
    expect(origin[1]).toBeCloseTo(0);
    expect((x[0] - origin[0]) * aspect).toBeCloseTo(y[1] - origin[1]);
  }
});
test("side view preserves horizontal and vertical scale", () => {
  const matrix = cloudProjection([0, 0, 0], 0, 0, 10, 2, false);
  const x = project(matrix, [2, 0, 0]),
    z = project(matrix, [0, 0, 2]);
  expect(x[0] * 2).toBeCloseTo(z[1]);
});
test("nearer points win the depth test in top, side and perspective views", () => {
  for (const perspective of [false, true]) {
    for (const [azimuth, elevation] of [
      [0, Math.PI / 2],
      [0, 0],
      [0.6, 0.65],
    ]) {
      const back = [
        -Math.cos(elevation) * Math.sin(azimuth),
        -Math.cos(elevation) * Math.cos(azimuth),
        Math.sin(elevation),
      ];
      const matrix = cloudProjection(
        [0, 0, 0],
        azimuth,
        elevation,
        10,
        1,
        perspective,
      );
      expect(project(matrix, back)[2]).toBeLessThan(
        project(
          matrix,
          back.map((v) => -v),
        )[2],
      );
    }
  }
});
test("perspective has depth foreshortening while orthographic views remain parallel", () => {
  const near = [2, -2, 0],
    far = [2, 2, 0]; // Side view camera is on negative Y.
  const perspective = cloudProjection([0, 0, 0], 0, 0, 10, 1, true);
  expect(project(perspective, near)[0]).toBeGreaterThan(
    project(perspective, far)[0],
  );
  const ortho = cloudProjection([0, 0, 0], 0, 0, 10, 1, false);
  expect(project(ortho, near)[0]).toBeCloseTo(project(ortho, far)[0]);
});
