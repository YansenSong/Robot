import { expect, test } from "vitest";
import { decodePointCloud } from "./pointCloud";
import { cloudProjection } from "./cloudProjection";

function cloud(big = false) {
  const bytes = new Uint8Array(64),
    view = new DataView(bytes.buffer);
  [0, 32].forEach((offset, row) =>
    [1, 2, 3].forEach((v, axis) =>
      view.setFloat32(offset + axis * 4, v + row, !big),
    ),
  );
  return {
    width: 1,
    height: 2,
    point_step: 16,
    row_step: 32,
    is_bigendian: big,
    fields: ["x", "y", "z"].map((name, i) => ({
      name,
      offset: i * 4,
      datatype: 7,
    })),
    data: bytes,
  };
}
test("decodes padded rows in both byte orders and base64 transport", () => {
  for (const big of [false, true]) {
    const message = cloud(big);
    expect([...decodePointCloud(message)]).toEqual([1, 2, 3, 2, 3, 4]);
    message.data = btoa(String.fromCharCode(...message.data));
    expect([...decodePointCloud(message)]).toEqual([1, 2, 3, 2, 3, 4]);
  }
});
test("rejects malformed buffers and unsupported fields", () => {
  expect(() => decodePointCloud({ ...cloud(), data: [1] })).toThrow("不完整");
  expect(() => decodePointCloud({ ...cloud(), fields: [] })).toThrow("XYZ");
});
test("filters nonfinite points and bounds the rendered count", () => {
  const message = cloud();
  new DataView(message.data.buffer).setFloat32(0, NaN, true);
  expect([...decodePointCloud(message)]).toEqual([2, 3, 4]);
  expect(decodePointCloud(cloud(), 1).length).toBe(3);
});

test("scan extents and empty frames do not move the camera until explicit reset", async () => {
  const { createCloudRenderer } = await import("./pointCloud");
  let center, camera, pointSize, heightRange;
  const gl = new Proxy(
    {
      getShaderParameter: () => true,
      getProgramParameter: () => true,
      getUniformLocation: (_, name) => name,
      uniform1f: (name, value) => {
        if (name === "pointSize") pointSize = value;
      },
      uniform2f: (name, min, max) => {
        if (name === "heightBounds") heightRange = [min, max];
      },
      uniform3fv: (name, value) => {
        if (name === "center") center = [...value];
      },
      uniformMatrix4fv: (name, transpose, value) => {
        if (name === "viewProjection") camera = [...value];
      },
    },
    { get: (target, key) => (key in target ? target[key] : () => {}) },
  );
  const renderer = createCloudRenderer({
    getContext: () => gl,
    clientWidth: 800,
    clientHeight: 600,
  });
  renderer.update(new Float32Array());
  renderer.update(new Float32Array([0, 0, 0, 10, 10, 2]));
  expect(pointSize).toBe(2.5 * Math.min(window.devicePixelRatio || 1, 2));
  expect(heightRange).toEqual([0, 2]);
  const initialCenter = [...center],
    initialCamera = [...camera];
  renderer.update(new Float32Array([-40, -20, -2, 20, 10, 4]));
  expect(center).toEqual(initialCenter);
  expect(camera).toEqual(initialCamera);
  renderer.update(new Float32Array());
  expect(center).toEqual(initialCenter);
  renderer.orbit(20, 10);
  renderer.zoom(0.8);
  const userCamera = [...camera];
  renderer.update(new Float32Array([-40, -20, -2, 20, 10, 4]));
  expect(center).toEqual(initialCenter);
  expect(camera).toEqual(userCamera);
  renderer.reset();
  expect(center).toEqual([-10, -5, 1]);
  renderer.setView("top");
  const topCamera = [...camera];
  expect(camera).toEqual([
    ...cloudProjection([-10, -5, 1], 0, Math.PI / 2, 39, 800 / 600, false),
  ]);
  expect(center).toEqual([-10, -5, 1]);
  renderer.setView("free");
  expect(camera).not.toEqual(topCamera);
  renderer.follow({ position: [1, 2, 0], yaw: 0 });
  const freeCamera = [...camera];
  renderer.follow({ position: [2, 3, 0], yaw: 1 });
  expect(camera).toEqual(freeCamera);
  renderer.setView("follow");
  expect(center).toEqual([2, 3, 0]);
  expect(camera).toEqual([
    ...cloudProjection(
      [2, 3, 0],
      Math.PI / 2 - 1,
      0.45,
      18 * Math.tan(Math.PI / 8),
      800 / 600,
      true,
    ),
  ]);
  renderer.update(new Float32Array([-90, -20, -2, 20, 10, 4]));
  expect(center).toEqual([2, 3, 0]);
  renderer.follow({ position: [4, 5, 0], yaw: 2 });
  expect(center).toEqual([4, 5, 0]);
  renderer.clearFollow();
  renderer.reset();
  expect(center).toEqual([4, 5, 0]);
  renderer.setView("top");
  const fixedCamera = [...camera];
  renderer.follow({ position: [9, 9, 0], yaw: 0 });
  expect(camera).toEqual(fixedCamera);
  renderer.pan(60, 30);
  expect(center[0]).toBeCloseTo(2.5088312);
  expect(center[1]).toBeCloseTo(5.7455844);
  expect(center[2]).toBeCloseTo(0);
  expect(camera.slice(0, 12)).toEqual(fixedCamera.slice(0, 12));
  const pannedCenter = [...center];
  renderer.follow({ position: [20, 20, 0], yaw: 2 });
  expect(center).toEqual(pannedCenter);
  renderer.setView("follow");
  renderer.pan(10, 10);
  const detachedCenter = [...center];
  renderer.follow({ position: [30, 30, 0], yaw: 1 });
  expect(center).toEqual(detachedCenter);
  renderer.dispose();
});

test("display history expires scans, clears on frame change and caps point count", async () => {
  const { createCloudHistory } = await import("./pointCloud");
  const history = createCloudHistory(2);
  const point = (x) => new Float32Array([x, 0, 0]);
  expect([...history(point(1), "odom", 0, 3000)]).toEqual([1, 0, 0]);
  expect([...history(point(2), "odom", 1000, 3000)]).toEqual([
    2, 0, 0, 1, 0, 0,
  ]);
  expect([...history(point(3), "odom", 2000, 3000)]).toEqual([
    3, 0, 0, 2, 0, 0,
  ]);
  expect([...history(point(4), "odom", 6000, 3000)]).toEqual([4, 0, 0]);
  expect([...history(point(5), "map", 6100, 3000)]).toEqual([5, 0, 0]);
  expect([...history(point(6), "map", 6200, 0)]).toEqual([6, 0, 0]);
});
