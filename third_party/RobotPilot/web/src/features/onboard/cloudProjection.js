// Column-major OpenGL projection * view matrix. World units stay uniform on XYZ.
export function cloudProjection(
  center,
  azimuth,
  elevation,
  scale,
  aspect,
  perspective,
) {
  const ca = Math.cos(azimuth),
    sa = Math.sin(azimuth);
  const ce = Math.cos(elevation),
    se = Math.sin(elevation);
  const right = [ca, -sa, 0];
  const up = [se * sa, se * ca, ce];
  const back = [-ce * sa, -ce * ca, se];
  const tangent = Math.tan(Math.PI / 8); // 45 degree vertical field of view
  const distance = scale / tangent;
  const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
  const view = [
    right[0],
    up[0],
    back[0],
    0,
    right[1],
    up[1],
    back[1],
    0,
    right[2],
    up[2],
    back[2],
    0,
    -dot(right, center),
    -dot(up, center),
    -dot(back, center) - distance,
    1,
  ];
  const near = Math.max(0.01, distance / 10000),
    far = distance + 40000;
  const projection = perspective
    ? [
        1 / (tangent * aspect),
        0,
        0,
        0,
        0,
        1 / tangent,
        0,
        0,
        0,
        0,
        -(far + near) / (far - near),
        -1,
        0,
        0,
        (-2 * far * near) / (far - near),
        0,
      ]
    : [
        1 / (scale * aspect),
        0,
        0,
        0,
        0,
        1 / scale,
        0,
        0,
        0,
        0,
        -2 / (far - near),
        0,
        0,
        0,
        -(far + near) / (far - near),
        1,
      ];
  const result = new Float32Array(16);
  for (let column = 0; column < 4; column++) {
    for (let row = 0; row < 4; row++) {
      for (let k = 0; k < 4; k++) {
        result[column * 4 + row] +=
          projection[k * 4 + row] * view[column * 4 + k];
      }
    }
  }
  return result;
}
