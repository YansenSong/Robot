import { expect, test } from "vitest";
import { followPose } from "./followPose";
const message = {
  header: { frame_id: "odom" },
  child_frame_id: "rear_axle_link",
  pose: {
    pose: {
      position: { x: 2, y: 3, z: 1 },
      orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
    },
  },
};
test("uses robot position and normalized yaw in the cloud coordinate frame", () => {
  expect(followPose(message, "/odom").position).toEqual([2, 3, 1]);
  expect(followPose(message, "odom").yaw).toBeCloseTo(Math.PI / 2);
});
test("does not follow untransformed frames, lidar poses or invalid quaternions", () => {
  expect(followPose(message, "map")).toBeNull();
  expect(
    followPose({ ...message, child_frame_id: "laser_link" }, "odom"),
  ).toBeNull();
  expect(followPose(null, "odom")).toBeNull();
  expect(
    followPose(
      {
        ...message,
        pose: {
          pose: {
            position: { x: 0, y: 0, z: 0 },
            orientation: { x: 0, y: 0, z: 0, w: 0 },
          },
        },
      },
      "odom",
    ),
  ).toBeNull();
});
