import { describe, expect, test } from "vitest";

import { AppConfig } from "./index";

describe("vehicle topic contract", () => {
  test("matches the real vehicle outputs", () => {
    expect(AppConfig.SCAN_TOPIC).toBe("/scan");
    expect(AppConfig.ROBOT_POSE_TOPIC).toBe("/odom");
    expect(AppConfig.ROBOT_VELOCITY_TOPIC).toBe("/odom");
    expect(AppConfig.LOCALIZATION_POSE_TOPIC).toBe(
      "/liorf_localization/mapping/odometry",
    );
    expect(AppConfig.LOCALIZATION_POSE_TYPE).toBe("nav_msgs/Odometry");
    expect(AppConfig.NAVIGATION_STATE_TOPIC).toBe("/navigation/state");
    expect(AppConfig.NAVIGATION_STATE_TYPE).toBe("nav_status/NavigationStatus");
  });
});
