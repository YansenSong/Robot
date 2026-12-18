import { expect, test } from "vitest";
import {
  robotGeometry,
  robotLocator,
  ROBOT_TRIANGLE_COUNT,
  wheelZoomFactor,
} from "./robotModel";
test("robot mesh follows base position and heading without changing scale", () => {
  const origin = robotGeometry({ position: [0, 0, 0], yaw: 0 });
  const moved = robotGeometry({ position: [2, 3, 1], yaw: Math.PI / 2 });
  expect(origin.length).toBe(ROBOT_TRIANGLE_COUNT * 6);
  for (let i = 0; i < origin.length; i += 6) {
    expect(moved[i]).toBeCloseTo(2 - origin[i + 1]);
    expect(moved[i + 1]).toBeCloseTo(3 + origin[i]);
    expect(moved[i + 2]).toBeCloseTo(1 + origin[i + 2]);
    expect([...moved.slice(i + 3, i + 6)]).toEqual([
      ...origin.slice(i + 3, i + 6),
    ]);
  }
});
test("quaternion rotation preserves robot roll and pitch", () => {
  const original = robotGeometry({ position: [0, 0, 0], yaw: 0 });
  const tilted = robotGeometry({
    position: [0, 0, 0],
    orientation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
  });
  expect(tilted[1]).toBeCloseTo(-original[2]);
  expect(tilted[2]).toBeCloseTo(original[1]);
});
test("locator is centered on the robot with heading at its yaw", () => {
  const locator = robotLocator({ position: [2, 3, 1], yaw: Math.PI / 2 }, 1);
  expect([...locator.slice(-6, -3)]).toEqual([2, 4.5, Math.fround(1.22)]);
});
test("wheel zoom has correct direction and supports pixel, line and page deltas", () => {
  expect(wheelZoomFactor({ deltaY: -100, deltaMode: 0 })).toBeLessThan(1);
  expect(wheelZoomFactor({ deltaY: 100, deltaMode: 0 })).toBeGreaterThan(1);
  expect(wheelZoomFactor({ deltaY: 1, deltaMode: 1 })).toBe(
    wheelZoomFactor({ deltaY: 16, deltaMode: 0 }),
  );
  expect(wheelZoomFactor({ deltaY: 1, deltaMode: 2 })).toBeLessThan(2);
});
