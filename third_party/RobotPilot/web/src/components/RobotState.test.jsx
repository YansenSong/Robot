import React from "react";
import { act, render } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import RobotState from "./RobotState";
import { AppConfig } from "../shared/constants/index";

vi.mock("../app/App", () => {
  const ros = {};
  return { useRos: () => ros };
});
vi.mock("../shared/ui/Dashboard", () => ({ MetricCard: ({ value }) => value }));

test("only fresh localization supplies coordinates, including after recovery", () => {
  vi.useFakeTimers();
  const topics = {};
  vi.stubGlobal("ROSLIB", {
    Topic: class {
      constructor({ name }) { this.name = name; }
      subscribe(callback) { topics[this.name] = callback; }
      unsubscribe() { delete topics[this.name]; }
    },
  });
  const view = render(<RobotState separateHeading showVelocity={false} />);
  try {
    const msg = {
      pose: { pose: { position: { x: -0.71, y: 0.04 }, orientation: { w: 1, x: 0, y: 0, z: 0 } } },
      twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } },
    };
    act(() => topics[AppConfig.ROBOT_POSE_TOPIC](msg));
    expect(view.container.textContent).not.toContain("-0.71");
    const publish = () => act(() => topics[AppConfig.LOCALIZATION_POSE_TOPIC](msg));
    publish();
    expect(view.container.textContent).toContain("-0.71");
    act(() => vi.advanceTimersByTime(1501));
    expect(view.container.textContent).not.toContain("-0.71");
    publish();
    expect(view.container.textContent).toContain("-0.71");
  } finally {
    view.unmount();
    vi.unstubAllGlobals();
    vi.useRealTimers();
  }
});
