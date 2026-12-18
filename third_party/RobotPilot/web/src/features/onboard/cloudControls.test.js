import { expect, test, vi } from "vitest";
import { attachCloudControls } from "./cloudControls";
function setup(view = "top") {
  const canvas = document.createElement("canvas");
  canvas.setPointerCapture = vi.fn();
  const renderer = { pan: vi.fn(), orbit: vi.fn(), zoom: vi.fn() },
    enterFree = vi.fn();
  const dispose = attachCloudControls(
    canvas,
    () => renderer,
    enterFree,
    () => view,
  );
  const dispatch = (type, values) => {
    const event = new Event(type, { cancelable: true });
    Object.assign(event, { pointerId: 1, ...values });
    canvas.dispatchEvent(event);
    return event;
  };
  return { canvas, renderer, enterFree, dispose, dispatch };
}
test("middle drag pans without orbiting or leaving top view; cleanup removes input", () => {
  const s = setup();
  expect(
    s.dispatch("pointerdown", { button: 1, clientX: 10, clientY: 20 })
      .defaultPrevented,
  ).toBe(true);
  s.dispatch("pointermove", { clientX: 30, clientY: 25 });
  expect(s.renderer.pan).toHaveBeenCalledWith(20, 5);
  expect(s.renderer.orbit).not.toHaveBeenCalled();
  expect(s.enterFree).not.toHaveBeenCalled();
  s.dispatch("pointerup", {});
  s.dispatch("pointermove", { clientX: 50, clientY: 50 });
  expect(s.renderer.pan).toHaveBeenCalledTimes(1);
  s.dispose();
  s.dispatch("wheel", { deltaY: 100, deltaMode: 0 });
  expect(s.renderer.zoom).not.toHaveBeenCalled();
});
test("left drag rotates; middle drag exits follow; wheel does not change mode", () => {
  const s = setup("follow");
  s.dispatch("pointerdown", { button: 0, clientX: 0, clientY: 0 });
  s.dispatch("pointermove", { clientX: 5, clientY: 6 });
  expect(s.renderer.orbit).toHaveBeenCalledWith(5, 6);
  s.dispatch("pointercancel", {});
  s.enterFree.mockClear();
  s.dispatch("pointerdown", { button: 1, clientX: 0, clientY: 0 });
  s.dispatch("pointermove", { clientX: 2, clientY: 3 });
  expect(s.renderer.pan).toHaveBeenCalledWith(2, 3);
  expect(s.enterFree).toHaveBeenCalledTimes(1);
  s.enterFree.mockClear();
  expect(
    s.dispatch("wheel", { deltaY: -100, deltaMode: 0 }).defaultPrevented,
  ).toBe(true);
  expect(s.renderer.zoom.mock.calls[0][0]).toBeLessThan(1);
  expect(s.enterFree).not.toHaveBeenCalled();
  s.dispose();
});
