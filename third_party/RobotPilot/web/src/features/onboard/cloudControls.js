import { wheelZoomFactor } from "./robotModel";

export function attachCloudControls(canvas, getRenderer, enterFree, getView) {
  let drag = null;
  const down = (event) => {
    if ((event.button !== 0 && event.button !== 1) || drag) return;
    event.preventDefault();
    drag = {
      id: event.pointerId,
      x: event.clientX,
      y: event.clientY,
      pan: event.button === 1,
    };
    canvas.setPointerCapture(event.pointerId);
  };
  const move = (event) => {
    if (!drag || drag.id !== event.pointerId) return;
    const dx = event.clientX - drag.x,
      dy = event.clientY - drag.y;
    if (dx === 0 && dy === 0) return;
    if (drag.pan) {
      getRenderer()?.pan(dx, dy);
      if (getView() === "follow") enterFree?.();
    } else {
      getRenderer()?.orbit(dx, dy);
      enterFree?.();
    }
    drag.x = event.clientX;
    drag.y = event.clientY;
  };
  const end = (event) => {
    if (drag?.id === event.pointerId) drag = null;
  };
  const wheel = (event) => {
    event.preventDefault();
    getRenderer()?.zoom(wheelZoomFactor(event));
  };
  const aux = (event) => {
    if (event.button === 1) event.preventDefault();
  };
  const handlers = {
    pointerdown: down,
    pointermove: move,
    pointerup: end,
    pointercancel: end,
    lostpointercapture: end,
    wheel,
    auxclick: aux,
  };
  for (const [type, fn] of Object.entries(handlers))
    canvas.addEventListener(type, fn, { passive: false });
  return () => {
    for (const [type, fn] of Object.entries(handlers))
      canvas.removeEventListener(type, fn);
  };
}
