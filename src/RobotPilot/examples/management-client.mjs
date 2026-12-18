/** Minimal company-frontend client. Use from the same HTTPS origin as the API. */
export class RobotManagementClient {
  constructor(robotId, csrfToken, baseUrl = "") {
    this.root = `${baseUrl}/api/v1/robots/${encodeURIComponent(robotId)}`;
    this.csrfToken = csrfToken;
  }

  async request(path, { method = "GET", body, key } = {}) {
    const response = await fetch(this.root + path, {
      method,
      credentials: "include",
      headers: {
        ...(body === undefined ? {} : { "Content-Type": "application/json" }),
        ...(method === "GET" ? {} : { "X-CSRF-Token": this.csrfToken }),
        ...(key ? { "Idempotency-Key": key } : {}),
      },
      ...(body === undefined ? {} : { body: JSON.stringify(body) }),
    });
    const value = await response.json();
    if (!response.ok) {
      throw Object.assign(new Error(value.message || "Robot request failed"), {
        status: response.status, response: value,
      });
    }
    return value;
  }

  // Persist the key before sending. Reuse it if the response is interrupted.
  mapOperation(action, parameters, key) {
    return this.request("/map-operations", {
      method: "POST", key, body: { action, parameters },
    });
  }

  routeOperation(action, parameters, key) {
    return this.request("/route-operations", {
      method: "POST", key, body: { action, parameters },
    });
  }

  softwareStop(action, reason, key) {
    return this.request("/software-stop/commands", {
      method: "POST", key, body: { action, reason },
    });
  }

  getOperation(id) {
    return this.request(`/operations/${encodeURIComponent(id)}`);
  }

  operationEvents(onOperation) {
    const events = new EventSource(`${this.root}/operations/events`, {
      withCredentials: true,
    });
    events.addEventListener("operation", event => onOperation(JSON.parse(event.data)));
    return events; // Call .close() when leaving the page.
  }

  telemetry(stream, onFrame, onStatus, options = {}) {
    const url = new URL(`${this.root}/telemetry/ws`, window.location.href);
    url.protocol = url.protocol === "https:" ? "wss:" : "ws:";
    const socket = new WebSocket(url);
    socket.addEventListener("open", () => socket.send(JSON.stringify({
      type: "subscribe", stream, max_rate_hz: 1,
      max_points: 5000, encoding: "gzip+base64", ...options,
    })));
    // Serialize decoding to preserve frame order. Always handle application errors.
    let decoding = Promise.resolve();
    socket.addEventListener("message", event => {
      decoding = decoding.then(async () => {
        const message = JSON.parse(event.data);
        if (message.type !== "telemetry") return onStatus?.(message);
        let payload = message.data;
        if (message.encoding === "gzip+base64") {
          const bytes = Uint8Array.from(atob(payload), c => c.charCodeAt(0));
          const unpacked = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
          payload = await new Response(unpacked).json();
        }
        onFrame({ ...message, data: payload });
      }).catch(error => onStatus?.({ type: "client_error", message: error.message }));
    });
    return socket; // Reconnect/resubscribe on close; call .close() on page exit.
  }
}
