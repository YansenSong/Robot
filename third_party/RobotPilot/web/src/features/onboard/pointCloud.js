import { cloudProjection } from "./cloudProjection";
import { routeGeometry } from "./routeGeometry";
import {
  robotGeometry,
  robotLocator,
  ROBOT_TRIANGLE_COUNT,
} from "./robotModel";

// PointCloud2 rows may contain padding; never assume packed XYZ floats.
export function decodePointCloud(message, limit = 80000) {
  const {
    width,
    height,
    point_step: step,
    row_step: rowStep,
    fields,
  } = message;
  if (
    !Number.isInteger(width) ||
    !Number.isInteger(height) ||
    width < 1 ||
    height < 1 ||
    !Number.isInteger(step) ||
    step < 1 ||
    rowStep < width * step
  )
    throw new Error("点云尺寸无效");
  const axes = ["x", "y", "z"].map((name) =>
    fields?.find((f) => f.name === name),
  );
  if (
    axes.some(
      (f) =>
        !f ||
        ![7, 8].includes(f.datatype) ||
        f.offset < 0 ||
        f.offset + (f.datatype === 7 ? 4 : 8) > step,
    )
  )
    throw new Error("点云需要 float32/float64 XYZ 字段");
  const bytes =
    typeof message.data === "string"
      ? Uint8Array.from(atob(message.data), (c) => c.charCodeAt(0))
      : new Uint8Array(message.data);
  if (bytes.length < (height - 1) * rowStep + width * step)
    throw new Error("点云数据不完整");
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const stride = Math.max(1, Math.ceil((width * height) / limit));
  const points = [];
  for (let i = 0; i < width * height; i += stride) {
    const offset = Math.floor(i / width) * rowStep + (i % width) * step;
    const xyz = axes.map((f) =>
      view[f.datatype === 7 ? "getFloat32" : "getFloat64"](
        offset + f.offset,
        !message.is_bigendian,
      ),
    );
    if (xyz.every(Number.isFinite)) points.push(...xyz);
  }
  return new Float32Array(points);
}

// A bounded display history, cleared whenever its coordinate frame changes.
export function createCloudHistory(limit = 80000) {
  let frames = [],
    frameId;
  return (points, frame, now, duration) => {
    if (frame !== frameId || !duration) frames = [];
    frameId = frame;
    frames = frames.filter((entry) => now - entry.time <= duration);
    frames.push({ points, time: now });
    let remaining = limit;
    const chunks = [];
    for (let i = frames.length - 1; i >= 0 && remaining > 0; i--) {
      const chunk = frames[i].points.subarray(0, remaining * 3);
      chunks.push(chunk);
      remaining -= chunk.length / 3;
    }
    // Keep memory bounded as well as the GPU upload.
    frames = frames.slice(-chunks.length);
    const output = new Float32Array((limit - remaining) * 3);
    let offset = 0;
    for (const chunk of chunks) {
      output.set(chunk, offset);
      offset += chunk.length;
    }
    return output;
  };
}

export function createCloudRenderer(canvas) {
  const gl = canvas.getContext("webgl", { antialias: false });
  if (!gl) throw new Error("此设备未启用 WebGL，无法显示三维点云");
  const shaders = [];
  const shader = (type, source) => {
    const s = gl.createShader(type);
    shaders.push(s);
    gl.shaderSource(s, source);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS))
      throw new Error("点云着色器初始化失败");
    return s;
  };
  const program = gl.createProgram();
  gl.attachShader(
    program,
    shader(
      gl.VERTEX_SHADER,
      `attribute vec3 p; attribute vec3 color; uniform float model; uniform vec3 center; uniform mat4 viewProjection; uniform vec2 heightBounds; uniform float pointSize; varying vec3 surfaceColor;
  vec3 heightColor(float t){
    float hue=clamp(t,0.0,1.0)*5.0/6.0;
    vec3 wave=abs(fract(vec3(hue)+vec3(0.0,2.0/3.0,1.0/3.0))*6.0-3.0);
    return clamp(wave-1.0,0.0,1.0);
  }
  void main(){gl_Position=viewProjection*vec4(p,1.0);
  gl_PointSize=pointSize; float h=(p.z-heightBounds.x)/max(heightBounds.y-heightBounds.x,0.001);
  surfaceColor=model>0.5?color:heightColor(h);}`,
    ),
  );
  gl.attachShader(
    program,
    shader(
      gl.FRAGMENT_SHADER,
      `precision mediump float; varying vec3 surfaceColor; void main(){gl_FragColor=vec4(surfaceColor,1.0);}`,
    ),
  );
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS))
    throw new Error("点云渲染初始化失败");
  const buffer = gl.createBuffer();
  const robotBuffer = gl.createBuffer();
  const locatorBuffer = gl.createBuffer();
  const routeBuffer = gl.createBuffer();
  let routeCount = 0;
  let count = 0,
    center = [0, 0, 0],
    latestCenter = [0, 0, 0],
    radius = 20;
  let heightBounds = [0, 1];
  const camera = [0.6, 0.65, 20, 0];
  let perspective = true;
  let mode = "free",
    robotPose = null;
  const followScale = 18 * Math.tan(Math.PI / 8);
  const trackRobot = () => {
    if (!robotPose || mode !== "follow") return;
    center = [...robotPose.position];
    camera[0] = Math.PI / 2 - robotPose.yaw;
    camera[1] = 0.45;
  };
  const draw = () => {
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.round(canvas.clientWidth * ratio));
    canvas.height = Math.max(1, Math.round(canvas.clientHeight * ratio));
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0.025, 0.045, 0.075, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.useProgram(program);
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    const loc = gl.getAttribLocation(program, "p");
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
    const colorLoc = gl.getAttribLocation(program, "color");
    gl.disableVertexAttribArray(colorLoc);
    gl.vertexAttrib3f(colorLoc, 1, 0.45, 0.08);
    gl.uniform1f(gl.getUniformLocation(program, "model"), 0);
    gl.uniform1f(gl.getUniformLocation(program, "pointSize"), 2.5 * ratio);
    gl.uniform2f(
      gl.getUniformLocation(program, "heightBounds"),
      ...heightBounds,
    );
    gl.uniform3fv(gl.getUniformLocation(program, "center"), center);
    gl.uniformMatrix4fv(
      gl.getUniformLocation(program, "viewProjection"),
      false,
      cloudProjection(
        center,
        camera[0],
        camera[1],
        camera[2],
        canvas.width / canvas.height,
        perspective,
      ),
    );
    gl.drawArrays(gl.POINTS, 0, count);
    if (routeCount) {
      gl.uniform1f(gl.getUniformLocation(program, "model"), 1);
      gl.vertexAttrib3f(colorLoc, 0.4, 1, 0.7);
      gl.bindBuffer(gl.ARRAY_BUFFER, routeBuffer);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.TRIANGLES, 0, routeCount);
    }
    if (robotPose) {
      gl.uniform1f(gl.getUniformLocation(program, "model"), 1);
      gl.bindBuffer(gl.ARRAY_BUFFER, robotBuffer);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 24, 0);
      gl.enableVertexAttribArray(colorLoc);
      gl.vertexAttribPointer(colorLoc, 3, gl.FLOAT, false, 24, 12);
      gl.drawArrays(gl.TRIANGLES, 0, ROBOT_TRIANGLE_COUNT);
      const locator = robotLocator(robotPose, Math.max(0.5, camera[2] * 0.025));
      gl.bindBuffer(gl.ARRAY_BUFFER, locatorBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, locator, gl.DYNAMIC_DRAW);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 24, 0);
      gl.vertexAttribPointer(colorLoc, 3, gl.FLOAT, false, 24, 12);
      // The locator remains visible through points; the solid model uses depth.
      gl.disable(gl.DEPTH_TEST);
      gl.drawArrays(gl.LINES, 0, locator.length / 6);
    }
  };
  let first = true;
  return {
    draw,
    updatePath(points) {
      const mesh = routeGeometry(points);
      routeCount = mesh.length / 3;
      gl.bindBuffer(gl.ARRAY_BUFFER, routeBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, mesh, gl.DYNAMIC_DRAW);
      draw();
    },
    update(points) {
      count = points.length / 3;
      if (count) {
        const min = [Infinity, Infinity, Infinity],
          max = [-Infinity, -Infinity, -Infinity];
        for (let i = 0; i < points.length; i++) {
          const a = i % 3;
          min[a] = Math.min(min[a], points[i]);
          max[a] = Math.max(max[a], points[i]);
        }
        latestCenter = min.map((v, i) => (v + max[i]) / 2);
        heightBounds = [min[2], max[2]];
        radius = Math.max(...min.map((v, i) => max[i] - v), 2) * 0.65;
        if (first) {
          // Fit once. Changing scan extents must never move the camera.
          if (mode !== "follow") {
            center = latestCenter;
            camera[2] = radius;
          }
          first = false;
        }
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.bufferData(gl.ARRAY_BUFFER, points, gl.DYNAMIC_DRAW);
      draw();
    },
    orbit(dx, dy) {
      mode = "free";
      perspective = true;
      camera[0] += dx * 0.008;
      camera[1] = Math.max(0, Math.min(Math.PI / 2, camera[1] + dy * 0.008));
      draw();
    },
    zoom(factor) {
      camera[2] = Math.max(0.5, Math.min(10000, camera[2] * factor));
      draw();
    },
    pan(dx, dy) {
      if (mode === "follow") mode = "free";
      const units = (2 * camera[2]) / Math.max(1, canvas.clientHeight);
      const ca = Math.cos(camera[0]),
        sa = Math.sin(camera[0]);
      const se = Math.sin(camera[1]),
        ce = Math.cos(camera[1]);
      const right = [ca, -sa, 0],
        up = [se * sa, se * ca, ce];
      center = center.map((v, i) => v + units * (-dx * right[i] + dy * up[i]));
      draw();
    },
    setView(view) {
      if (!["top", "free", "follow"].includes(view)) return;
      const previous = mode;
      mode = view;
      perspective = view !== "top";
      const presets = {
        top: [0, Math.PI / 2],
      };
      if (view === "top") {
        [camera[0], camera[1]] = presets.top;
      } else if (view === "follow") {
        if (previous !== "follow") camera[2] = followScale;
        trackRobot();
      } else if (previous === "top") {
        [camera[0], camera[1]] = [0.6, 0.65];
      }
      draw();
    },
    follow(pose) {
      robotPose = pose;
      gl.bindBuffer(gl.ARRAY_BUFFER, robotBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, robotGeometry(pose), gl.DYNAMIC_DRAW);
      trackRobot();
      draw();
    },
    clearFollow() {
      const visible = !!robotPose;
      robotPose = null;
      if (visible) draw();
    },
    reset() {
      if (mode === "follow") {
        camera[2] = followScale;
        trackRobot();
      } else {
        center = latestCenter;
        [camera[0], camera[1]] =
          mode === "top" ? [0, Math.PI / 2] : [0.6, 0.65];
        camera[2] = radius;
      }
      draw();
    },
    dispose() {
      gl.deleteBuffer(buffer);
      gl.deleteBuffer(robotBuffer);
      gl.deleteBuffer(locatorBuffer);
      gl.deleteBuffer(routeBuffer);
      gl.deleteProgram(program);
      shaders.forEach((s) => gl.deleteShader(s));
    },
  };
}
