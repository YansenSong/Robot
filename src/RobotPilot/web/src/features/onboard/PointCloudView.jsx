import React, { useEffect, useRef, useState } from "react";
import { useRos, useRosStatus } from "../../app/App";
import {
  createCloudRenderer,
  decodePointCloud,
  createCloudHistory,
} from "./pointCloud";
import { followPose } from "./followPose";
import { attachCloudControls } from "./cloudControls";
import { createRouteTransforms, pathPoints } from "./routeGeometry";
import { AppConfig } from "../../shared/constants";

export default function PointCloudView({ topic, view = "free", onOrbit }) {
  const ros = useRos();
  const connection = useRosStatus();
  const [duration, setDuration] = useState(3000);
  const isScan = topic.includes("cloud_registered");
  const retention = isScan ? duration : 0;
  const selectedView = useRef(view);
  selectedView.current = view;
  const robot = useRef(null),
    cloudFrame = useRef("");
  const route = useRef(null),
    transforms = useRef(createRouteTransforms()),
    renderedRoute = useRef(null);
  const [routeStatus, setRouteStatus] = useState("");
  const applyRoute = () => {
    if (!renderer.current) return;
    const points = pathPoints(
      route.current,
      cloudFrame.current,
      transforms.current,
    );
    setRouteStatus(
      points === null
        ? "等待规划路径的坐标变换"
        : points.length
        ? "浅绿色：规划路径"
        : "",
    );
    const next = points || new Float32Array();
    if (
      !renderedRoute.current ||
      next.length !== renderedRoute.current.length ||
      next.some((v, i) => v !== renderedRoute.current[i])
    ) {
      renderer.current.updatePath(next);
      renderedRoute.current = next;
    }
  };
  const applyRobotPose = () => {
    const pose =
      robot.current && Date.now() - robot.current.received < 1500
        ? followPose(robot.current.message, cloudFrame.current)
        : null;
    if (pose) renderer.current?.follow(pose);
    else renderer.current?.clearFollow();
  };
  const canvas = useRef(null),
    renderer = useRef(null);
  const enterFree = useRef(onOrbit);
  enterFree.current = onOrbit;
  const [info, setInfo] = useState({
    time: 0,
    count: 0,
    frame: "—",
    error: "",
  });
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const timer = setInterval(() => {
      applyRobotPose();
      applyRoute();
      setNow(Date.now());
    }, 1000);
    return () => clearInterval(timer);
  }, []);
  useEffect(
    () =>
      attachCloudControls(
        canvas.current,
        () => renderer.current,
        () => enterFree.current?.(),
        () => selectedView.current,
      ),
    [],
  );
  useEffect(() => {
    const bindings = [];
    const subscribe = (name, messageType, receive, throttle_rate = 0) => {
      const topic = new window.ROSLIB.Topic({
        ros,
        name,
        messageType,
        throttle_rate,
        queue_length: 1,
      });
      topic.subscribe(receive);
      bindings.push([topic, receive]);
    };
    subscribe(AppConfig.PLAN_TOPIC, "nav_msgs/Path", (message) => {
      route.current = message;
      applyRoute();
    });
    subscribe(AppConfig.GOAL_POSE_TOPIC, "geometry_msgs/PoseStamped", () => {
      route.current = null;
      applyRoute();
    });
    for (const [name, isStatic] of [
      [AppConfig.TF_TOPIC, false],
      [AppConfig.UI_TF_STATIC_TOPIC, true],
    ]) {
      subscribe(
        name,
        "tf2_msgs/TFMessage",
        (message) => {
          transforms.current.update(message, isStatic);
          applyRoute();
        },
        100,
      );
    }
    return () => {
      bindings.forEach(([topic, receive]) => topic.unsubscribe(receive));
      route.current = null;
      transforms.current = createRouteTransforms();
    };
  }, [ros]);
  useEffect(() => {
    const poseTopic = new window.ROSLIB.Topic({
      ros,
      name: "/odom",
      messageType: "nav_msgs/Odometry",
      throttle_rate: 100,
      queue_length: 1,
    });
    const receive = (message) => {
      robot.current = { message, received: Date.now() };
      applyRobotPose();
    };
    poseTopic.subscribe(receive);
    return () => {
      poseTopic.unsubscribe(receive);
      robot.current = null;
    };
  }, [ros]);
  useEffect(() => {
    setInfo({ time: 0, count: 0, frame: "—", error: "" });
    cloudFrame.current = "";
    renderedRoute.current = null;
    let view;
    try {
      view = createCloudRenderer(canvas.current);
      renderer.current = view;
      view.setView(selectedView.current);
    } catch (error) {
      setInfo((i) => ({ ...i, error: error.message }));
      return;
    }
    const observer = new ResizeObserver(view.draw);
    observer.observe(canvas.current);
    view.draw();
    const subscription = new window.ROSLIB.Topic({
      ros,
      name: topic,
      messageType: "sensor_msgs/PointCloud2",
      throttle_rate: 500,
      queue_length: 1,
    });
    const history = createCloudHistory();
    const receive = (message) => {
      try {
        cloudFrame.current = message.header?.frame_id || "";
        applyRobotPose();
        const points = history(
          decodePointCloud(message),
          message.header?.frame_id,
          Date.now(),
          retention,
        );
        view.update(points);
        applyRoute();
        setInfo({
          time: Date.now(),
          count: points.length / 3,
          frame: message.header?.frame_id || "未知",
          error: "",
        });
      } catch (error) {
        setInfo((i) => ({ ...i, error: error.message }));
      }
    };
    subscription.subscribe(receive);
    return () => {
      subscription.unsubscribe(receive);
      observer.disconnect();
      view.dispose();
      renderer.current = null;
    };
  }, [ros, topic, retention]);
  useEffect(() => {
    applyRobotPose();
    renderer.current?.setView(view);
  }, [view]);
  const followStatus =
    !robot.current || now - robot.current.received > 1500
      ? "等待机器人定位 /odom"
      : !followPose(robot.current.message, cloudFrame.current)
      ? "机器人位姿与点云坐标系不匹配，暂停跟随"
      : "正在跟随 rear_axle_link";
  const status =
    connection !== "connected"
      ? "ROS 未连接"
      : !info.time
      ? "等待点云"
      : now - info.time > 5000
      ? "数据已过期"
      : "实时更新";
  return (
    <div className="onboard-cloud">
      <canvas
        ref={canvas}
        aria-label="三维激光雷达点云和机器人模型，左键旋转，中键拖动平移，滚轮缩放"
      />
      <div className="onboard-cloud-info" role="status">
        {info.error ||
          `${status} · ${info.count.toLocaleString()} 点 · 坐标系 ${
            info.frame
          } · ${
            view === "follow"
              ? followStatus
              : followStatus === "正在跟随 rear_axle_link"
              ? "机器人模型已定位"
              : followStatus
          }`}
        {routeStatus && ` · ${routeStatus}`}
      </div>
      {!info.time && (
        <div className="onboard-empty">
          {info.error || "等待机器人点云数据…"}
        </div>
      )}
      <div className="onboard-cloud-controls">
        {isScan && (
          <label>
            <span className="sr-only">点云保留时间</span>
            <select
              aria-label="点云保留时间"
              value={duration}
              onChange={(e) => setDuration(Number(e.target.value))}
            >
              <option value={0}>仅当前帧</option>
              <option value={3000}>保留 3 秒</option>
              <option value={5000}>保留 5 秒</option>
            </select>
          </label>
        )}
        <button
          onClick={() => renderer.current?.zoom(0.8)}
          aria-label="放大点云"
        >
          放大
        </button>
        <button
          onClick={() => renderer.current?.zoom(1.25)}
          aria-label="缩小点云"
        >
          缩小
        </button>
        <button onClick={() => renderer.current?.reset()}>视角复位</button>
      </div>
      <div className="onboard-cloud-legend">
        低 <span /> 高 · Z 高度彩虹色 · 橙色圈为机器人
      </div>
    </div>
  );
}
