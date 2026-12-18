import React, { useEffect, useRef, useState } from "react";
import { Link } from "react-router-dom";
import Map from "../components/Map";
import PointCloudView from "../features/onboard/PointCloudView";
import { useRosStatus } from "../app/App";
import "../features/onboard/onboard.css";

const TOPIC = "/liorf_localization/mapping/cloud_registered_raw";
const VIEWS = [
  ["top", "俯视"],
  ["free", "自由视角"],
  ["follow", "跟随机器人"],
];
export default function OnboardPage() {
  const root = useRef(null);
  const status = useRosStatus();
  const [view, setView] = useState("free");
  const [fullscreen, setFullscreen] = useState(false);
  const [error, setError] = useState("");
  useEffect(() => {
    const change = () =>
      setFullscreen(document.fullscreenElement === root.current);
    document.addEventListener("fullscreenchange", change);
    return () => document.removeEventListener("fullscreenchange", change);
  }, []);
  const toggleFullscreen = async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await root.current.requestFullscreen();
      setError("");
    } catch {
      setError("浏览器无法进入全屏，请使用浏览器全屏功能。");
    }
  };
  return (
    <div ref={root} className="onboard-screen">
      <header className="onboard-header">
        <div>
          <div className="onboard-eyebrow">ROBOT PILOT / ONBOARD</div>
          <h1>机器人现场视图</h1>
        </div>
        <div className="onboard-actions">
          <span
            role="status"
            className={status === "connected" ? "onboard-connected" : ""}
          >
            {status === "connected" ? "ROS 已连接" : "ROS 未连接"}
          </span>
          <button onClick={toggleFullscreen}>
            {fullscreen ? "退出全屏" : "全屏显示"}
          </button>
          <Link to="/">管理平台</Link>
        </div>
      </header>
      {error && <p role="alert">{error}</p>}
      <div className="onboard-panels">
        <section className="onboard-panel">
          <header>
            <div>
              <h2>二维导航地图</h2>
              <p>地图与机器人实时位置</p>
            </div>
            <span>2D</span>
          </header>
          <div className="onboard-map">
            <Map />
          </div>
          <footer>拖动平移 · 双指或滚轮缩放</footer>
        </section>
        <section className="onboard-panel">
          <header>
            <div>
              <h2>三维激光雷达</h2>
              <p>当前消息坐标系下的点云</p>
            </div>
            <label>
              <span className="sr-only">点云视角</span>
              <select value={view} onChange={(e) => setView(e.target.value)}>
                {VIEWS.map(([value, label]) => (
                  <option key={value} value={value}>
                    {label}
                  </option>
                ))}
              </select>
            </label>
          </header>
          <PointCloudView
            topic={TOPIC}
            view={view}
            onOrbit={() => setView("free")}
          />
          <footer>左键旋转 · 中键拖动平移 · 滚轮缩放</footer>
        </section>
      </div>
    </div>
  );
}
