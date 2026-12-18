import React, {
  useCallback,
  useContext,
  useEffect,
  createContext,
  useState,
  useMemo,
} from "react";

import "./configs/normalize.css";
import "../shared/styles/fonts.css";
import "../shared/styles/global.css";
import "../shared/styles/icons.css";

import { AppConfig } from "../shared/constants";
import {
  loadRuntimeConfig,
  saveRuntimeConfig,
  resolveRosbridgeHost,
} from "../shared/constants/runtimeConfig";
import { createReconnectController } from "../shared/connection/reconnectDelay";

import withProviders from "./providers";
import Routes from "../pages";

export const RosContext = createContext(null);
export const RosStatusContext = createContext("disconnected");
export const ThemeContext = createContext({
  theme: "dark",
  toggleTheme: () => {},
});
export const RuntimeConfigContext = createContext({
  config: loadRuntimeConfig(),
  updateConfig: () => {},
});
export const RobotContext = createContext({
 robotMode: "unknown",
  robotId: "robot-001",
  manualDriveEnabled: false,
});

// Standard way for a panel/page to reach the shared ROS connection. One ROSLIB.Ros instance is created here
// and shared app-wide; panels never create their own.
export const useRos = () => useContext(RosContext);
export const useRosStatus = () => useContext(RosStatusContext);
// Browser-only controls and notification preferences are persisted locally —
// see shared/constants/runtimeConfig.js for the shape and defaults.
export const useRuntimeConfig = () => useContext(RuntimeConfigContext);

const App = () => {
  const [ros] = useState(new window.ROSLIB.Ros());
  const [status, setStatus] = useState("disconnected");
  const [robot, setRobot] = useState({
    robotMode: "unknown",
    robotId: "robot-001",
    manualDriveEnabled: false,
  });

  useEffect(() => {
    const controller = new AbortController();
    fetch("/api/robot/status", { cache: "no-store", signal: controller.signal })
      .then((response) => {
        if (!response.ok) throw new Error("Robot status unavailable");
        return response.json();
      })
      .then((status) => setRobot({
        robotMode: status.robot_mode || "unknown",
        robotId: status.robot_id || "robot-001",
        manualDriveEnabled: status.manual_drive_enabled === true,
      }))
      .catch((error) => {
        if (!controller.signal.aborted) console.error(error);
      });
    return () => controller.abort();
  }, []);

  const [runtimeConfig, setRuntimeConfig] = useState(() => loadRuntimeConfig());

  const updateRuntimeConfig = useCallback((partial) => {
    setRuntimeConfig((prev) => {
      const next = { ...prev, ...partial };
      saveRuntimeConfig(next);
      return next;
    });
  }, []);

  const runtimeConfigValue = useMemo(
    () => ({ config: runtimeConfig, updateConfig: updateRuntimeConfig }),
    [runtimeConfig, updateRuntimeConfig],
  );

  const [theme, setTheme] = useState(
    () => localStorage.getItem("theme") || "dark",
  );

  const toggleTheme = useCallback(() => {
    setTheme((t) => {
      const next = t === "light" ? "dark" : "light";
      localStorage.setItem("theme", next);
      return next;
    });
  }, []);

  useEffect(() => {
    document.documentElement.classList.toggle("dark", theme === "dark");
    document.documentElement.style.colorScheme = theme;
  }, [theme]);

  const themeValue = useMemo(
    () => ({ theme, toggleTheme }),
    [theme, toggleTheme],
  );

  // Depend only on the two connection-relevant fields (not the whole
  // runtimeConfig object) so unrelated settings changes — e.g. a speed
  // limit — don't tear down and reopen the rosbridge connection.
  const rosbridgePort = AppConfig.ROSBRIDGE_SERVER_PORT;

  const tryToConnect = useCallback(async () => {
    const host = resolveRosbridgeHost();
    try {
      ros.connect(window.location.protocol === "https:"
        ? "wss://" + window.location.host + "/rosbridge"
        : "ws://" + host + ":" + rosbridgePort);
    } catch (err) {
      console.log("Connecting error", err);
    }
  }, [ros, rosbridgePort]);

  useEffect(() => {
    const reconnect = createReconnectController({
      connect: tryToConnect,
      baseMs: AppConfig.RECONNECTION_TIME,
      maxMs: AppConfig.MAX_RECONNECTION_TIME,
    });

    const handleConnect = () => {
      reconnect.connected();
      setStatus("connected");
    };

    const handleClose = () => {
      setStatus("disconnected");
      reconnect.schedule();
    };

    const handleError = () => {
      setStatus("error");
      reconnect.schedule();
    };

    ros.on("connection", handleConnect);
    ros.on("close", handleClose);
    ros.on("error", handleError);

    tryToConnect();

    return () => {
      // Detach listeners before closing so this deliberate close (settings
      // changed, or the app is unmounting) doesn't trigger handleClose's
      // own reconnect-with-stale-settings scheduling.
      ros.off("connection", handleConnect);
      ros.off("close", handleClose);
      ros.off("error", handleError);
      reconnect.dispose();
      ros.close();
    };
  }, [ros, tryToConnect]);

  return (
    <RuntimeConfigContext.Provider value={runtimeConfigValue}>
      <ThemeContext.Provider value={themeValue}>
        <RobotContext.Provider value={robot}>
          <RosContext.Provider value={ros}>
            <RosStatusContext.Provider value={status}>
              <Routes />
            </RosStatusContext.Provider>
          </RosContext.Provider>
        </RobotContext.Provider>
      </ThemeContext.Provider>
    </RuntimeConfigContext.Provider>
  );
};

export default withProviders(App);
