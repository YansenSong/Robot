import React from "react";
import { Routes, Route, Navigate } from "react-router-dom";

import AppLayout from "../layouts/appLayout";
import NotFoundPage from "./NotFoundPage";
import { PAGE_REGISTRY } from "./registry";

const Routing = () => (
  <Routes>
    <Route path="/" element={<AppLayout />}>
      {PAGE_REGISTRY.map(({ path, component: Component }) =>
        path === "/" ? (
          <Route key={path} index element={<Component />} />
        ) : (
          <Route key={path} path={path.slice(1)} element={<Component />} />
        ),
      )}
      <Route path="dashboard" element={<Navigate to="/" replace />} />
      <Route path="missions" element={<Navigate to="/route" replace />} />
      <Route path="inspection" element={<Navigate to={`/route${window.location.search}#inspection-records`} replace />} />
      <Route path="waypoint-actions" element={<Navigate to="/route#inspection-setup" replace />} />
      <Route path="*" element={<NotFoundPage />} />
    </Route>
  </Routes>
);
export default Routing;
