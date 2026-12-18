import React from "react";
import { render, screen } from "@testing-library/react";
import { MemoryRouter } from "react-router-dom";
import { expect, test, vi } from "vitest";
import Routing from "./index";

vi.mock("../layouts/appLayout", async () => ({
  default: (await import("react-router-dom")).Outlet,
}));
vi.mock("./registry", () => ({
  PAGE_REGISTRY: [{ path: "/", component: () => <main>Dashboard</main> }],
}));

test("root route renders directly without waiting for a session", () => {
  render(<MemoryRouter><Routing /></MemoryRouter>);
  expect(screen.getByRole("main").textContent).toBe("Dashboard");
});
