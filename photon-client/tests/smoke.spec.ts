import { expect, type Page } from "@playwright/test";
import { test } from "./fixtures.ts";

// Smoke tests: every main page loads against a fresh backend without uncaught errors, and shows
// its main content. Requires the backend on localhost:5800 (see playwright.config.ts).

const collectErrors = (page: Page): string[] => {
  const errors: string[] = [];
  page.on("pageerror", (err) => errors.push(err.message));
  return errors;
};

test("dashboard loads and asks for cameras", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/dashboard");
  await expect(page.getByText("Set up some cameras to get started!").first()).toBeVisible();
  expect(errors).toEqual([]);
});

test("camera settings page loads", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/cameras");
  await expect(page.getByText("Camera Settings", { exact: true }).first()).toBeVisible();
  expect(errors).toEqual([]);
});

test("settings page loads its cards", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/settings");
  await expect(page.getByRole("button", { name: /import settings/i }).first()).toBeVisible();
  expect(errors).toEqual([]);
});

test("camera matching page loads", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/cameraConfigs");
  await expect(page.locator("main")).toBeVisible();
  expect(errors).toEqual([]);
});

test("VIO page loads its cards and says VIO is off", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/vio");
  await expect(page.getByTestId("vio-state")).toHaveText("Off");
  await expect(page.getByText("Setup", { exact: true })).toBeVisible();
  await expect(page.getByText("Stereo Calibration", { exact: true })).toBeVisible();
  await expect(page.getByTestId("vio-record")).toBeDisabled();
  expect(errors).toEqual([]);
});

test("unknown route shows the not-found page", async ({ page }) => {
  const errors = collectErrors(page);
  await page.goto("/#/no-such-page");
  await expect(page.getByText("The page you are looking for isn't here")).toBeVisible();
  expect(errors).toEqual([]);
});

test("backend status endpoint answers", async ({ request }) => {
  const res = await request.get("http://localhost:5800/api/status");
  expect(res.status()).toBe(200);
  expect(await res.text()).toBe("not dead yet");
});
