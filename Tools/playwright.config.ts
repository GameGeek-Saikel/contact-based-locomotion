import { defineConfig } from "@playwright/test";

/**
 * End-to-end configuration. The system Edge install is used directly, so the test run needs
 * no browser download. The dev server is started by Playwright on a private port.
 */
export default defineConfig({
  testDir: "e2e",
  timeout: 120_000,
  expect: { timeout: 20_000 },
  fullyParallel: false,
  workers: 1,
  retries: 0,
  reporter: [["list"]],
  outputDir: "test-results",
  use: {
    viewport: { width: 1440, height: 900 },
    channel: "msedge",
    headless: true,
    actionTimeout: 20_000,
    trace: "retain-on-failure",
    screenshot: "only-on-failure",
  },
  webServer: {
    command: "npm run dev -- --port 5399 --strictPort",
    url: "http://127.0.0.1:5399",
    reuseExistingServer: true,
    timeout: 120_000,
  },
  projects: [
    {
      name: "dev-server",
      testIgnore: /standalone\.spec\.ts/,
      use: { baseURL: "http://127.0.0.1:5399" },
    },
    {
      name: "standalone",
      testMatch: /standalone\.spec\.ts/,
      use: { launchOptions: { args: ["--allow-file-access-from-files"] } },
    },
  ],
});
