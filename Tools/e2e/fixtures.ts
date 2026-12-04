import { expect, test as base } from "@playwright/test";
import type { Page } from "@playwright/test";

/** The existing suites use stable Chinese selectors, so they run in the Chinese locale. */
export type { Page };
export { expect };

export const test = base.extend<{ studioLocale: "en-US" | "zh-CN" }>({
  studioLocale: ["zh-CN", { option: true }],
  page: async ({ page, studioLocale }, use) => {
    await page.addInitScript((code: string) => {
      try {
        window.localStorage.setItem("cbl-studio.locale", code);
      } catch {
        // A local-file page may deny storage; the app still falls back to English.
      }
    }, studioLocale);
    await use(page);
  },
});
