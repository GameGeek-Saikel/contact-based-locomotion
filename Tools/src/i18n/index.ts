/**
 * CLIFF-backed studio localization. English is the source language and the default target;
 * Chinese is the only other target. The choice persists per browser, not per archive.
 */
import { createI18n } from "@cliff-format/i18n";
import type { Params, TranslationScope } from "@cliff-format/i18n";
import { resources } from "./resources";

export type LocaleCode = "en-US" | "zh-CN";

/** Locale choices in display order. Labels are native names, never translated. */
export const LOCALES: readonly { code: LocaleCode; label: string }[] = [
  { code: "en-US", label: "English" },
  { code: "zh-CN", label: "中文" },
];

const DEFAULT_LOCALE: LocaleCode = "en-US";
const STORAGE_KEY = "cbl-studio.locale";

/** Every studio message shares one namespace and clan; the group prefix identifies the area. */
export const SCOPE: TranslationScope = { namespace: "cbl-studio", clan: "studio" };

export function isLocaleCode(value: string): value is LocaleCode {
  return LOCALES.some((locale) => locale.code === value);
}

function readStoredLocale(): LocaleCode {
  try {
    const stored = window.localStorage.getItem(STORAGE_KEY);
    if (stored !== null && isLocaleCode(stored)) return stored;
  } catch {
    // Storage can be unavailable in private mode; the default still applies.
  }
  return DEFAULT_LOCALE;
}

export const i18n = createI18n({
  locale: readStoredLocale(),
  fallbackLocale: DEFAULT_LOCALE,
  sourceLanguage: DEFAULT_LOCALE,
  resources,
  missing: "entryId",
  strictEntryIds: true,
});

const scope = i18n.scope(SCOPE);

/** Render one message in the active locale. Omit params for messages without placeholders. */
export function t(id: string, params?: Params): string {
  return params === undefined ? scope.t(id).render() : scope.t(id, params);
}

export function getLocale(): LocaleCode {
  const current = i18n.getLocale();
  return isLocaleCode(current) ? current : DEFAULT_LOCALE;
}

/** Switch the active locale, persist it, and keep the document language in sync. */
export function setLocale(code: LocaleCode): void {
  i18n.setLocale(code);
  try {
    window.localStorage.setItem(STORAGE_KEY, code);
  } catch {
    // A failed write only costs the preference on the next load.
  }
  syncDocumentLanguage();
}

/** Keep the document language and tab title in the active locale. */
function syncDocumentLanguage(): void {
  if (typeof document === "undefined") return;
  document.documentElement.lang = getLocale();
  document.title = t("app-title");
}

syncDocumentLanguage();
