import type { ReactNode } from "react";
import { I18nProvider, useTranslation } from "@cliff-format/i18n/react";
import { SCOPE, i18n, t } from "./index";

/** Install the CLIFF runtime for every component that calls `useT`. */
export function StudioI18nProvider({ children }: { children: ReactNode }): React.JSX.Element {
  return <I18nProvider i18n={i18n}>{children}</I18nProvider>;
}

/** Subscribe the calling component to locale changes and return the shared translator. */
export function useT(): typeof t {
  useTranslation(SCOPE);
  return t;
}
