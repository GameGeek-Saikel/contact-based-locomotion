# Studio localization

User-visible text lives in CLIFF 1.1 documents under `src/locales/`. `en-US` is the source language
and the default locale; `zh-CN` is the only other target. `@cliff-format/vite` validates every file
and generates `src/types/cliff.d.ts`; `src/i18n/resources.ts` imports the documents with `?raw` so
the analysis worker resolves them too, and `src/i18n/index.ts` builds the runtime.

## Resources

- One document per area and locale: `en-US/shell.cliff` and `zh-CN/shell.cliff`. Add a raw import
  for every new file in `src/i18n/resources.ts`.
- Every document uses `namespace: cbl-studio` and `clan: studio`.
- The English document carries `source` with `status: initial` and no `target`; the runtime renders
  the source. The Chinese document carries `source`, `target`, and `status: final`.
- Entry IDs are globally unique across the catalog. Prefix the ID with its area so the same word can
  appear in several groups: `menu-file-new`, `start-title`, `debug-tab-analysis`.
- Use `{name}` placeholders for runtime values. Keep sentence punctuation inside the message.
- Never translate identifiers, warning codes, log codes, profile keys, unit symbols, file names,
  CSS classes, or comments. Only human-readable text moves to CLIFF.

```cliff
[menu.file]
type: label

<menu-file-new>
source: "New"
target: "新建"
status: final
```

## Rendering

In a component, call the hook once and use the returned translator:

```tsx
import { useT } from "../../i18n/react";

export function Example(): React.JSX.Element {
  const t = useT();
  return <button>{t("menu-file-new")}</button>;
}
```

In a non-component module, import the shared translator:

```ts
import { t } from "../../i18n";

const message = t("warning-foot-penetration", { depth: "0.012", limit: "0.010" });
```

`useT` subscribes the component to locale changes. A module that renders text without calling the
hook must be called from a subscribed component so the output is re-rendered. A locale switch also
re-runs the current analysis and rebuilds the design-check report, so stored result text follows the
new language; historical log lines stay as written.

## Verification

- `npx vitest run src/tests/i18n.test.ts` checks the default, the switch, and `i18n.validate()`.
- Unit tests run with `en-US`; assert the English text. A test that needs Chinese calls
  `setLocale("zh-CN")` and restores `en-US` afterwards.
- `npm run typecheck` must pass. `npm run build` regenerates `src/types/cliff.d.ts`.
