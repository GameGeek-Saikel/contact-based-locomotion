import { useEffect, useRef, useState } from "react";
import { LOCALES, getLocale, setLocale } from "../../i18n";
import { useT } from "../../i18n/react";
import "./LanguageMenu.css";

interface LanguageMenuProps {
  /** `menubar` pins the menu to the right edge; `card` sits in the start dialog header. */
  variant?: "menubar" | "card";
}

/** Compact locale switcher shared by the menu bar and the start dialog. */
export function LanguageMenu({ variant = "menubar" }: LanguageMenuProps): React.JSX.Element {
  const t = useT();
  const [open, setOpen] = useState(false);
  const [position, setPosition] = useState<{ top: number; right: number } | null>(null);
  const rootRef = useRef<HTMLDivElement | null>(null);
  const buttonRef = useRef<HTMLButtonElement | null>(null);
  const current = LOCALES.find((locale) => locale.code === getLocale()) ?? LOCALES[0];

  useEffect(() => {
    if (!open) return;
    const close = (): void => setOpen(false);
    const onPointerDown = (event: PointerEvent): void => {
      const target = event.target;
      if (!(target instanceof Node)) return;
      if (rootRef.current?.contains(target) === true) return;
      setOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent): void => {
      if (event.key !== "Escape") return;
      setOpen(false);
      buttonRef.current?.focus();
    };
    window.addEventListener("pointerdown", onPointerDown);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("resize", close);
    return () => {
      window.removeEventListener("pointerdown", onPointerDown);
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("resize", close);
    };
  }, [open]);

  const toggle = (): void => {
    if (open) {
      setOpen(false);
      return;
    }
    // The menu bar clips its children, so the menubar popup is fixed to the viewport and aligned
    // with the button. The start card can keep the popup under the button.
    const rect = buttonRef.current?.getBoundingClientRect();
    if (variant === "menubar" && rect !== undefined) {
      setPosition({ top: rect.bottom + 4, right: window.innerWidth - rect.right });
    }
    setOpen(true);
  };

  const choose = (code: (typeof LOCALES)[number]["code"]): void => {
    setLocale(code);
    setOpen(false);
    buttonRef.current?.focus();
  };

  return (
    <div ref={rootRef} className={"language-menu language-menu--" + variant}>
      <button
        ref={buttonRef}
        type="button"
        className="language-menu__button"
        aria-haspopup="menu"
        aria-expanded={open}
        aria-label={t("common-language")}
        onClick={toggle}
      >
        <span className="language-menu__current">{current.label}</span>
        <svg className="language-menu__chevron" viewBox="0 0 12 12" aria-hidden="true">
          <path d="M3 4.5 6 7.5 9 4.5" fill="none" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" strokeLinejoin="round" />
        </svg>
      </button>
      {open && (
        <div
          className="language-menu__popup"
          role="menu"
          aria-label={t("common-select-language")}
          style={variant === "menubar" && position !== null ? { position: "fixed", top: position.top, right: position.right } : undefined}
        >
          {LOCALES.map((locale) => (
            <button
              key={locale.code}
              type="button"
              role="menuitemradio"
              aria-checked={locale.code === current.code}
              className="language-menu__item"
              onClick={() => choose(locale.code)}
            >
              <span className="language-menu__check" aria-hidden="true">{locale.code === current.code ? "✓" : ""}</span>
              <span>{locale.label}</span>
            </button>
          ))}
        </div>
      )}
    </div>
  );
}
