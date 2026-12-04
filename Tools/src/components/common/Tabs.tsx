import { useRef } from "react";
import "./Tabs.css";

export interface TabItem<T extends string> {
  id: T;
  label: string;
  /** Tooltip text. */
  hint?: string;
}

export interface TabsProps<T extends string> {
  items: readonly TabItem<T>[];
  value: T;
  onChange: (id: T) => void;
  ariaLabel: string;
  /** Prefix for the tab ids. Panels use `${idPrefix}-tab-${id}` in aria-labelledby. */
  idPrefix: string;
  /** Let the tabs share the bar width equally instead of hugging their labels. */
  stretch?: boolean;
}

/** Roving-tabindex tab bar. Arrow keys move focus, Home and End jump to the ends. */
export function Tabs<T extends string>({ items, value, onChange, ariaLabel, idPrefix, stretch = false }: TabsProps<T>): React.JSX.Element {
  const refs = useRef<Array<HTMLButtonElement | null>>([]);

  const focusTab = (index: number): void => {
    const bounded = (index + items.length) % items.length;
    refs.current[bounded]?.focus();
    const item = items[bounded];
    if (item !== undefined) onChange(item.id);
  };

  return (
    <div className={"ctl-tabs" + (stretch ? " ctl-tabs--stretch" : "")} role="tablist" aria-label={ariaLabel}>
      {items.map((item, index) => {
        const active = item.id === value;
        return (
          <button
            key={item.id}
            ref={(element) => { refs.current[index] = element; }}
            type="button"
            role="tab"
            id={idPrefix + "-tab-" + item.id}
            aria-selected={active}
            aria-controls={idPrefix + "-panel-" + item.id}
            tabIndex={active ? 0 : -1}
            title={item.hint}
            className={"ctl-tab" + (active ? " ctl-tab--active" : "")}
            onClick={() => onChange(item.id)}
            onKeyDown={(event) => {
              if (event.key === "ArrowRight") { event.preventDefault(); focusTab(index + 1); }
              else if (event.key === "ArrowLeft") { event.preventDefault(); focusTab(index - 1); }
              else if (event.key === "Home") { event.preventDefault(); focusTab(0); }
              else if (event.key === "End") { event.preventDefault(); focusTab(items.length - 1); }
            }}
          >
            <span className="ctl-tab-label">{item.label}</span>
          </button>
        );
      })}
    </div>
  );
}