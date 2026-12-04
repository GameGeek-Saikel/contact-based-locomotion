import { useId, useState } from "react";
import type { ReactNode } from "react";
import { useT } from "../../i18n/react";
import "./DataTable.css";

export interface DataTableColumn<Row> {
  key: string;
  label: string;
  unit?: string;
  /** Right-align and use tabular numbers. */
  numeric?: boolean;
  width?: string;
  render: (row: Row) => ReactNode;
}

export interface DataTableProps<Row> {
  label: string;
  columns: readonly DataTableColumn<Row>[];
  rows: readonly Row[];
  rowKey: (row: Row) => string;
  /** Optional expandable detail row, used for metric definitions and check details. */
  renderExpanded?: (row: Row) => ReactNode;
  /** Optional group heading, rendered as a full-width row before the group. */
  groupBy?: (row: Row) => string;
  emptyText?: string;
  dense?: boolean;
}

/** Dense table with sticky header, optional group rows, and expandable detail rows. */
export function DataTable<Row>({
  label,
  columns,
  rows,
  rowKey,
  renderExpanded,
  groupBy,
  emptyText,
  dense = true,
}: DataTableProps<Row>): React.JSX.Element {
  const t = useT();
  const tableId = useId();
  const [expanded, setExpanded] = useState<ReadonlySet<string>>(() => new Set());

  if (rows.length === 0) {
    return <p className="ctl-table-empty">{emptyText ?? t("ui-table-empty")}</p>;
  }

  const toggle = (key: string): void => {
    setExpanded((previous) => {
      const next = new Set(previous);
      if (next.has(key)) next.delete(key);
      else next.add(key);
      return next;
    });
  };

  const body: React.JSX.Element[] = [];
  let lastGroup: string | null = null;
  for (const row of rows) {
    const key = rowKey(row);
    if (groupBy !== undefined) {
      const group = groupBy(row);
      if (group !== lastGroup) {
        lastGroup = group;
        body.push(
          <tr key={tableId + "-group-" + group} className="ctl-table-group-row">
            <th scope="colgroup" colSpan={columns.length}>{group}</th>
          </tr>,
        );
      }
    }
    const open = expanded.has(key);
    const detailId = tableId + "-detail-" + key;
    body.push(
      <tr key={key} className="ctl-table-row" data-expanded={open}>
        {columns.map((column, index) => (
          <td
            key={column.key}
            className={"ctl-table-cell" + (column.numeric === true ? " ctl-table-cell--num" : "")}
            style={column.width === undefined ? undefined : { width: column.width }}
          >
            {index === 0 && renderExpanded !== undefined && (
              <button
                type="button"
                className="ctl-table-expander"
                aria-expanded={open}
                aria-controls={detailId}
                aria-label={t(open ? "ui-table-collapse-detail" : "ui-table-expand-detail", { key })}
                onClick={() => toggle(key)}
              >
                <svg viewBox="0 0 16 16" width="9" height="9" aria-hidden="true">
                  <path d="M6 3l5 5-5 5" fill="none" stroke="currentColor" strokeWidth="1.7" />
                </svg>
              </button>
            )}
            {column.render(row)}
          </td>
        ))}
      </tr>,
    );
    if (open && renderExpanded !== undefined) {
      body.push(
        <tr key={key + "-detail"} id={detailId} className="ctl-table-detail-row">
          <td className="ctl-table-cell" colSpan={columns.length}>{renderExpanded(row)}</td>
        </tr>,
      );
    }
  }

  return (
    <table className={"ctl-table" + (dense ? " ctl-table--dense" : "")} aria-label={label}>
      <thead>
        <tr>
          {columns.map((column) => (
            <th
              key={column.key}
              scope="col"
              className={column.numeric === true ? "ctl-table-cell--num" : undefined}
              style={column.width === undefined ? undefined : { width: column.width }}
            >
              {column.label}
              {column.unit !== undefined && column.unit.length > 0 && <span className="ctl-table-unit"> {column.unit}</span>}
            </th>
          ))}
        </tr>
      </thead>
      <tbody>{body}</tbody>
    </table>
  );
}
