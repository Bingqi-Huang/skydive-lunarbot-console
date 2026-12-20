import React from "react";

interface PanelProps {
  title?: React.ReactNode;
  extra?: React.ReactNode;
  children: React.ReactNode;
  className?: string;
  fill?: boolean;
  scroll?: boolean;
}

export const Panel: React.FC<PanelProps> = ({ title, extra, children, className = "", fill, scroll }) => (
  <section className={`panel ${fill ? "panel-fill" : ""} ${scroll ? "panel-scroll" : ""} ${className}`}>
    {(title || extra) && (
      <header className="panel-head">
        {title ? <h3>{title}</h3> : <span />}
        {extra ? <div className="panel-extra">{extra}</div> : null}
      </header>
    )}
    <div className="panel-body">{children}</div>
  </section>
);

export interface SegOption<T> {
  value: T;
  label: React.ReactNode;
}

interface SegmentedProps<T> {
  options: SegOption<T>[];
  value: T;
  onChange: (value: T) => void;
  className?: string;
}

export function Segmented<T extends string | number>({ options, value, onChange, className = "" }: SegmentedProps<T>) {
  return (
    <div className={`seg ${className}`} role="tablist">
      {options.map((opt) => (
        <button
          key={String(opt.value)}
          type="button"
          role="tab"
          aria-selected={opt.value === value}
          className={`seg-item ${opt.value === value ? "active" : ""}`}
          onClick={() => onChange(opt.value)}
        >
          {opt.label}
        </button>
      ))}
    </div>
  );
}

interface FieldProps {
  label: React.ReactNode;
  aside?: React.ReactNode;
  children: React.ReactNode;
  className?: string;
}

export const Field: React.FC<FieldProps> = ({ label, aside, children, className = "" }) => (
  <div className={`field ${className}`}>
    <div className="field-label">
      <span>{label}</span>
      {aside ? <span className="mono">{aside}</span> : null}
    </div>
    {children}
  </div>
);

interface KVProps {
  label: React.ReactNode;
  value: React.ReactNode;
  tone?: "warn" | "danger";
}

export const KV: React.FC<KVProps> = ({ label, value, tone }) => (
  <div className="kv">
    <span>{label}</span>
    <strong className={tone ? `tone-${tone}` : ""}>{value}</strong>
  </div>
);

export const fmtSigned = (v: number, digits = 0): string => `${v >= 0 ? "+" : ""}${v.toFixed(digits)}`;

export const fmtTime = (ms: number): string =>
  new Date(ms).toLocaleTimeString("zh-CN", { hour12: false, hour: "2-digit", minute: "2-digit", second: "2-digit" });
