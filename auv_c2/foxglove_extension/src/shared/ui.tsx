import type { CSSProperties, ReactElement, ReactNode } from "react";

export const C = {
  bg: "#0f1a24",
  panel: "#142230",
  card: "#1a2b3b",
  border: "#2a3e52",
  text: "#e6edf3",
  dim: "#8aa0b4",
  accent: "#4fb3ff",
  green: "#2fbf71",
  red: "#e5484d",
  yellow: "#f5c542",
  orange: "#ff8c3a",
  cyan: "#38d9e8",
};

export const rootStyle: CSSProperties = {
  height: "100%",
  overflow: "auto",
  background: C.bg,
  color: C.text,
  fontFamily: "Inter, system-ui, -apple-system, Segoe UI, Roboto, sans-serif",
  fontSize: 13,
  boxSizing: "border-box",
};

export function Card(props: { title?: ReactNode; right?: ReactNode; children: ReactNode; style?: CSSProperties }): ReactElement {
  return (
    <div
      style={{
        background: C.card,
        border: `1px solid ${C.border}`,
        borderRadius: 6,
        padding: "8px 10px",
        margin: 6,
        ...props.style,
      }}
    >
      {(props.title != undefined || props.right != undefined) && (
        <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", marginBottom: 4 }}>
          <span style={{ color: C.dim, fontSize: 11, letterSpacing: 0.6, textTransform: "uppercase" }}>
            {props.title}
          </span>
          {props.right}
        </div>
      )}
      {props.children}
    </div>
  );
}

export function Badge(props: { color: string; children: ReactNode; solid?: boolean }): ReactElement {
  return (
    <span
      style={{
        display: "inline-block",
        padding: "1px 7px",
        borderRadius: 4,
        fontSize: 11,
        fontWeight: 700,
        letterSpacing: 0.5,
        color: props.solid === true ? "#0b1117" : props.color,
        background: props.solid === true ? props.color : "transparent",
        border: `1px solid ${props.color}`,
      }}
    >
      {props.children}
    </span>
  );
}

/** Red banner whenever the vehicle runs on simulated time (never hidden). */
export function SimBanner(props: { simulation: boolean | undefined }): ReactElement | null {
  if (props.simulation !== true) {
    return null;
  }
  return (
    <div
      style={{
        background: C.red,
        color: "white",
        fontWeight: 800,
        textAlign: "center",
        padding: "2px 4px",
        letterSpacing: 1,
        fontSize: 12,
      }}
    >
      SİMÜLASYON VERİSİ — YARIŞMA DEĞİL
    </div>
  );
}

export function NoData(props: { text: string }): ReactElement {
  return <div style={{ color: C.dim, padding: 12, fontStyle: "italic" }}>{props.text}</div>;
}

export const buttonStyle = (color: string, disabled = false): CSSProperties => ({
  width: "100%",
  padding: "9px 8px",
  margin: "4px 0",
  border: "none",
  borderRadius: 5,
  background: disabled ? "#33465a" : color,
  color: disabled ? "#7f93a6" : "white",
  fontWeight: 700,
  fontSize: 14,
  cursor: disabled ? "not-allowed" : "pointer",
});

export const smallButton: CSSProperties = {
  padding: "3px 8px",
  border: `1px solid ${C.border}`,
  borderRadius: 4,
  background: C.panel,
  color: C.text,
  cursor: "pointer",
  fontSize: 12,
};

export const inputStyle: CSSProperties = {
  background: "#0c151e",
  color: C.text,
  border: `1px solid ${C.border}`,
  borderRadius: 3,
  padding: "3px 5px",
  fontSize: 12,
  fontFamily: "ui-monospace, Menlo, Consolas, monospace",
  minWidth: 0,
};
