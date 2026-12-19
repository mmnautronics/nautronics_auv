import L from "leaflet";

const icon = (html: string, size: number, anchor = size / 2): L.DivIcon =>
  L.divIcon({ html, className: "c2-icon", iconSize: [size, size], iconAnchor: [anchor, anchor] });

/** Vehicle: arrow rotated to the compass heading. */
export function vehicleIcon(headingDeg: number, stale: boolean): L.DivIcon {
  const rot = Number.isFinite(headingDeg) ? headingDeg : 0;
  const fill = stale ? "#7f93a6" : "#f5c542";
  return icon(
    `<svg width="30" height="30" viewBox="-15 -15 30 30" style="transform: rotate(${rot}deg)">
       <polygon points="0,-13 8,10 0,5 -8,10" fill="${fill}" stroke="#111" stroke-width="1.5"/>
     </svg>`,
    30,
  );
}

export function waypointIcon(index: number, draggable: boolean): L.DivIcon {
  return icon(
    `<div style="width:20px;height:20px;border-radius:10px;background:#4fb3ff;color:#0b1117;
       font:700 11px sans-serif;display:flex;align-items:center;justify-content:center;
       border:2px solid ${draggable ? "#fff" : "#0b1117"}">${index}</div>`,
    20,
  );
}

export function startIcon(): L.DivIcon {
  return icon(
    `<div style="width:16px;height:16px;border-radius:8px;background:#2fbf71;border:2px solid #fff;
       color:#0b1117;font:700 10px sans-serif;display:flex;align-items:center;justify-content:center">B</div>`,
    16,
  );
}

export function finishIcon(): L.DivIcon {
  return icon(
    `<svg width="20" height="20" viewBox="-10 -10 20 20">
       <path d="M-7,-7 L7,7 M7,-7 L-7,7" stroke="#e5484d" stroke-width="4" stroke-linecap="round"/>
     </svg>`,
    20,
  );
}

export function squareCenterIcon(): L.DivIcon {
  return icon(
    `<div style="width:10px;height:10px;border:2px solid #38d9e8;background:rgba(56,217,232,0.3)"></div>`,
    10,
  );
}

/** Last trail point after the finish: must look different from the rest (spec 7.3.1). */
export function finalPointIcon(): L.DivIcon {
  return icon(
    `<div style="width:14px;height:14px;background:#e5484d;border:2px solid #fff;transform:rotate(45deg)"></div>`,
    14,
  );
}

/** Estimated object position: a distinct pin (spec 7.2.3). */
export function targetIcon(): L.DivIcon {
  return L.divIcon({
    className: "c2-icon",
    html: `<svg width="28" height="38" viewBox="0 0 28 38">
      <path d="M14 1 C6 1 1 7 1 14 C1 24 14 37 14 37 C14 37 27 24 27 14 C27 7 22 1 14 1 Z"
        fill="#ff5a36" stroke="#fff" stroke-width="2"/>
      <circle cx="14" cy="14" r="5" fill="#fff"/></svg>`,
    iconSize: [28, 38],
    iconAnchor: [14, 37],
    tooltipAnchor: [14, -22],
  });
}

export function surfaceIcon(index: number): L.DivIcon {
  return icon(
    `<div style="width:16px;height:16px;border-radius:8px;background:#38d9e8;border:2px solid #0b1117;
       color:#0b1117;font:700 9px sans-serif;display:flex;align-items:center;justify-content:center">${index}</div>`,
    16,
  );
}

export function rulerIcon(): L.DivIcon {
  return icon(`<div style="width:10px;height:10px;border-radius:5px;background:#f5c542;border:2px solid #111"></div>`, 10);
}
