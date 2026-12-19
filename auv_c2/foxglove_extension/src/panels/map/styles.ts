// Leaflet look for the C2 map (dark, like the example screen in spec 7.2.3).
export const MAP_CSS = `
.c2map .leaflet-container { background: #0d2a42; font-family: Inter, system-ui, sans-serif; }
.c2map .leaflet-tooltip.c2-label {
  background: rgba(10, 20, 30, 0.85); color: #e6edf3; border: 1px solid #2a3e52;
  border-radius: 4px; box-shadow: none; font-size: 11px; padding: 2px 6px; white-space: nowrap;
}
.c2map .leaflet-tooltip.c2-label::before { display: none; }
.c2map .leaflet-tooltip.c2-target { border-color: #ff8c3a; color: #ffd2b0; font-weight: 700; }
.c2map .leaflet-tooltip.c2-final { border-color: #e5484d; color: #ffb4b6; font-weight: 700; }
.c2map .leaflet-tooltip.c2-ruler { border-color: #f5c542; color: #f5c542; font-weight: 700; font-size: 13px; }
.c2map .leaflet-tooltip.c2-square { background: transparent; border: none; color: #9fe8f0; font-weight: 700; }
.c2map .leaflet-control-scale-line { background: rgba(10,20,30,0.7); color: #e6edf3; border-color: #e6edf3; }
.c2map .leaflet-control-attribution { background: rgba(10,20,30,0.6); color: #8aa0b4; }
.c2map .leaflet-control-attribution a { color: #8aa0b4; }
.c2map .leaflet-bar a { background: #1a2b3b; color: #e6edf3; border-bottom-color: #2a3e52; }
.c2map .c2-icon { background: transparent; border: none; }
.c2map.mode-crosshair .leaflet-container { cursor: crosshair; }
@keyframes c2pulse { 0% { opacity: 1; } 50% { opacity: 0.55; } 100% { opacity: 1; } }
`;

export function injectStyle(id: string, css: string): void {
  if (document.getElementById(id)) {
    return;
  }
  const el = document.createElement("style");
  el.id = id;
  el.textContent = css;
  document.head.appendChild(el);
}
