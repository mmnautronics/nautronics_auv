// Hedef Tespit Gösterimi (spec 7.2.3) + Tespit Kaydı bonus: the frame at the
// moment of detection with the object boxed, detection time, estimated
// coordinates and the square it lies in.
import type { PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useEffect, useMemo, useState } from "react";
import { createRoot } from "react-dom/client";

import { formatLatLon } from "../shared/geo";
import { mmss, stampSec } from "../shared/format";
import { TOPIC } from "../shared/topics";
import type { MissionStatus, TargetDetection } from "../shared/types";
import { Badge, C, Card, NoData, rootStyle, SimBanner } from "../shared/ui";
import { msg, useLatestMessages } from "../shared/usePanel";

const METHOD_TEXT: Record<string, string> = {
  "range+bearing": "kamera mesafe + açı",
  "bbox+altitude": "alt kamera + irtifa",
  vehicle_position: "araç konumu",
};

function useImageUrl(det: TargetDetection | undefined): string | undefined {
  const data = det?.image.data;
  const format = det?.image.format ?? "jpeg";
  const url = useMemo(() => {
    if (!data || data.length === 0) {
      return undefined;
    }
    const type = format.includes("png") ? "image/png" : "image/jpeg";
    return URL.createObjectURL(new Blob([new Uint8Array(data)], { type }));
  }, [data, format]);
  useEffect(() => {
    return () => {
      if (url) {
        URL.revokeObjectURL(url);
      }
    };
  }, [url]);
  return url;
}

function DetectionPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const { latest } = useLatestMessages(context, [TOPIC.detection, TOPIC.status]);
  const raw = msg<TargetDetection>(latest, TOPIC.detection);
  const status = msg<MissionStatus>(latest, TOPIC.status);
  // An empty message (after a reset) means "no detection".
  const det = raw && raw.class_name !== "" ? raw : undefined;
  const url = useImageUrl(det);
  const [showBox, setShowBox] = useState(false);

  const when = det ? new Date(stampSec(det.header.stamp) * 1000) : undefined;
  const wallClock = when && status?.simulation !== true ? when.toLocaleTimeString("tr-TR") : undefined;

  return (
    <div style={rootStyle}>
      <SimBanner simulation={status?.simulation} />
      <div style={{ display: "flex", justifyContent: "space-between", padding: "6px 8px 0" }}>
        <span style={{ fontWeight: 700, letterSpacing: 0.6 }}>HEDEF TESPİT</span>
        {det ? <Badge color={C.red} solid>TESPİT EDİLDİ</Badge> : <Badge color={C.dim}>BEKLENİYOR</Badge>}
      </div>
      {det == undefined ? (
        <NoData text="Henüz tespit yok. Araç objeyi otomatik bulduğunda o anki kare burada gösterilir." />
      ) : (
        <>
          <div style={{ position: "relative", margin: 6, lineHeight: 0 }}>
            {url ? (
              <img src={url} style={{ width: "100%", border: `2px solid ${C.red}`, borderRadius: 4 }} />
            ) : (
              <NoData text="Tespit karesi gelmedi" />
            )}
            {showBox && url && det.image_width > 0 && (
              <svg
                viewBox={`0 0 ${det.image_width} ${det.image_height}`}
                style={{ position: "absolute", inset: 2, width: "calc(100% - 4px)", height: "calc(100% - 4px)" }}
              >
                <rect
                  x={det.bbox_x}
                  y={det.bbox_y}
                  width={det.bbox_width}
                  height={det.bbox_height}
                  fill="none"
                  stroke={C.yellow}
                  strokeWidth={Math.max(2, det.image_width / 300)}
                  strokeDasharray="8 4"
                />
              </svg>
            )}
          </div>
          <Card>
            <div style={{ fontSize: 15, fontWeight: 700 }}>
              TESPİT: {det.class_name.toUpperCase()} ({det.square !== "" ? det.square.toUpperCase() : "KARE DIŞI"})
            </div>
            <table style={{ width: "100%", fontSize: 12, marginTop: 4 }}>
              <tbody>
                <tr>
                  <td style={{ color: C.dim }}>Tespit anı</td>
                  <td>
                    <b>{mmss(det.mission_time_s)}</b> (görev süresi){wallClock ? ` · saat ${wallClock}` : ""}
                  </td>
                </tr>
                <tr>
                  <td style={{ color: C.dim }}>Tahmini konum</td>
                  <td style={{ fontFamily: "ui-monospace, monospace" }}>{formatLatLon(det.latitude, det.longitude)}</td>
                </tr>
                <tr>
                  <td style={{ color: C.dim }}>Alan</td>
                  <td style={{ color: det.square !== "" ? C.green : C.yellow, fontWeight: 700 }}>
                    {det.square !== "" ? det.square : "Kare dışında"}
                  </td>
                </tr>
                <tr>
                  <td style={{ color: C.dim }}>Güven</td>
                  <td>%{Math.round(det.confidence * 100)} · yöntem: görüntü işleme (otomatik)</td>
                </tr>
                <tr>
                  <td style={{ color: C.dim }}>Konum kestirimi</td>
                  <td>{METHOD_TEXT[det.location_method] ?? det.location_method}</td>
                </tr>
              </tbody>
            </table>
            <label style={{ color: C.dim, fontSize: 11, display: "block", marginTop: 4 }}>
              <input type="checkbox" checked={showBox} onChange={(e) => setShowBox(e.target.checked)} /> Çerçeveyi ayrıca
              vurgula (görüntüde zaten çizili)
            </label>
          </Card>
        </>
      )}
    </div>
  );
}

export function initDetectionPanel(context: PanelExtensionContext): () => void {
  context.setDefaultPanelTitle("K-K Hedef Tespit");
  const root = createRoot(context.panelElement);
  root.render(<DetectionPanel context={context} />);
  return () => {
    root.unmount();
  };
}
