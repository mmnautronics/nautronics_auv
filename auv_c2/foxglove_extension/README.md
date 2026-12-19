# Nautronics C2 – Foxglove / Lichtblick extension

Panels of the TEKNOFEST İnsansız Su Altı Sistemleri (İleri Kategori)
command & control software (Komuta Kontrol, K-K). They show only what the
`c2_bridge` node on the vehicle publishes on `/c2/*` and call its `/c2/*`
services through `foxglove_bridge`. See `../README.md` for the whole
system, the topic table and the requirement traceability.

| Panel (layout id)                 | Default title     | What it does |
|-----------------------------------|-------------------|--------------|
| `Nautronics C2.C2 Map`            | K-K Harita        | Map (offline grid / local tiles / venue image), distance ruler, waypoints by click or typed coordinates, Kare 1/2, start, finish, plan upload, trail, last trail point, detected object, surfacing marks, square-entry notifications |
| `Nautronics C2.C2 Mission Control`| K-K Görev Kontrol | Mission timer (elapsed / 10:00), Start (two-click confirm), Abort (one click), Reset, mission checklist |
| `Nautronics C2.C2 Detection`      | K-K Hedef Tespit  | Snapshot with bounding box, detection time and estimated coordinates, square |
| `Nautronics C2.C2 Event Log`      | K-K Olay Kaydı    | Time-stamped event log |
| `Nautronics C2.C2 Telemetry`      | K-K Telemetri     | Estimated position, altitude above seabed, heading, depth, speed |

The live camera is shown with the built-in Image panel on
`/c2/camera/compressed`.

## Build

Requires Node.js 20 or newer (CI uses 22).

```bash
npm ci
npm run typecheck
npm test            # geo / plan helpers
npm run package     # -> nautronics.nautronics-c2-0.1.0.foxe
```

Install: drag the `.foxe` file onto the Lichtblick or Foxglove window, or
run `npm run local-install` (copies the build to `~/.foxglove-studio/extensions`).

The panels use only the extension API that Foxglove and Lichtblick share
(`onRender`/`watch`/`subscribe`, `callService`, `saveState`,
`updatePanelSettingsEditor`). React and Leaflet are bundled into
`dist/extension.js`; their licences are in `THIRD_PARTY_NOTICES.md`.

## Offline map

No internet connection is needed. In the C2 Map panel settings:

- leave *Karo URL şablonu* empty: a 10 m metric grid is drawn around the
  start point (default);
- or point it at a tile server on the operator laptop, for example
  `http://localhost:8080/{z}/{x}/{y}.png` (tiles downloaded beforehand);
- or give a georeferenced image of the venue (*Saha görüntüsü URL* and its
  south-west / north-east corners).

## Licence

MPL-2.0 (same as Lichtblick). Bundled third-party code: see
`THIRD_PARTY_NOTICES.md`.
