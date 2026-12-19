// Extra webpack rules for create-foxglove-extension: Leaflet's stylesheet
// references a few PNGs (layer icons); inline them so the .foxe stays a
// single self-contained file that works offline.
module.exports = {
  webpack: (config: { module: { rules: unknown[] } }) => {
    config.module.rules.push({ test: /\.(png|svg|gif)$/i, type: "asset/inline" });
    return config;
  },
};
