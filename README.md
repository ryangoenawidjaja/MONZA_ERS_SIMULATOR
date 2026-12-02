# Monza ERS Engineer Challenge — Browser Edition

Standalone HTML/CSS/JavaScript conversion of `MonzaERS_v19.m` for educational use.

## Run locally

Open `index.html` in a modern desktop browser. No build tools, MATLAB, external images, or internet connection required.

## Publish to GitHub Pages

1. Create a **public** GitHub repository (e.g. `monza-ers-simulator`).
2. Upload **index.html**, **style.css**, and **script.js** into the repository root.
3. Open **Settings → Pages → Build and deployment**.
4. Choose **Deploy from a branch**, branch `main`, folder `/ (root)`, and **Save**.
5. Visit `https://YOUR-USERNAME.github.io/monza-ers-simulator/` once deployment finishes.

## Model scope

This is an illustrative physics simulator, not real F1 telemetry. It preserves the 360-point Monza schematic, corner speed envelope, six braking zones, 800 kg vehicle, 350 kW MGU-K, 4 MJ battery, 75% default recovery efficiency, 90% deployment efficiency, four deployment strategies, challenge targets, and the controlled 50/70/90% study from the MATLAB source. The F1 car is rendered with Canvas vector polygons; no PNG is needed.

The port is intended to reproduce MATLAB's numerical calculations, but small floating-point or interpolation differences may occur. Validate results against MATLAB v19 before presenting quantitative equivalence as established.

Optimized animation: canvas dimensions are only updated on resize, track rendering is capped at 30 FPS, and playback remains 14.4 seconds.
