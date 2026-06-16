# Scan to BIM

A Revit add-in that creates parametric **walls from a linked point cloud** with a single click — the "brain" is an in-process C# **density-based** detector (no external service, no AI runtime).

## How it works

Open the **Scan to BIM** ribbon tab → **Wall** to dock the panel. Pick a work level, wall type and the linked point cloud, set a rough **Expected width** (a search hint only), then **Detect Wall** and click once on a scanned wall:

1. **Direction** — rotate a normal through 0–180°; the angle whose perpendicular point-density forms the sharpest face is the wall direction (clutter can't tilt it).
2. **Faces** — the clicked face is the densest slice at the click; the opposite face is the **nearest dense density-peak across the gap** (scored by density × nearness — the typed width only loosely bounds the search, it never biases the result).
3. **Thickness** — measured between the two faces (each snapped to the mean position of its points).
4. **Length** — grows along the wall only over the contiguous occupied stretch, stopping at openings/clutter.
5. An orange **real Revit Wall** preview appears → **Accept** keeps it (Reject/re-detect deletes it).

A **Diagnose** button draws the click point and the sampled scan points so you can see exactly what the detector reads.

## Projects

| Project | Target | Role |
|---|---|---|
| `ScanToBIM.Core` | net8.0 | Detection algorithms (geometry, RANSAC seed, density detector) — no Revit dependency |
| `ScanToBIM.Core.Tests` | net8.0 (xUnit) | Unit tests for the detector |
| `ScanToBIM.Revit` | net8.0-windows | Revit 2026 add-in: ribbon, dockable panel, point-cloud query, wall creation |

## Build & install

Requires the **.NET 8 SDK** and **Autodesk Revit 2026** (the `ScanToBIM.Revit.csproj` references `RevitAPI.dll` / `RevitAPIUI.dll` from `C:\Program Files\Autodesk\Revit 2026`).

```sh
dotnet build ScanToBIM.slnx -c Debug
```

Close Revit before building (it locks the output DLLs). To load the add-in, copy `ScanToBIM.Revit/ScanToBIM.addin` to `%AppData%\Autodesk\Revit\Addins\2026\` (the manifest points at the built DLL).

```sh
dotnet test ScanToBIM.Core.Tests/ScanToBIM.Core.Tests.csproj
```
