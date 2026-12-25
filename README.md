# My5AxisCAM v2.6.3 — Universal 4/5-Axis CAM Addon for FreeCAD

A portable 4-axis and 5-axis CAM addon and real-time SDF stock simulator for **FreeCAD 26.3+**. Supports both hobby/prosumer non-TCP / non-RTCP machines (such as **grblHAL / Flexi-HAL**) and RTCP/TCP-enabled controllers (such as **LinuxCNC**, **Fanuc**, **Masso**, and **Haas**) across **7 machine kinematic profiles**—with zero external `pip` packages required.

> **Important Notice (Scope & Testing Status):** This addon is shared as-is. **Post-processing has not been fully tested across all controllers or post-processors yet.** Always inspect your posted G-code, verify toolpaths in **5X Sim** (including loading the posted `.nc` file), and run an air-cut before machining real material.

> Only tested on linux with AppImage, should work the same on other platforms but I make no promises.

> Code in repo may change without notice every 5 seconds because that's why, you will only notice by UI changing or checking changelog or this readme version naming.


---

## Supported Machine Profiles & RTCP / TCP Mode

Select your **Machine Profile** and optional **Use RTCP / TCP Mode (`G43.4`)** inside each operation (and in **5X Sim** when simulating external `.nc` files):

| Profile | Configuration | Rotary Axes |
| :--- | :--- | :--- |
| **`5Axis_AC`** | 5-Axis A/C Trunnion (Table-Table) | `A` (X), `C` (Z) |
| **`5Axis_BC`** | 5-Axis B/C Trunnion (Table-Table — PocketNC, Haas UMC, etc.) | `B` (Y), `C` (Z) |
| **`5Axis_AC_HT`** | 5-Axis A/C Head-Table (A tilting spindle, C rotary table) | `A` (X), `C` (Z) |
| **`5Axis_BC_HT`** | 5-Axis B/C Head-Table (B tilting spindle, C rotary table) | `B` (Y), `C` (Z) |
| **`5Axis_AB_Head`** | 5-Axis A/B Swivel Head (Head-Head gantry/fork) | `A` (X), `B` (Y) |
| **`4Axis_A_X`** | 4-Axis Rotary Around X | `A` (X, continuous 360°) |
| **`4Axis_B_Y`** | 4-Axis Rotary Around Y | `B` (Y, continuous 360°) |

- **Non-TCP Mode (default):** Bakes exact inverse kinematics and `PivotLength` compensation directly into the generated G-code with recursive non-TCP move linearization.
- **RTCP / TCP Mode (`UseRTCP`):** Emits part-space `X Y Z` tool-tip coordinates with `G43.4` / `G49` and solved rotary angles, skips non-TCP midpoint subdivision, uses along-spindle approach/retract clearances, and transforms 3+2 indexed ops (including arcs & canned cycles) cleanly into TCP coordinates.
- **True Part-Space 3D Viewport Preview:** Automatically renders accurate part-space toolpaths in FreeCAD's 3D view for RTCP (`G43.4`), Head-Table, Head-Head, and non-zero `PivotLength` operations without modifying `obj.Path`.

---

## Installation

Extract the files into `My5AxisCAM` folder into your FreeCAD `Mod/` directory and restart FreeCAD:

- **Linux:** `~/.local/share/FreeCAD/Mod/My5AxisCAM/` *(or `~/.local/share/FreeCAD/<version>/Mod/My5AxisCAM/`)*
- **Windows:** Best guess: `%APPDATA%\FreeCAD\Mod\My5AxisCAM\`
- **macOS:** Best guess: `~/Library/Application Support/FreeCAD/Mod/My5AxisCAM/`


Once installed, a **My 5-Axis CAM** toolbar appears automatically inside FreeCAD's built-in **CAM** workbench (you can also switch to the standalone **My 5-Axis CAM** workbench).

---

## Quick Start (5 Steps)

1. **Create a FreeCAD CAM Job** with your part model, stock (rectangular box or cylindrical blank), and tool controllers.
2. **Place Part `0, 0, 0`** at your rotary pivot intersection (or enter your machine's **Pivot Length** inside each operation — or enable **Use RTCP / TCP Mode** on RTCP-capable controllers).
3. **Select one or more faces** (or edges for 3+2 Deburr/Engrave) on your part in the 3D view.
4. **Click a tool on the My 5-Axis CAM toolbar**, pick your **Machine Profile**, tweak settings in the floating editor, and click **Apply** to inspect the toolpath live while orbiting the viewport.
5. **Click `5X Sim`** to watch material removal in real time, check for rapid crashes, and run **Inspect Gouge / Stock** before cutting metal.

---

## Tools Included

| Button | Best For |
| :--- | :--- |
| **5X Picker** | Guided strategy picker if you aren't sure which 4/5-axis tool fits your selected faces. |
| **5X Swarf** | Side-wall (flank) milling of flat, tapered, and ruled curved walls with a flat endmill. |
| **3+2 Pos** | Tilting angled faces, holes, slots, or edges flat to run FreeCAD's standard 2.5D operations or direct OCL 3D surfacing. |
| **5X Surf (Exp)** | Point-milling compound-curved 3D surfaces, fillets, and twisted impeller blades with a ball-nose endmill. |
| **5X Sim** | Real-time 4/5-axis material removal simulator with rapid-crash detection and CAD gouge heatmap. |
<img width="1176" height="822" alt="Screenshot from 2026-12-19 09-42-22" src="https://github.com/user-attachments/assets/a47a7a4c-61bc-4a6e-a5cb-a3df96441a2a" />



### 5X Swarf — Side-Wall Milling
- Cuts flat, tapered, and smoothly curved walls (including horizontal and tilted side pockets) using the side of an endmill, automatically inferring the feature axis and open-air entry direction.
- Supports **Single Finish**, **Radial Peel** (with optional auto-detected outer stock for external walls, manual side stock, and automatic concave corner bowtie trimming), and **Axial Stepdown** (top-to-bottom tool-axis layers clipped to wall height).
- Automatically chains tangent walls (including filleted corners), enters closed loops at safe flat-wall midpoints with obstacle-checked lead-in/out, keeps flat walls as clean straight `G94` moves, lifts the cutter clear of joined floors/hubs, and warns if a selected face is too doubly-curved for flank milling.

### 3+2 Pos — Multi-Plane Indexed Milling & OCL 3D Surface
- Tilts angled faces flat for FreeCAD's native **Pocket**, **3D Pocket**, **Profile**, **MillFace**, **Adaptive**, **Helix**, **Slot**, **Drilling**, **Thread Milling**, **Deburr**, and **Engrave** operations, or runs direct **3D Surface (OCL)** drop-cutter roughing and finishing (**Flat**, **Ball**, or **Bullnose**) with per-XY rotated stock clipping and full `Job.Model` collision lifting.
- Aligns either **Auto** (grouping multiple selected faces, blind bores, slot walls, and edge loops by plane angle for 2.5D/3D ops) or from **Camera View** (**3D Surface (OCL)** only — auto-selected for freeform/curved faces; orbit the 3D viewport to aim the spindle, snap angles, fine-tune `dA/dB/dC`, and preview with a live cyan spindle-axis arrow).
- Supports all 7 machine profiles and **RTCP / TCP Mode**, carries cutting settings from Plane 1 to Planes 2..N, previews 2.5D toolpaths live on angled faces while editing, and supports **Polar Pattern** around the active rotary table axis.

### 5X Surf (Exp) — 3D Ball-Nose Surfacing
- Point-mills compound curves, sculpted crowns, and impeller blades with a **Ball-Nose** endmill using **Surface Flowlines**, **Stitched Plane Slices** (bridging multi-face seams, fillets, and aligned closed waterlines), or optional **OpenCamLib Drop-Cutter**.
- Offers **Lead & Side Tilt**, **Radial From Axis**, **Fixed World Tilt**, and **Camera View / Focal Point** with adjustable **Camera Blend (`0–100%`)** and **Focus Distance** (`0 mm` parallel, `+mm` aim inward through pocket/hole openings, `-mm` fan outward around bosses).
- Includes **Multi-Pass 3D Roughing** (stepping outward along each station's tool axis with box or cylindrical stock air-cut trimming), **Polar Pattern** (Non-TCP and RTCP), root-fillet protection, read-only `Job.Model` shank collision diagnostics (Report View warnings + Red needles), and a live **Porcupine Tool-Axis Preview** (with focal-point crosshair) right in the 3D view.

https://github.com/user-attachments/assets/7e7c99f8-2173-415f-9f49-ce767d85f1ee


### 5X Sim — Real-Time Stock Simulator
- Simulates both your active FreeCAD CAM Job and posted `.nc` / `.gcode` files across all 7 machine profiles and both Non-TCP and **RTCP (`G43.4` / `G49`)** toolpaths (including ball/flat endmills, canned drilling cycles, and rectangular or cylindrical stock).
- Runs on an optimized **indexed Coin3D Surface Nets** engine (`SoIndexedFaceSet` shared-vertex quads, pure Coin3D cutter visual, batched 25 Hz playback) with selectable grid resolutions from **`0.75 mm`** down to **`0.20 mm` (default)** and **`0.10 mm` (Micro)** (32M-node cap with live auto-scale indicator).
- Automatically uses each operation's **Machine Profile** and **Pivot Length** for CAM Jobs (showing the G-Code Machine Profile selector only when simulating external `.nc` files), lets you jump to the start of any operation, isolate a single operation against fresh stock, or scrub smoothly through the timeline while keeping the spindle locked vertical on screen.
- Includes **Inspect Gouge / Stock** to compare the carved stock directly against your CAD model with a live **Red (Gouge) / Green (On-Spec) / Blue (Stock Left)** heatmap and millimeter measurements.

<img width="1433" height="803" alt="Screenshot from 2026-12-19 09-09-41" src="https://github.com/user-attachments/assets/1e37b588-0139-42ca-9e7e-7684abc35d12" />
<img width="1078" height="793" alt="Screenshot from 2026-12-19 09-12-20" src="https://github.com/user-attachments/assets/57cdfa16-3dc3-4974-8ee0-d003e6b9006d" />


---

## Machine Setup & Pre-Cut Safety Checklist

- **Machine Profile & RTCP:** Select your matching **Machine Profile** inside each operation (unused rotary axis letters are automatically omitted from G-code). Enable **Use RTCP / TCP Mode** only if your CNC controller supports `G43.4` / `G49` TCPC.
- **Rotation Convention:** Right-hand rule (`RotX(+A)`, `RotY(+B)`, `RotZ(+C)`). Confirm your controller's positive rotary directions match before cutting.
- **Origin & Pivot Length:** In Non-TCP mode, reference Part `(0, 0, 0)` to your rotary pivot intersection, or enter your measured **Pivot Length** consistently across all operations.
- **Check Warnings & Simulate:** Confirm a **Ball-Nose** tool is assigned for **5X Surf (Exp)**, review any Report View warnings, run **5X Sim** (or simulate your posted `.nc` file), and always perform an air-cut first.

---

For the full version-by-version engineering history and technical details, see [CHANGELOG.md](CHANGELOG.md).


## License

Copyright (C) 2026 Eridict. Licensed under the [GNU Lesser General Public License v2.1 (LGPL-2.1)](LICENSE).
