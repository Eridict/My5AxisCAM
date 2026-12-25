# My5AxisCAM Changelog

Technical release history for **My5AxisCAM** (4/5-Axis CAM Addon for FreeCAD 26.3+).

---

## v2.6.3
- **Universal Machine Profiles (`kinematics.py`, `cam_common.py`, all ops & `sim_voxel.py`):** Replaced hardcoded `A/C` checks with a data-driven `MACHINE_PROFILES` engine supporting **7 machine configurations**: `5Axis_AC` (A/C Trunnion), `5Axis_BC` (B/C Trunnion), `5Axis_AC_HT` (A/C Head-Table), `5Axis_BC_HT` (B/C Head-Table), `5Axis_AB_Head` (A/B Swivel Head), `4Axis_A_X`, and `4Axis_B_Y`, with centralized rotary-word formatting, alignment rotations, and exact forward/inverse transforms.
- **RTCP / TCP Mode (`UseRTCP`):** Added optional **RTCP / TCP Mode (`G43.4` / `G49`)** across **5X Swarf**, **5X Surf**, and **3+2 Pos** (including `INDEX_OCL3D_*` and native 2.5D/3D wrapped ops via `transform_aligned_path_commands()`), emitting part-space `X/Y/Z` tool-tip coordinates, skipping non-TCP linearization, using safe along-spindle approach/retract clearances, and rotating part-space coordinates for RTCP Polar Patterns.
- **True Part-Space 3D Viewport Path Preview (`path_preview_overlay.py`, `InitGui.py`):** Added an automatic Coin3D part-space path overlay for operations using `UseRTCP`, Head-Table, Head-Head, or non-zero `PivotLength`—decoding `Path.Commands` through `kinematics.inverse_machine_pose()` and suppressing FreeCAD's mis-rotated C++ lines via node-level `SoDrawStyle(INVISIBLE)` / `SoPickStyle(UNPICKABLE)` overrides without altering `obj.Path` or breaking Tree View visibility.
- **Simulator Usability, Performance & Fixes (`sim_voxel.py`):**
  - Switched live stock chunks to indexed Coin3D quads (`SoIndexedFaceSet`, `CHUNK_SIZE = 24`) and moved the cutter preview to a Coin3D node instead of updating a `Part::Feature` document object every frame.
  - Added swept-segment carving for linear constant-axis moves, a coarse `16³` min/max SDF skip table to avoid re-evaluating cleared air and uniform chunks, faster `float32` / zero-BLAS meshing, and threaded stock reset and CAD SDF sampling.
  - Changed playback to single-shot timer ticks so high speeds (`50x`) don't starve the UI, and made **Run to End**, **Run Op**, **Jump Start**, and large timeline scrubs run in non-blocking slices with progress readout and a **Cancel** button so FreeCAD stays responsive.
  - Fixed false-positive gouges (`~0.08 mm`) on sharp edges and corners during **Inspect Gouge / Stock** by checking flagged CAD points directly against the carved cutter geometry and initial stock bounds, tightened CAD tessellation to `0.01 mm`, and cached inspection distances so changing tolerance recolors immediately.
  - Added a `0.10 mm (Micro)` grid option (`32M` node cap with `(actual: X.XX mm)` readout when auto-scaled, keeping `0.20 mm` default), tied frame step spacing to the actual grid resolution, hid the G-Code Machine Profile selector when simulating CAM Jobs, and fixed a memory leak where closing the simulator kept the SDF grid in RAM.

## v2.6.2
- **Bug Fixes & Optimizations:** Broad performance optimizations, cross-module code deduplication, and geometry/orientation bug fixes across Swarf, 5X Surf, 3+2 Pos, and 5X Sim.
- **Added Functionality:**
 - **5X Surf (`op_surface.py`):** Added **Camera View / Focal Point** (`Focus Distance`: parallel, aim inward through openings, or fan outward around bosses) with focal-point crosshair in Porcupine preview, plus contiguous strip chaining and aligned closed-loop seams in `StitchedPlaneSlice`.
 - **5X Swarf (`op_swarf.py`):** Added automatic feature-axis inference and open-air probing for horizontal/tilted side pockets, concave corner bowtie miter-trimming, safe flat-wall midpoint loop starts with obstacle/cavity-checked lead-in/out, tool-axis `AxialStepdown` layering, internal cavity auto-stock warnings, and `SwapUV`/`FlipRails` support on flat walls.
- **Removed Features:**
 - **5X Surf (`op_surface.py`):** Removed automatic shank-collision tilt avoidance (`AutoTiltAvoidance` / tilt nudging and look-ahead tilt ramping); shank checking is now read-only (Report View warnings + Red Porcupine needles) so tool axes are never silently twisted into tip/flute gouges.
 - **5X Swarf (`op_swarf.py`):** Removed ramped lead-ins in `AxialStepdown` in favor of clean tool-axis-offset layers clipped to wall height.

## v2.6.1
- **3+2 / 3+1 Direct Indexed `3D Surface (OCL)` (`op_positional.py`):** Added direct OpenCamLib Drop-Cutter surfacing (`INDEX_OCL3D_*`) with a non-modal 3-tab editor (`Cutting`, `Geometry`, `Machine & Safety`)—supporting **Flat**, **Ball**, and **Bullnose** cutters (`Auto` detection or manual override), **Z-stepdown roughing + finishing**, **Auto / X / Y / CrossXY** scan directions, **Face Footprint** vs **Bounding Box** boundaries with circular dilation/erosion offset, full `Job.Model` obstacle lifting & clone-frame alignment (`_resolve_ocl_targets_to_job_model()`), per-XY rotated stock top clipping for box/cylindrical/custom stock (`_compute_rotated_stock_top_grid()`), boss-clearing rapid heights (`zmax_stl + 3.0 mm`), unidirectional `ZigZag=False` stay-down gating, and **Polar Pattern**.
- **3+2 / 3+1 Camera-View Alignment — OCL-Only (`op_positional.py`):** Made `_PositionalAssistantDialog` non-modal and added **Alignment Source: Camera View (3D Surface OCL Only)** restricted strictly to `3D Surface (OCL)` (excluding native 2.5D / 3D Pocket ops and edge-only selections, with upfront OCL availability warning and OK-button gating), selection-based alignment defaulting (`_detect_selection_alignment_default()` defaults to `Camera View` for pure freeform face selections and `Auto` for planar/bore/edge selections), live **Capture Current View**, angle **Snap** (`Off / 1 / 2.5 / 5 / 15 deg`), fine **`dA / dB / dC`** offsets, **180 deg flip**, and a live cyan Coin3D spindle-axis arrow + workplane ring preview (`_CameraAxisPreviewOverlay`).
- **5X Surf `Camera View` Tilt Mode (`op_surface.py`):** Added **Camera View (Start Angle + Auto-Avoid)** tilt mode with live viewport capture (`CameraAxis`), slerp **Camera Blend (`0–100%`)** between `LeadTilt` and the captured camera angle (`compute_camera_blended_axis()`), a 78.5 deg cutting-hemisphere guard, camera-seeded IK (`compute_camera_ik_seed()`), and camera-aligned `OCLDropCutter` pre-indexing.

## v2.6
- **3+2 / 3+1 Live In-Place Visual Preview (`op_positional.py`):** Added temporary visual-only Coin3D `SoMatrixTransform` preview helpers (`_attach_visual_preview_transform()` / `_detach_visual_preview_transform()`) applying the exact pivot-aware inverse alignment matrix while FreeCAD's native 2.5D task panel is open—rendering toolpaths directly on angled part faces for both newly created 3+2 operations (`MultiPositionalQueue`) and re-edited nested `BASE_*` operations (`_BaseOpPreviewWatcher`) without modifying `Path` commands or object `Placement`.
- **README Scope & Post-Processing Notice (`README.md`):** Added an upfront notice clarifying target non-TCP setups and current post-processing test scope.

## v2.5.13
- **Swarf Trim-Aware Ruling Clipping (`op_swarf.py`):** `_extract_face_model()` now clips UV rulings against the exact trimmed B-Rep face via `face.isInside()` + binary search (`< 0.01 mm` accuracy) so walls trimmed by top/bottom fillets cut at the exact seam height and chain seamlessly around filleted bosses.
- **Swarf Cross-Segment Non-TCP Linearization & Seam Ruling Blend (`op_swarf.py`):** Subdivides non-TCP transitions across chained face seams whenever rotary angles change `> 0.1 deg` (and checks both XYZ and rotary delta before deduplicating seam start poses), paired with `_blend_chained_seam_rulings()` to smooth small (`<= 4 deg`) ruling-skew discontinuities strictly orthogonal to the wall normal (`v . n_out == 0`), eliminating seam C-axis rolls and corner gouging.
- **Swarf True Zero Lead-Out & Flank Alarm Tightening (`op_swarf.py`):** Respects `LeadExtension = 0.00 mm` by gating the end-of-lap radial pull-out on `lead_ext > 1e-4`; lowers Swarf obstacle tessellation deflection to `0.1 mm` and evaluates flank/body warnings inside a tighter inner cylinder (`tool_rad - 0.18 mm`) to eliminate false alarms on grazing tangent fillets.
- **Documentation Split:** Rewrote `README.md` as a concise, machinist-friendly introduction and moved detailed technical release history into `CHANGELOG.md`.

## v2.5.12
- **Cylindrical `Job.Stock` Auto-Detection (`cam_common.py`, `sim_voxel.py`, `op_surface.py`):** Added `get_stock_cylinder_info()` to detect round bar stock (`CreateCylinder` or `StockFromExisting` along any axis) via exact face topology and volume verification (`1.5%` tolerance); `SDFSurfaceNetStock` initializes an analytical cylinder SDF and `offset_and_clip_tool_axis_passes()` clips multi-pass 3D roughing stations to cylindrical blanks.
- **3D Surface Seam Smoothing, Look-Ahead Ramping & Invariance (`op_surface.py`):** Added wide-window Gaussian reference normals (`smooth_axis_reference_normals()`, `6-18 mm`) for tool-axis derivation while keeping ball centers on exact B-Rep/fillet normals; added bidirectional look-ahead tilt ramping (`ramp_axis_transitions()`, `2.5 deg/mm` around shank-avoided zones); added `a_min`/`a_max` and upward-hemisphere (`vz >= 0.05`) guards inside `resolve_shank_collision_tilt()` so vertical-wall avoidance never flips upside-down into the hub; fixed `enforce_top_down_pass_order()` so `Lead` and `Side Tilt` remain invariant to `Stepover` even/odd pass parity and fine `Point Spacing` edge slivers.
- **UI & Simulator Tightening (`op_surface.py`, `sim_voxel.py`):** Streamlined `Surface5XDialog` to always use millimeter `StepoverMM` spacing and moved `LockZigZagOrientation` and `TopDownOrder` to **Machine & Safety**; tightened built-in simulator `g0_tip_margin` to `0.15 mm` and removed the `Rapid Crash Tolerance` spinbox.

## v2.5.11
- **Tool-Axis Offset Multi-Pass 3D Roughing (`op_surface.py`):** Solves and shank-verifies final-surface passes once, then steps outward along each station's verified collision-free tool axis (`C_rough = C_fin + d * v_ax`, outer-to-inner down to `StockAllowance`) with identical rotary angles, `Job.Stock` air-cut clipping (`ClipRoughingToStock`), and paired `Roughing Stock` / `Stepdown` controls in the **Cutting** tab.

## v2.5.10
- **Topological Contact Auto-Detection, Per-Island Slicing & 45 deg Shank Avoidance (`op_surface.py`):** Uses exact shared B-Rep edges (`isSame`) on the same solid and B-Rep `section()` across separate bodies to auto-select `StitchedPlaneSlice` when faces touch/intersect; slices each connected island with its own `Auto` PCA frame; expands shank avoidance headroom to `45 deg` with un-leaded surface-normal fallback.
- **Compact Qt6 Operation Dialogs (`ui_helpers.py`):** Collapses hidden `QFormLayout` rows via `setRowVisible` and pairs related spinboxes side-by-side (`Stepover`/`Point Spacing`, `Stock`/`Lead-In`, `Lead`/`Side Tilt`, `Polar Copies`/`Span`, `A-Min`/`A-Max`).
- **Streamlined Single-Engine SDF Simulator (`sim_voxel.py`):** Removed legacy binary `VoxelStock` so chunked `SDFSurfaceNetStock` is the sole stock engine (with automatic `Mesh::Feature` fallback if `pivy.coin` is unavailable).

## v2.5.9
- **Top-Down Ordering & Soft Lead-In Ramps (`op_surface.py`):** Added `TopDownOrder` (`+Z -> -Z`, default on) across `DirectUVFlowline`, `StitchedPlaneSlice`, and `OCLDropCutter`, plus obstacle-checked tangential + axial lead-in ramps (`LeadInLength`, `1.50 mm` default) for non-stay-down entries.

## v2.5.8
- **Shared CAM Infrastructure & Multi-Body Obstacle Scope (`cam_common.py`):** Consolidated icon lookup, stock swing/tilted-Z calculations, outward-normal checks, feedrate lookup, and selection-aware multi-job resolution (`find_active_job`); expanded adjacent-face and shank checks to all solids in `Job.Model` with automatic CAM Model clone deduplication.
- **3+2 `PivotLength` Compensation & Locked Angle Safety (`op_positional.py`):** Applied exact `T(0,0,-p) * R * T(0,0,+p)` compensation to rotated `TempGeo`, depths, and swing clearance, and locked `AngleA/B/C` and `MachineMode` in `IndexOpEditDialog` behind an explicit manual-override toggle.
- **Post-Smooth Shank Re-Verification & Closed Waterlines (`op_surface.py`):** Re-verifies shank clearance after post-smoothing, clamps `FixedWorldTilt` cleanly at `+Z` crests, and enforces deterministic signed-area winding on closed `StitchedPlaneSlice` waterlines.
- **Canned Drilling & Incremental Scrubbing (`sim_voxel.py`):** Expanded `G73/G81/G82/G83` canned drilling cycles (including tilted 3+2 ops), added incremental forward timeline scrubbing without resetting the SDF grid, and auto-synced `PivotLength` from active Job ops.

## v2.5.7
- **Stitched Plane Slices & Porcupine Axis Preview (`op_surface.py`):** Added `StitchedPlaneSlice` (parallel B-Rep plane slicing with `Auto` PCA or `X`/`Y`/`Z` stepping, seam chaining, and `CreaseBreakAngle` splitting), true 3D arc-length millimeter `Stepover`/`SampleInterval` for `DirectUVFlowline`, and a live Coin3D Porcupine tool-axis overlay (Cyan/Orange/Red).

## v2.5.5
- **Polar Patterning & Per-Op Simulator Navigation (`kinematics.py`, `op_positional.py`, `op_surface.py`, `sim_voxel.py`):** Added `PolarPattern` (`PolarCount`, `PolarSpan`) around the active rotary axis (`C` in 5-axis, `A`/`B` in 4-axis) and added **Jump Start**, **Run Op**, and **Isolate** operation controls in `5X Sim`.

## v2.5.4
- **CAD Gouge & Stock-Left Inspection (`sim_voxel.py`):** Evaluates carved SDF against `Job.Model` via vectorized trilinear interpolation and flat-triangle subdivision, reporting Max Gouge, Max Stock Left, area-weighted percentages, and a live Red/Green/Blue Coin3D heatmap.

## v2.5.3
- **Expanded 2.5D Operations & Smart Geometry Detection (`op_positional.py`):** Added **Adaptive**, **Helix**, **Slot**, **Thread Milling**, **Deburr**, and **Engrave**, with blind-hole cylinder axis detection, SVD edge-loop plane fitting, opposing-wall slot standing, and a 180 deg axis flip toggle.

## v2.5.2
- **Adjacent-Face Root-Fillet Rolling (`op_surface.py`):** Rolls ball centers tangent to selected walls onto the exact ball-radius root fillet where faces meet a joined hub/floor while trimming cleanly in narrow `< 2R` channels.

## v2.4.2
- **Tilted Safe Approach, Continuity-Aware Shank Avoidance & End-of-Op Rotary Auto-Reset (`op_swarf.py`, `op_positional.py`, `op_surface.py`):** Dynamically raises `G0` approach Z above rotated `Job.Stock`, starts shank checks above the ball hemisphere (`max(1.25R, 2 mm)`), and optionally parks rotary axes at `0 deg` once at the end of an operation or multi-plane sequence.
