# SPDX-License-Identifier: LGPL-2.1-or-later
# ***************************************************************************
# *   My5AxisCAM — Dedicated grblHAL 4/5-Axis Post Processor                *
# *   Targets: Non-TCP XYZAC (5-Axis) & 3+1 (A/X or B/Y) on grblHAL         *
# *   Compatible with FreeCAD 26.3+ Machine-Based Post Processor (MBPP)     *
# *   and Universal Gcode Sender (UGS) manual tool changes + manual Z zero  *
# ***************************************************************************

"""grblHAL XYZAC & 3+1 Machine-Based Post Processor for FreeCAD 26.3+.

Designed for My5AxisCAM v2.6.2 (Non-TCP 5Axis_AC, 4Axis_A_X, 4Axis_B_Y) running on
grblHAL controllers (RP2040 / Pi Pico, Flexi-HAL STM32F4, etc.) with UGS.

Key safeguards over FreeCAD's generic/grbl posts:
- Strict ISO G93 compliance: never strips F on consecutive G1 blocks in G93 mode
  (prevents grblHAL Error 22), formats G93 F to 3 decimals, and keeps G93 F immune
  to inch unit scaling.
- Automatic G94 safety resets before G0 rapids, canned drill cycles, M6 tool changes,
  and program end.
- Safe 5-axis manual tool-change sequence for UGS + manual Z touch-off:
  G94 -> M5 -> G53 G0 Z0 -> park active rotaries (A0 C0 / A0 / B0) -> M6 T#
  with G43 TLO disabled by default so manual Z zeroing is never shifted.
- Optional skip of M6 on the initial tool (Tool 1 already loaded and zeroed) while
  preserving M3 S# spindle start.
- Safe _expand_rotary_move() override so Pre/Post-Rotary blocks never interrupt
  continuous 5-axis G1 cuts.
- Optional A/B/C sign inversion and CAM Sanity checks (C-axis wrap, 4-decimal arc
  precision against grblHAL Error 33, and manual-Z G43 warning).
"""

from dataclasses import replace
from typing import Any

import FreeCAD
import Path

import Constants
import Path.Base.Util as PathUtil
from Path.Post.PostList import Postable
from Path.Post.Processor import PostProcessor, SCOPE_MACHINE, SCOPE_JOB

translate = FreeCAD.Qt.translate

DEBUG = False
if DEBUG:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())

Values = dict[str, Any]

POST_TYPE = "machine"

# Internal annotations used between expansion, optimization, and conversion stages
_ANNOT_G93_MOVE = "grblhal_g93_move"
_ANNOT_G93_FEED = "grblhal_g93_feed"
_DATA_SKIP_M6 = "grblhal_skip_m6"

_EXTRA_GRBLHAL_SUPPORTED = [
    "G17",
    "G20",
    "G21",
    "G53",
    "G73",
    "G80",
    "G81",
    "G82",
    "G83",
    "G90",
    "G91",
    "G93",
    "G94",
    "G98",
    "G99",
    "M0",
    "M2",
    "M3",
    "M4",
    "M5",
    "M6",
    "M7",
    "M8",
    "M9",
    "M30",
]


def _merge_unique_lines(base_text: str, extras: list[str]) -> str:
    seen = set()
    out = []
    for line in (base_text or "").splitlines():
        s = line.strip()
        if s and s not in seen:
            seen.add(s)
            out.append(s)
    for item in extras:
        s = item.strip()
        if s and s not in seen:
            seen.add(s)
            out.append(s)
    return "\n".join(out)


class GrblhalAc(PostProcessor):
    """Machine-based grblHAL post processor for Non-TCP XYZAC and 3+1 setups."""

    ROTATION_STRATEGIES = ("post_transform", "dwo")

    # ------------------------------------------------------------------
    # Property schema
    # ------------------------------------------------------------------

    @classmethod
    def get_common_property_schema(cls):
        """Override base common property defaults for grblHAL XYZAC / 3+1 + UGS."""
        common_props = super().get_common_property_schema()

        for prop in common_props:
            name = prop["name"]
            if name == "file_extension":
                prop["default"] = "nc"
            elif name == "preamble":
                # FreeCAD appends G21/G20 automatically right after PREAMBLE
                prop["default"] = "G17 G90 G94"
            elif name == "postamble":
                prop["default"] = "G94\nM5\nG53 G0 Z0\nM2"
            elif name == "pre_tool_change":
                # Active rotary axes are parked automatically after this block when enabled
                prop["default"] = "G94\nM5\nG53 G0 Z0"
            elif name == "post_tool_change":
                # Lift to machine top after manual Z touch-off in UGS before M3 spins up
                prop["default"] = "G53 G0 Z0"
            elif name == "output_tool_length_offset":
                # Off by default: manual Z touch-off after manual tool change must not apply G43
                prop["default"] = False
            elif name == "drill_cycles_to_translate":
                # grblHAL supports G73/G81/G82/G83 natively
                prop["default"] = ""
            elif name == "supports_tool_radius_compensation":
                prop["default"] = False
            elif name == "supported_commands":
                prop["default"] = _merge_unique_lines(
                    prop.get("default", ""), _EXTRA_GRBLHAL_SUPPORTED
                )

        return common_props

    @classmethod
    def get_property_schema(cls):
        """grblHAL 4/5-axis specific properties shown in Machine Editor & Post dialog."""
        return [
            {
                "name": "skip_first_tool_change",
                "scope": SCOPE_JOB,
                "type": "bool",
                "label": translate("CAM", "Skip M6 on First Tool"),
                "default": True,
                "help": translate(
                    "CAM",
                    "Skip the M6 pause and tool-change retract for the very first tool "
                    "(assuming Tool 1 is already loaded and Z-zeroed). Spindle M3 S# is still emitted.",
                ),
            },
            {
                "name": "park_rotaries_on_tool_change",
                "scope": SCOPE_MACHINE,
                "type": "bool",
                "label": translate("CAM", "Park Active Rotaries to 0 deg Before M6"),
                "default": True,
                "help": translate(
                    "CAM",
                    "Level active rotary axes (A0 C0 for XYZAC, or A0 / B0 for 3+1) at safe "
                    "machine Z before every M6 so the workpiece is flat for manual Z zeroing.",
                ),
            },
            {
                "name": "g93_feed_precision",
                "scope": SCOPE_MACHINE,
                "type": "int",
                "label": translate("CAM", "G93 Inverse-Time Feed Decimals"),
                "default": 3,
                "min": 1,
                "max": 5,
                "help": translate(
                    "CAM",
                    "Decimal places for F words in G93 mode (3 recommended so slow moves do not "
                    "round to F0 and trigger grblHAL Error 22).",
                ),
            },
            {
                "name": "invert_a",
                "scope": SCOPE_MACHINE,
                "type": "bool",
                "label": translate("CAM", "Invert A-Axis Sign"),
                "default": False,
                "help": translate(
                    "CAM",
                    "Negate A-axis angles if your A drive rotates opposite the right-hand rule.",
                ),
            },
            {
                "name": "invert_b",
                "scope": SCOPE_MACHINE,
                "type": "bool",
                "label": translate("CAM", "Invert B-Axis Sign"),
                "default": False,
                "help": translate(
                    "CAM",
                    "Negate B-axis angles if your B drive rotates opposite the right-hand rule.",
                ),
            },
            {
                "name": "invert_c",
                "scope": SCOPE_MACHINE,
                "type": "bool",
                "label": translate("CAM", "Invert C-Axis Sign"),
                "default": False,
                "help": translate(
                    "CAM",
                    "Negate C-axis angles if your C drive rotates opposite the right-hand rule.",
                ),
            },
            {
                "name": "max_c_wrap_deg",
                "scope": SCOPE_MACHINE,
                "type": "float",
                "label": translate("CAM", "C-Axis Windup Warning Limit (deg)"),
                "default": 720.0,
                "min": 0.0,
                "max": 36000.0,
                "decimals": 1,
                "help": translate(
                    "CAM",
                    "Emit a sanity warning if |C| exceeds this angle (0 disables the warning).",
                ),
            },
        ]

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------

    def __init__(
        self,
        job,
        tooltip=translate("CAM", "grblHAL XYZAC & 3+1 post processor (UGS friendly)"),
        tooltipargs=[],
        units="Metric",
    ) -> None:
        self._in_g93 = False
        self._active_rotary_axes: set[str] = set()
        super().__init__(job=job, tooltip=tooltip, tooltipargs=tooltipargs, units=units)
        Path.Log.debug("grblHAL AC post processor initialized.")

    def init_values(self, values: Values) -> None:
        super().init_values(values)
        values["MACHINE_NAME"] = "grblHAL XYZAC"
        values["POSTPROCESSOR_FILE_NAME"] = __name__

    def _merge_machine_config(self):
        super()._merge_machine_config()
        # grblHAL and UGS parse standard parenthesized comments cleanly
        self.values["COMMENT_SYMBOL"] = "("

    # ------------------------------------------------------------------
    # Stage 1/2: Command preprocessing, rotary safety & G93 protection
    # ------------------------------------------------------------------

    def _expand_postprocessor_commands(self, postables):
        """Prepare commands for grblHAL:
        1. Detect active rotary axes (A/C or A/B) used in this job.
        2. Apply optional A/B/C sign inversions.
        3. Skip M6 on the very first tool controller when skip_first_tool_change is enabled.
        4. Force G94 before G0 rapids, canned drill cycles, and M6 tool changes.
        5. Annotate every G1 block inside G93 so duplicate-F optimization never strips F.
        """
        skip_first_m6 = bool(self.values.get("SKIP_FIRST_TOOL_CHANGE", True))
        inv_map = {
            "A": -1.0 if self.values.get("INVERT_A", False) else 1.0,
            "B": -1.0 if self.values.get("INVERT_B", False) else 1.0,
            "C": -1.0 if self.values.get("INVERT_C", False) else 1.0,
        }
        drill_cmds = set(
            Constants.EXPANDABLE_DRILL_CYCLES
            + getattr(Constants, "GCODE_DRILL_EXTENDED", [])
        )
        g93_names = set(Constants.GCODE_FEED_INVERSE_TIME)
        g94_names = set(Constants.GCODE_FEED_UNITS_PER_MIN)
        rapid_names = set(Constants.GCODE_MOVE_RAPID)
        linear_names = set(Constants.GCODE_MOVE_STRAIGHT)
        tc_names = set(Constants.MCODE_TOOL_CHANGE)

        active_rotaries: set[str] = set()
        for _, sublist in postables:
            for item in sublist:
                if not item.path:
                    continue
                for cmd in item.path.Commands:
                    for ax in ("A", "B", "C"):
                        if ax in cmd.Parameters:
                            active_rotaries.add(ax)
        self._active_rotary_axes = active_rotaries

        for _, sublist in postables:
            first_tc_seen = False
            in_g93 = False
            last_g93_f = None

            for item in sublist:
                if not item.path:
                    continue

                is_first_tc = False
                if item.item_type == "tool_controller":
                    if not first_tc_seen:
                        first_tc_seen = True
                        if skip_first_m6:
                            is_first_tc = True
                            item.data[_DATA_SKIP_M6] = True

                new_cmds = []
                changed = False

                for cmd in item.path.Commands:
                    cname = cmd.Name
                    params = dict(cmd.Parameters)
                    annots = dict(cmd.Annotations)

                    # Optional rotary sign flip (avoid -0.0)
                    for ax, sign in inv_map.items():
                        if sign < 0.0 and ax in params:
                            v = -float(params[ax])
                            params[ax] = 0.0 if abs(v) < 1e-12 else v
                            changed = True

                    # Skip M6 on Tool 1 (keep M3 S# intact)
                    if is_first_tc and cname in tc_names:
                        t_num = params.get("T", item.data.get("tool_number", ""))
                        t_lbl = item.label or ""
                        new_cmds.append(
                            Path.Command(f"(Initial tool T{t_num} {t_lbl} - M6 skipped)")
                        )
                        changed = True
                        continue

                    if cname in g93_names:
                        in_g93 = True
                        new_cmds.append(Path.Command(cname, params, annots))
                        continue

                    if cname in g94_names:
                        in_g93 = False
                        new_cmds.append(Path.Command(cname, params, annots))
                        continue

                    # Force G94 before rapids, canned drill cycles, or tool changes
                    if in_g93 and (
                        cname in rapid_names or cname in drill_cmds or cname in tc_names
                    ):
                        new_cmds.append(Path.Command("G94"))
                        in_g93 = False
                        changed = True

                    if in_g93 and cname in linear_names:
                        if "F" in params:
                            last_g93_f = float(params["F"])
                        elif last_g93_f is not None:
                            params["F"] = last_g93_f
                        if "F" in params:
                            annots[_ANNOT_G93_MOVE] = True
                            annots[_ANNOT_G93_FEED] = float(params["F"])
                            changed = True
                        new_cmds.append(Path.Command(cname, params, annots))
                        continue

                    new_cmds.append(
                        Path.Command(cname, params, annots) if changed else cmd
                    )

                if changed:
                    item.path = Path.Path(new_cmds)

    def _expand_pre_item(self, postables):
        """Emit safe pre-tool-change retract + rotary leveling before manual M6 pauses."""

        def prepend(section_name, item, section_state):
            if item.item_type == "tool_controller":
                if item.data.get(_DATA_SKIP_M6):
                    return None, None

                if self._tool_change_format() == Constants.ToolChangeFormat.NO_TOOL_CHANGE:
                    tool_num = item.data.get("tool_number", "")
                    return (
                        -1,
                        [
                            self._make_postable(
                                "Post: tool-change",
                                Path.Command(f"(Tool change suppressed: M6 T{tool_num})"),
                            )
                        ],
                    )

                pre_items = []
                if lines := self.values.get("PRE_TOOL_CHANGE"):
                    pre_items.append(self._make_postable("Post: pre_tool_change", lines))

                if (
                    self.values.get("PARK_ROTARIES_ON_TOOL_CHANGE", True)
                    and self._active_rotary_axes
                ):
                    park_params = {ax: 0.0 for ax in sorted(self._active_rotary_axes)}
                    pre_items.append(
                        Postable(
                            item_type="rotation",
                            label="Park rotaries for tool change",
                            path=Path.Path([Path.Command("G0", park_params)]),
                            source=None,
                            data={"pose_change": True},
                        )
                    )

                if self.values.get("OUTPUT_COMMENTS", True):
                    tool_num = item.data.get("tool_number", "")
                    pre_items.append(
                        self._make_postable(
                            "Post: manual_tool_change_note",
                            Path.Command(
                                f"(Manual Tool Change: T{tool_num} {item.label} - swap tool and zero Z)"
                            ),
                        )
                    )

                return (-1, pre_items) if pre_items else (None, None)

            if item.item_type == "fixture" and (lines := self.values.get("PRE_FIXTURE_CHANGE")):
                return -1, [self._make_postable("Post: pre_fixture_change", lines)]

            if item.item_type == "operation" and (lines := self.values.get("PRE_OPERATION")):
                return -1, [self._make_postable("Post: pre_operation", lines)]

            return None, None

        return self._edit_postable_list(postables, prepend)

    def _expand_rotary_move(self, postables):
        """Only wrap standalone G0 rotary-index moves with PRE/POST_ROTARY_MOVE.

        FreeCAD's base _expand_rotary_move() wraps ANY command group containing A/B/C,
        which would inject retracts mid-cut inside continuous 5-axis Swarf/Surface G1 moves.
        """
        pre_blk = (self.values.get("PRE_ROTARY_MOVE") or "").strip()
        post_blk = (self.values.get("POST_ROTARY_MOVE") or "").strip()
        if not pre_blk and not post_blk:
            return

        rapid_names = set(Constants.GCODE_MOVE_RAPID)

        def is_standalone_rotary_index(cmd):
            if cmd.Name not in rapid_names:
                return False
            p = cmd.Parameters
            has_rot = any(ax in p for ax in ("A", "B", "C"))
            has_lin = any(ax in p for ax in ("X", "Y", "Z"))
            return has_rot and not has_lin

        def wrap_index(section_name, item, section_state):
            if item.data.get("pose_change") or not item.Path:
                return None, None
            if not any(is_standalone_rotary_index(c) for c in item.Path.Commands):
                return None, None

            new_items = []
            buf = []
            for cmd in item.Path.Commands:
                if is_standalone_rotary_index(cmd):
                    if buf:
                        new_items.append(self._make_postable("Post: non-rotary", buf))
                        buf = []
                    if pre_blk:
                        new_items.append(self._make_postable("Post: pre-rotary", pre_blk))
                    new_items.append(self._make_postable("Post: rotary", [cmd]))
                    if post_blk:
                        new_items.append(self._make_postable("Post: post-rotary", post_blk))
                else:
                    buf.append(cmd)
            if buf:
                new_items.append(self._make_postable("Post: non-rotary", buf))
            return 0, new_items

        self._edit_item_list(postables, wrap_index)

    def _optimize_duplicates_doubles(self, postables):
        """Run base duplicate optimization, then restore explicit F on every G93 G1 block."""
        super()._optimize_duplicates_doubles(postables)

        for _, sublist in postables:
            for item in sublist:
                if not item.path:
                    continue
                new_cmds = []
                changed = False
                for cmd in item.path.Commands:
                    if cmd.Annotations.get(_ANNOT_G93_MOVE):
                        params = dict(cmd.Parameters)
                        name = cmd.Name or "G1"
                        if "F" not in params and _ANNOT_G93_FEED in cmd.Annotations:
                            params["F"] = cmd.Annotations[_ANNOT_G93_FEED]
                            changed = True
                        if name != cmd.Name:
                            changed = True
                        new_cmds.append(Path.Command(name, params, cmd.Annotations))
                    else:
                        new_cmds.append(cmd)
                if changed:
                    item.path = Path.Path(new_cmds)

    # ------------------------------------------------------------------
    # Stage 3: Conversion & G93 Feedrate Formatting
    # ------------------------------------------------------------------

    def _convert_start_section(self, section_name, sublist):
        self._in_g93 = False

    def _convert_item_commands(self, item, gcode_lines) -> None:
        if item.item_type == "str":
            txt = (item.data.get("str") or "").upper()
            if "G94" in txt:
                self._in_g93 = False
            elif "G93" in txt:
                self._in_g93 = True
        super()._convert_item_commands(item, gcode_lines)

    def _convert_modal_command(self, command: Path.Command) -> str:
        if command.Name in Constants.GCODE_FEED_INVERSE_TIME:
            self._in_g93 = True
        elif command.Name in Constants.GCODE_FEED_UNITS_PER_MIN:
            self._in_g93 = False
        return super()._convert_modal_command(command)

    def _convert_tool_change(self, command: Path.Command) -> str:
        self._in_g93 = False
        return super()._convert_tool_change(command)

    def _convert_linear_move(self, command: Path.Command) -> str:
        prev_g93 = self._in_g93
        if command.Annotations.get(_ANNOT_G93_MOVE):
            self._in_g93 = True
        try:
            return super()._convert_linear_move(command)
        finally:
            self._in_g93 = prev_g93

    def format_parameter(self, param_name, value, command_name=None):
        """Format G93 inverse-time F in 1/min without inch scaling and with dedicated precision."""
        if param_name == "F" and self._in_g93:
            f_inv = float(value) * 60.0
            prec = max(1, int(self.values.get("G93_FEED_PRECISION", 3)))
            return f"{f_inv:.{prec}f}"
        return super().format_parameter(param_name, value, command_name)

    # ------------------------------------------------------------------
    # Sanity checks
    # ------------------------------------------------------------------

    def sanity_check_methods(self):
        return super().sanity_check_methods() + [
            self._sanity_arc_precision,
            self._sanity_c_axis_wrap,
            self._sanity_manual_z_tlo,
        ]

    def _sanity_arc_precision(self, job):
        """Warn if arc commands exist while axis precision is below 4 decimals (grblHAL Error 33)."""
        prec = int(self.values.get("AXIS_PRECISION", 3))
        if prec >= 4:
            return []
        arc_names = set(Constants.GCODE_MOVE_ARC)
        for op in self._operations_to_post():
            path = getattr(op, "Path", None)
            if path and any(cmd.Name in arc_names for cmd in path.Commands):
                return [
                    self._create_squawk(
                        "WARNING",
                        translate(
                            "CAM",
                            "Job contains G2/G3 arcs while Machine Axis Precision is {prec}. "
                            "Set Axis Precision to 4 in the Machine Editor to avoid grblHAL Error 33.",
                        ).format(prec=prec),
                    )
                ]
        return []

    def _sanity_c_axis_wrap(self, job):
        """Warn if C-axis rotation exceeds max_c_wrap_deg (cable-wrap protection)."""
        limit = float(self.values.get("MAX_C_WRAP_DEG", 720.0) or 0.0)
        if limit <= 0.0:
            return []
        max_abs_c = 0.0
        offending_op = ""
        for op in self._operations_to_post():
            path = getattr(op, "Path", None)
            if not path:
                continue
            for cmd in path.Commands:
                if "C" in cmd.Parameters:
                    ac = abs(float(cmd.Parameters["C"]))
                    if ac > max_abs_c:
                        max_abs_c = ac
                        offending_op = op.Label
        if max_abs_c > limit:
            return [
                self._create_squawk(
                    "WARNING",
                    translate(
                        "CAM",
                        "'{op}' winds the C-axis to {deg:.1f} deg (above {lim:.1f} deg limit). "
                        "Verify rotary cable clearance or slip-ring before running.",
                    ).format(op=offending_op, deg=max_abs_c, lim=limit),
                )
            ]
        return []

    def _sanity_manual_z_tlo(self, job):
        """Remind user if G43 TLO is turned on with M6 enabled."""
        if (
            self.values.get("OUTPUT_TOOL_LENGTH_OFFSET", False)
            and self._tool_change_format() != Constants.ToolChangeFormat.NO_TOOL_CHANGE
        ):
            return [
                self._create_squawk(
                    "NOTE",
                    translate(
                        "CAM",
                        "G43 Tool Length Offset is enabled after M6. Turn off 'TLO after tool-change' "
                        "in the Machine Editor if you manually re-zero Z after swapping tools in UGS.",
                    ),
                )
            ]
        return []

    @property
    def tooltip(self):
        return """
        grblHAL XYZAC & 3+1 Machine-Based Post Processor (UGS friendly).

        Designed for Non-TCP 5-Axis (A/C) and 3+1 (A or B) grblHAL machines
        (Pi Pico / Flexi-HAL). Enforces strict ISO G93 feedrates on every G1 block,
        parks active rotaries at machine Z0 before manual M6 tool changes, and
        disables G43 TLO by default for manual Z zeroing.
        """


# Required alias for PostProcessorFactory (postname.title() -> 'Grblhal_Ac')
Grblhal_Ac = GrblhalAc
