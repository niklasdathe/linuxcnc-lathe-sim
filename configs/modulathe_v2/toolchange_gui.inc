# Tool-change park position (machine coordinates: X radius, Y, Z), GUI profiles only.
# Kept out of machine.inc so headless/CI runs (and IntuiCAM differential tests) do not
# gain an extra rapid to the park position on every M6; the IntuiCAM profiles carry none.
# Original configuration (proprietary, see LICENSE).

[EMCIO]
# X 65: above the Ø125 chuck body (radius 62.5) and inside the X soft limit 67 (#15).
TOOL_CHANGE_POSITION = 65 0 10
