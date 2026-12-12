# Tool-change park position (machine coordinates: X radius, Y, Z), GUI profiles only.
# Kept out of machine.inc so headless/CI runs (and IntuiCAM differential tests) do not
# gain an extra rapid to the park position on every M6; the IntuiCAM profiles carry none.
# Original configuration (proprietary, see LICENSE).

[EMCIO]
TOOL_CHANGE_POSITION = 50 0 10
