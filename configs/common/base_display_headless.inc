# Headless CI / non-GUI profile (uses dummy display driver; no X11/OpenGL).

[DISPLAY]
DISPLAY = dummy
LATHE = 1
CYCLE_TIME = 0.050
MAX_FEED_OVERRIDE = 100.0
PROGRAM_PREFIX = ../../nc_files
