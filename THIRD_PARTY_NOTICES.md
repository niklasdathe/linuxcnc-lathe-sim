# Third-Party Notices

This repository (`linuxcnc-lathe-sim`) is dual-licensed under **MIT OR Apache-2.0**
by its authors.

## ModuLathe v2 Reference Kinematics
- Kinematic envelope parameters (`AXIS_X`, `AXIS_Z`, travel limits, spindle speed cap)
  for the `modulathe_v2` profile follow the open-hardware ModuLathe v2 specification by
  Maxim Kachurovskiy (MIT License), cleaned and formatted into LinuxCNC INI/HAL configs.
- The Vismach meshes in `vismach/models/modulathe_v2/` are exported from IntuiCAM's
  native ModuLathe v2 model (MIT OR Apache-2.0), whose geometry follows the same
  ModuLathe design (github.com/kachurovskiy/modulathe, MIT License,
  Copyright (c) Maxim Kachurovskiy). See `vismach/models/modulathe_v2/SOURCE.md`.

## LinuxCNC Runtime Integration
- The configuration `.ini`, `.hal`, Vismach scene builders (`vismach/`), sample `.ngc`
  programs, and runner scripts are clean-room original configurations written against
  published LinuxCNC INI/HAL/Vismach Python interfaces. No LinuxCNC GPL source files are
  copied or redistributed in this repository; users run these configurations against their
  own local or container LinuxCNC installation.
