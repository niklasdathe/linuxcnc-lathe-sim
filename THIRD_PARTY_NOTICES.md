# Third-Party Notices

This repository (`linuxcnc-lathe-sim`) is proprietary, all rights reserved (see `LICENSE`).
The material below is not covered by that licence and keeps its own licence and notices.

## ModuLathe v2 Reference Kinematics
- Kinematic envelope parameters (`AXIS_X`, `AXIS_Z`, travel limits, spindle speed cap)
  for the `modulathe_v2` profile follow the open-hardware ModuLathe v2 specification by
  Maxim Kachurovskiy (MIT License), cleaned and formatted into LinuxCNC INI/HAL configs.
- The solids in `models/step/modulathe_v2/parts/` are converted from the ModuLathe
  FreeCAD assembly (github.com/kachurovskiy/modulathe at 12fb197).
  The 125 mm chuck in `models/step/modulathe_v2/chuck/` is IntuiCAM's own model. See
  `models/step/SOURCE.md`. ModuLathe licence:

```
MIT License

Copyright (c) 2024 Maxim Kachurovskiy

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## LinuxCNC Runtime Integration
- The configuration `.ini`, `.hal`, Vismach scene builders (`vismach/`), sample `.ngc`
  programs, and runner scripts are clean-room original configurations written against
  published LinuxCNC INI/HAL/Vismach Python interfaces. No LinuxCNC GPL source files are
  copied or redistributed in this repository; users run these configurations against their
  own local or container LinuxCNC installation.
- The Vismach scenes import LinuxCNC's `vismach.py` (GPL-2.0) at run time from that
  installation (CI fetches it at a pinned commit); it is never copied into this repository.

## solidcore
- `vismach/step_surfaces` is built with solidcore (github.com/tangency-labs/solidcore at 91bb553), Apache License 2.0,
  Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. No source of it is in this repository; a built
  program that is passed on needs solidcore's `LICENSE` and `NOTICE` beside it.
