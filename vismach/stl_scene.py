"""Shared by the STL scenes: binary STL files as Vismach nodes. Original code (proprietary, see LICENSE)."""

import struct

from vismach import AsciiSTL


def load_stl(path):
    """Read a binary STL and hand it to Vismach's AsciiSTL (which only parses ASCII)."""
    with open(path, "rb") as f:
        data = f.read()
    (count,) = struct.unpack_from("<I", data, 80)
    lines = []
    for i in range(count):
        vals = struct.unpack_from("<12f", data, 84 + 50 * i)
        lines.append("facet normal %f %f %f" % vals[0:3])
        for k in range(3):
            lines.append("vertex %f %f %f" % vals[3 + 3 * k : 6 + 3 * k])
    return AsciiSTL(data="\n".join(lines))
