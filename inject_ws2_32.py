"""Windows-only adjustments for the native (SITL/unit test) build.

- Link ws2_32 for the SITL TCP socket.
- Compile with the assembler's big-object format (-Wa,-mbig-obj). A regular
  PE/COFF object stores each symbol's section number as a signed 16-bit value,
  so symbols in sections above 32767 are misread. ExtendedKalmanFilter.cpp's
  fixed-size Eigen code produces ~35,000 sections (more with --coverage), which
  showed up as "undefined reference to typeinfo/vtable for
  astra::ExtendedKalmanFilter" and Eigen internals, or as ld crashing.
  Linux/macOS assemblers do not accept this flag, hence Windows only.
"""

import platform

Import("env")


def _is_native_env(e):
    return str(e.get("PIOPLATFORM", "")).lower() == "native"


if platform.system() == "Windows" and _is_native_env(env):
    env.Append(LIBS=["ws2_32"])
    print("[Astra Native] Injected Windows native link lib: ws2_32")
    env.Append(CCFLAGS=["-Wa,-mbig-obj"])
    print("[Astra Native] Using big-object format (-Wa,-mbig-obj) for large translation units")
