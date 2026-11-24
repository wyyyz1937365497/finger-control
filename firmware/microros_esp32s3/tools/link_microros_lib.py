"""Link the precompiled micro-ROS static library into the firmware.

micro_ros_arduino ships its precompiled ESP32 archive at
``src/esp32/libmicroros.a``. PlatformIO's Arduino precompiled-library support
looks for ``src/<board build.mcu>`` (``src/esp32s3``) or ``src/<build.cpu>``
(``src/xtensa``), so neither directory matches and the archive is never added
to the link line. This pre-script adds the ``src/esp32`` directory to LIBPATH
and ``microros`` to LIBS.
"""
Import("env")

import os

libdeps = env.subst("$PROJECT_LIBDEPS_DIR")
lib_dir = os.path.join(libdeps, env.subst("$PIOENV"), "micro_ros_arduino", "src", "esp32")
if not os.path.isdir(lib_dir):
    # lib_deps storage set to "shallow" (no per-environment directory).
    lib_dir = os.path.join(libdeps, "micro_ros_arduino", "src", "esp32")

env.PrependUnique(LIBPATH=[lib_dir])
env.Append(LIBS=["microros"])
print("micro-ROS static library: %s" % lib_dir)
