"""Evaluate Blender's display transform on an array of scene-linear colours.

Run inside Blender (which bundles PyOpenColorIO and its own OCIO config):

    Blender -b --python blender_view_transform.py -- in.npy out.npy [view] [look]

``in.npy`` holds scene-linear Rec.709 RGB (any shape ending in 3); ``out.npy``
receives the display-encoded sRGB values Blender would write to an 8-bit image
with the given view transform (default: AgX, look None) on an sRGB display.
"""
import os
import sys

import bpy
import numpy as np
import PyOpenColorIO as OCIO

argv = sys.argv[sys.argv.index("--") + 1 :]
src, dst = argv[0], argv[1]
view = argv[2] if len(argv) > 2 else "AgX"

config_path = os.path.join(bpy.utils.system_resource("DATAFILES"), "colormanagement", "config.ocio")
config = OCIO.Config.CreateFromFile(config_path)
transform = OCIO.DisplayViewTransform(src=OCIO.ROLE_SCENE_LINEAR, display="sRGB", view=view)
cpu = config.getProcessor(transform).getDefaultCPUProcessor()

rgb = np.load(src).astype(np.float32)
flat = np.ascontiguousarray(rgb.reshape(-1, 3))
cpu.applyRGB(flat)
np.save(dst, flat.reshape(rgb.shape))
print(f"OCIO config: {config_path}")
print(f"view transform '{view}' on display 'sRGB' applied to {flat.shape[0]} colours -> {dst}")
