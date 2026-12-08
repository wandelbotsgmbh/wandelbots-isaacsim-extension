"""The one place on the stage for what the extension keeps beside the scene: the
command routines and the pose gizmo template.

It sits at the stage root, next to /World, so the scene tree under the default prim
holds only the scene.
"""

from pxr import Sdf

NOVA_SCOPE_PATH = Sdf.Path("/WandelbotsNOVA")
