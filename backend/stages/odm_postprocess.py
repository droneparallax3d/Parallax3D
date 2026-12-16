# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
import os

from opendm import io
from opendm import log
from opendm import types
from opendm.utils import copy_paths, get_processing_results_paths
from opendm.ogctiles import build_3dtiles

class ODMPostProcess(types.ODM_Stage):
    def process(self, args, outputs):
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']

        log.ODM_INFO("Post Processing")

        # Build the viewer's copy of the textured model here rather than on
        # first open. The pipeline's own textured output is hundreds of
        # megabytes of 8192px textures, and resampling it takes half a minute;
        # doing that inside the first scene request froze the 3D Model screen
        # for exactly as long. The deliverable on disk is untouched.
        try:
            from mapping.products import textured_model as p3d_model

            textured_obj = None
            for candidate in (
                os.path.join(tree.odm_texturing, "odm_textured_model_geo.obj"),
                os.path.join(tree.odm_texturing, "odm_textured_model.obj"),
            ):
                if os.path.isfile(candidate):
                    textured_obj = candidate
                    break

            if textured_obj:
                out_glb = os.path.join(tree.root_path, "parallax3d_preview",
                                       "textured_model_preview.glb")
                fresh = (
                    os.path.isfile(out_glb)
                    and os.path.getmtime(out_glb) >= os.path.getmtime(textured_obj)
                )
                if not fresh:
                    info = p3d_model.make_textured_model_preview(textured_obj, out_glb)
                    log.ODM_INFO(
                        "Textured model preview: %s faces, %s textures at %spx, %.1f MB"
                        % (info["faces"], info["textures"], info["texture_size"],
                           info["file_size_bytes"] / 1048576.0)
                    )
            else:
                log.ODM_INFO("No textured model to prepare for the 3D viewer")
        except Exception as e:
            log.ODM_WARNING("Could not prepare the textured model preview: %s" % str(e))

        if getattr(args, '3d_tiles'):
            build_3dtiles(args, tree, reconstruction, self.rerun())

        if args.copy_to:
            try:
                copy_paths([os.path.join(args.project_path, p) for p in get_processing_results_paths()], args.copy_to, self.rerun())
            except Exception as e:
                log.ODM_WARNING("Cannot copy to %s: %s" % (args.copy_to, str(e)))

