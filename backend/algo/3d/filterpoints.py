# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM), file stages/odm_filterpoints.py,
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
# SPDX-License-Identifier: AGPL-3.0-or-later
import os

from opendm import log
from opendm import io
from opendm import system
from opendm import context
from opendm import point_cloud
from opendm import types
from opendm import gsd
from opendm.boundary import boundary_offset, compute_boundary_from_shots
from opendm.footprint_boundary import compute_footprint_buffer, write_info

class ODMFilterPoints(types.ODM_Stage):
    def process(self, args, outputs):
        tree = outputs['tree']
        reconstruction = outputs['reconstruction']

        if not os.path.exists(tree.odm_filterpoints): system.mkdir_p(tree.odm_filterpoints)

        inputPointCloud = ""
        
        # check if reconstruction was done before
        if not io.file_exists(tree.filtered_point_cloud) or self.rerun():
            if args.fast_orthophoto:
                inputPointCloud = os.path.join(tree.opensfm, 'reconstruction.ply')
            else:
                inputPointCloud = tree.openmvs_model

            # Check if we need to compute boundary
            if args.auto_boundary:
                if reconstruction.is_georeferenced():
                    if not 'boundary' in outputs:
                        boundary_distance = None

                        if args.auto_boundary_distance > 0:
                            boundary_distance = args.auto_boundary_distance
                        else:
                            avg_gsd = gsd.opensfm_reconstruction_average_gsd(tree.opensfm_reconstruction)
                            if avg_gsd is not None:
                                boundary_distance = avg_gsd * 100 # 100 is arbitrary
                            
                        if boundary_distance is not None:
                            outputs['boundary'] = compute_boundary_from_shots(tree.opensfm_reconstruction, boundary_distance, reconstruction.get_proj_offset())
                            if outputs['boundary'] is None:
                                log.ODM_WARNING("Cannot compute boundary from camera shots")
                        else:
                            log.ODM_WARNING("Cannot compute boundary (GSD cannot be estimated)")
                    else:
                        log.ODM_WARNING("--auto-boundary set but so is --boundary, will use --boundary")
                else:
                    log.ODM_WARNING("Not a georeferenced reconstruction, will ignore --auto-boundary")
                    
            filter_boundary = outputs.get('boundary')
            if filter_boundary is None and not args.fast_orthophoto and reconstruction.is_georeferenced():
                filter_boundary = self.footprint_boundary(args, tree, reconstruction)

            point_cloud.filter(inputPointCloud, tree.filtered_point_cloud, tree.filtered_point_cloud_stats,
                                standard_deviation=args.pc_filter, 
                                sample_radius=args.pc_sample,
                                boundary=boundary_offset(filter_boundary, reconstruction.get_proj_offset()),
                                max_concurrency=args.max_concurrency,
                                meank=args.pc_filter_meank,
                                coverage_loss_threshold=args.pc_filter_coverage_loss_threshold)
            
            # Quick check
            info = point_cloud.ply_info(tree.filtered_point_cloud)
            if info["vertex_count"] == 0:
                extra_msg = ''
                if 'boundary' in outputs:
                    extra_msg = '. Also, since you used a boundary setting, make sure that the boundary polygon you specified covers the reconstruction area correctly.'
                raise system.ExitException("Uh oh! We ended up with an empty point cloud. This means that the reconstruction did not succeed. Have you followed best practices for data acquisition?%s" % extra_msg)
            log.ODM_INFO(
                "Dense point cloud ready for DSM/DTM: %s points -> %s"
                % (info["vertex_count"], tree.filtered_point_cloud)
            )
        else:
            log.ODM_WARNING('Found a valid point cloud file in: %s' %
                            tree.filtered_point_cloud)
        
        if args.optimize_disk_space and inputPointCloud:
            if os.path.isfile(inputPointCloud):
                os.remove(inputPointCloud)

    def footprint_boundary(self, args, tree, reconstruction):
        info_path = os.path.join(tree.odm_filterpoints, 'footprint_boundary.json')
        try:
            factor = float(getattr(args, 'pc_footprint_crop', 1.0) or 0)
            buffer_m, info = compute_footprint_buffer(tree.opensfm_reconstruction, factor)
            boundary = None
            if buffer_m is not None:
                boundary = compute_boundary_from_shots(tree.opensfm_reconstruction, buffer_m, reconstruction.get_proj_offset())
                if boundary is None:
                    info['skipped'] = 'cannot build hull from camera shots'
            info['applied'] = boundary is not None
            write_info(info_path, info)
            if boundary is not None:
                log.ODM_INFO("Footprint boundary: camera area + %.1f m (half photo footprint, %.1f m above ground)"
                             % (info['buffer_m'], info['median_height_above_ground_m']))
            else:
                log.ODM_INFO("Footprint boundary not applied: %s" % info.get('skipped', 'unknown'))
            return boundary
        except Exception as e:
            log.ODM_WARNING("Footprint boundary failed, filtering without it: %s" % str(e))
            return None
