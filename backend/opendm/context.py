# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0. Changed by the Parallax3D Team, IIT Roorkee, 2026.
import os
import sys
import multiprocessing

# Define some needed locations
current_path = os.path.abspath(os.path.dirname(__file__))
engine_root = os.path.dirname(current_path)  # backend/
repo_root = os.path.dirname(engine_root)    # repository root

# Back-compat alias: historically "root_path" meant the engine root
# (SuperBuild, settings.yaml, and Python package parents live here).
root_path = engine_root

superbuild_path = os.path.join(engine_root, 'SuperBuild')
superbuild_bin_path = os.path.join(superbuild_path, 'install', 'bin')

# Ensure backend/ is importable for `opendm` and `stages`
if engine_root not in sys.path:
    sys.path.insert(0, engine_root)

# add opencv,opensfm to python path
python_packages_paths = [os.path.join(superbuild_path, p) for p in [
    'install/lib/python3.12/dist-packages',
    'install/lib/python3.12/dist-packages',
    'install/lib/python3/dist-packages',
    'install/bin/opensfm',
]]
for p in python_packages_paths:
    sys.path.append(p)


# define opensfm path
opensfm_path = os.path.join(superbuild_bin_path, "opensfm")

poisson_recon_path = os.path.join(superbuild_bin_path, 'PoissonRecon')
dem2mesh_path = os.path.join(superbuild_bin_path, 'dem2mesh')
dem2points_path = os.path.join(superbuild_bin_path, 'dem2points')

# define mvstex path
mvstex_path = os.path.join(superbuild_bin_path, "texrecon")

# openmvs paths
omvs_densify_path = os.path.join(superbuild_bin_path, "DensifyPointCloud")
omvs_reconstructmesh_path = os.path.join(superbuild_bin_path, "ReconstructMesh")

fpcfilter_path = os.path.join(superbuild_bin_path, "FPCFilter")

odm_orthophoto_path = os.path.join(superbuild_bin_path, "odm_orthophoto")
settings_path = os.path.join(engine_root, 'settings.yaml')
version_file = os.path.join(repo_root, 'VERSION')

# Define supported image extensions
supported_extensions = {'.jpg','.jpeg','.png', '.tif', '.tiff', '.bmp', '.raw', '.dng', '.nef', '.jxl'}
supported_video_extensions = {'.mp4', '.mov', '.lrv', '.ts'}

# Define the number of cores
num_cores = multiprocessing.cpu_count()


# Print python paths if invoked as a script
if __name__ == "__main__":
    print("export PYTHONPATH=" + ":".join(python_packages_paths))
