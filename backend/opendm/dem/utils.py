# This file comes from OpenDroneMap (https://github.com/OpenDroneMap/ODM),
# licensed under the GNU AGPL-3.0.

def get_dem_vars(args):
    return {
        'TILED': 'YES',
        'COMPRESS': 'DEFLATE',
        'BLOCKXSIZE': 512,
        'BLOCKYSIZE': 512,
        'BIGTIFF': 'IF_SAFER',
        'NUM_THREADS': args.max_concurrency,
    }
