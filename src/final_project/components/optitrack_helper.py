import logging
import numpy as np

logger = logging.getLogger("OptiTrackHelper")


def create_optitrack_reader(optitrack):
    """Returns a function body_name -> (position [x, y, z], quaternion [qw, qx, qy, qz]),
    (None, None) if the body cannot be read."""

    def read_body(body_name):
        try:
            body = optitrack.bodies(body_name)['bodies']
        except Exception as e:
            logger.warning(f"Error reading body '{body_name}': {e}")
            return None, None
        pos, att = body['pos'], body['att']
        return (np.array([pos['x'], pos['y'], pos['z']]),
                np.array([att['qw'], att['qx'], att['qy'], att['qz']]))

    return read_body
