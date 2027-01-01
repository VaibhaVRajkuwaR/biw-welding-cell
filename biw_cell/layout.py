"""Single source of truth for the cell. Units: metres and radians."""
import math

# Robot base: (x, y, heading), tool length from flange to tool tip, colour
ROBOTS = {
    'handler': {'base': (0.0, -1.5, math.pi / 2), 'tool_length': 0.25, 'color': (1.0, 0.45, 0.0)},
    'welder': {'base': (0.0, 1.4, -math.pi / 2), 'tool_length': 0.40, 'color': (0.95, 0.75, 0.0)},
}

# Six joint angles: arm ready, tool pointing down
HOME = [0.0, -0.3, 0.3, 0.0, math.pi / 2, 0.0]

# Where the side body sits: (x, y, height of its underside)
INPUT_STAND = (-1.9, -1.5, 0.60)
FIXTURE = (0.0, 0.0, 0.70)
OUTPUT_STAND = (1.9, -1.5, 0.60)

PANEL_THICKNESS = 0.05
LIFT_Z = 1.45      # tool height while carrying
APPROACH = 0.15    # height above a weld spot before going down
WELD_TIME = 0.6    # seconds on each spot
SPEED = 0.6        # fraction of maximum robot speed

# Side body parts: ((x1, y1), (x2, y2), width), measured from the part centre
PANEL_PARTS = {
    'rocker': ((-0.90, -0.38), (0.90, -0.38), 0.14),
    'roof_rail': ((-0.66, 0.38), (0.64, 0.38), 0.12),
    'a_pillar': ((-0.82, -0.38), (-0.60, 0.38), 0.12),
    'b_pillar': ((0.00, -0.38), (0.00, 0.38), 0.14),
    'c_pillar': ((0.80, -0.38), (0.58, 0.38), 0.14),
}

# Weld spots (x, y) from the part centre, in welding order
WELD_SPOTS = [
    (-0.64, 0.38), (-0.56, 0.38), (-0.04, 0.38), (0.04, 0.38), (0.54, 0.38), (0.62, 0.38),
    (0.84, -0.38), (0.76, -0.38), (0.04, -0.38), (-0.04, -0.38), (-0.78, -0.38), (-0.86, -0.38),
]
