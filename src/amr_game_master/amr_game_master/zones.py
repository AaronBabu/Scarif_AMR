"""Zone definitions for the AMR Game warehouse."""

ZONES = {
    'START':     (0.0,  0.0),
    'PICKUP_A':  (3.0,  3.0),
    'PICKUP_B':  (-3.0, 3.0),
    'DROPOFF_1': (3.0, -3.0),
    'DROPOFF_2': (-3.0, -3.0),
    'CHARGER':   (0.0, -3.0),
}

PICKUP_ZONES = ['PICKUP_A', 'PICKUP_B']
DROPOFF_ZONES = ['DROPOFF_1', 'DROPOFF_2']

ZONE_RADIUS = 0.5
