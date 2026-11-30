GCS_ID = 0

PAD, TAKEOFF, JOIN, ARM, LEAVE, HOME, HOLD, FINAL, LANDED, DEAD, RESERVED_10, EMERG, DESCEND, RESERVED_13, DIVERT, RESERVED_15 = range(16)

STATE_NAMES = ["pad", "takeoff", "join", "arm", "leave", "home", "hold", "final", "landed", "dead", "scout", "emergency", "descend", "ferry", "divert", "watch"]

AIRBORNE = (TAKEOFF, JOIN, ARM, LEAVE, HOME, HOLD, FINAL, RESERVED_10, EMERG, DESCEND, RESERVED_13, DIVERT, RESERVED_15)
IN_FIELD = (JOIN, ARM, RESERVED_10, RESERVED_13, RESERVED_15)
ON_GROUND = (PAD, LANDED)


def state_name(state):
    return STATE_NAMES[state] if 0 <= state < len(STATE_NAMES) else str(state)
