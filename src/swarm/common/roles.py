from .states import DEAD, DESCEND, DIVERT, EMERG, FINAL, HOLD, HOME, JOIN, LANDED, LEAVE, NAVLOST, PAD, TAKEOFF

ROOT = "root"
GATE = "gate relay"
SEARCHER = "searcher"
TIP = "tip"
GUARD = "survivor guard"
JOINER = "joiner"
LEAVER = "leaver"
SPARE = "spare"
RETURNING = "returning"
LANDED_ROLE = "landed"
EMERGENCY = "emergency"
LOST = "lost"

ARM_ROLES = (ROOT, GATE, SEARCHER, TIP, GUARD)

ROLE_INFO = {
    ROOT: {
        "job": "first arm slot next to the ground station; every report and plan passes through it",
        "watched_by": "ground station (Tower.check_members)",
        "on_loss": "removed from the arm, the next drone becomes root, a spare takes off and joins at the root",
    },
    GATE: {
        "job": "relay slot over the gap between the ground station and the forest edge",
        "watched_by": "its inner neighbour (formation.watch_outer_neighbour)",
        "on_loss": "removed from the arm, outer drones close the gap inward, a spare joins at the root",
    },
    SEARCHER: {
        "job": "inside slot of the arm: sweeps its camera strip and relays reports toward the root",
        "watched_by": "its inner neighbour (formation.watch_outer_neighbour)",
        "on_loss": "removed from the arm, the slots respread over the arm length, a spare joins at the root",
    },
    TIP: {
        "job": "last arm slot; sets the sweep edge and covers the far end of the arm",
        "watched_by": "its inner neighbour (formation.watch_outer_neighbour)",
        "on_loss": "removed from the arm, the next drone inward becomes tip, a spare joins at the root",
    },
    GUARD: {
        "job": "arm drone nearest a survivor marker; the arm pauses so it holds over the survivor",
        "watched_by": "ground station (sweep.update_survivor_pause)",
        "on_loss": "the nearest remaining slot takes over the hold; with none in reach the arm resumes sweeping",
    },
    JOINER: {
        "job": "spare cleared for take-off, flying out to join the arm at the root",
        "watched_by": "ground station (Tower.check_joiner)",
        "on_loss": "after 80 s without joining it is marked faulty and another spare is cleared",
    },
    LEAVER: {
        "job": "arm drone told to leave (battery or end of mission), climbing out to fly home",
        "watched_by": "ground station (Tower.check_leaving)",
        "on_loss": "removed from the arm if it does not confirm in 45 s; during recall the next leaver waits 20 s so the way home clears",
    },
    SPARE: {
        "job": "charged drone on its pad, ready to replace a lost or low-battery arm drone",
        "watched_by": "ground station (Tower.ready_pool)",
        "on_loss": "left out of the ready pool; the next spare is used",
    },
    RETURNING: {
        "job": "flying home, holding or landing in the landing queue",
        "watched_by": "ground station (landing queue)",
        "on_loss": "its hold point and landing slot are released for the next drone",
    },
    LANDED_ROLE: {
        "job": "on the ground after a flight",
        "watched_by": "nobody",
        "on_loss": "nothing to repair",
    },
    EMERGENCY: {
        "job": "failsafe in progress: emergency landing, divert to the emergency field or navigation loss",
        "watched_by": "its own failsafe (drone.failsafe, drone.recovery)",
        "on_loss": "already out of the arm; the arm has been repaired as for its old role",
    },
    LOST: {
        "job": "crashed, killed or presumed lost",
        "watched_by": "ground station",
        "on_loss": "kept out of every plan until it reports from its pad again",
    },
}


def arm_role(k, m, n_gates):
    if k == 0:
        return ROOT
    if k == m - 1:
        return TIP
    if k < n_gates:
        return GATE
    return SEARCHER


def base_role(label):
    return label.split(" + ")[0]


def role_of(i, state, members, n_gates, joiner=0, leaving=0, guard=None, dead=()):
    if i in dead or state == DEAD:
        return LOST
    if i == leaving or state == LEAVE:
        return LEAVER
    if i in members:
        base = arm_role(members.index(i), len(members), n_gates)
        return f"{base} + {GUARD}" if i == guard else base
    if i == joiner or state in (TAKEOFF, JOIN):
        return JOINER
    if state == PAD:
        return SPARE
    if state in (HOME, HOLD, DESCEND, FINAL):
        return RETURNING
    if state == LANDED:
        return LANDED_ROLE
    if state in (EMERG, DIVERT, NAVLOST):
        return EMERGENCY
    return LEAVER
