import json
from dataclasses import dataclass, fields, replace
from pathlib import Path

PROFILE_FILE = Path(__file__).resolve().parent / "mission_config.json"


def default_pads(count, gcs=(-615.0, 0.0), rows=4, cols=6, spacing=6.0):
    if not 0 <= count <= rows * cols:
        raise ValueError(f"the pad grid holds {rows * cols} drones, {count} asked for")
    pads = []
    for row in range(rows):
        for col in range(cols):
            x = gcs[0] + (rows - 1 - row) * spacing - (rows - 1) * spacing / 2.0
            y = gcs[1] + (col - (cols - 1) / 2.0) * spacing
            pads.append((x, y))
    return pads[:count]


@dataclass(frozen=True)
class Settings:
    r_safe: float = 20.0
    r_comm: float = 50.0
    r_comm_gcs: float = 0.0
    t_max_s: float = 1200.0
    t_cap_s: float = 2700.0
    n_sites: int = 10
    gcs: tuple = (-615.0, 0.0)
    extent: tuple = (-500.0, 500.0, -500.0, 500.0)
    pads: tuple = ()

    alt: float = 20.0
    land_alt: float = 6.0
    speed: float = 10.0
    tip_speed: float = 9.0
    climb_ms: float = 2.5
    descend_ms: float = 1.5
    inset: float = 25.0
    swath: float = 42.0
    link_margin_m: float = 7.0
    leash_m: float = 0.0
    stay_sticky: bool = False
    ff_blend_m: float = 10.0
    fence_margin_m: float = 4.0
    fence_holds: bool = True
    apron_front_m: float = 15.0
    apron_back_m: float = 15.0
    apron_half_m: float = 21.0
    hold_fence_margin_m: float = 6.0
    holds_per_side: int = 2
    hold_lane_extra_m: float = 10.0
    fence_brake: float = 2.0
    corner_accel: float = 2.0
    corner_allow_m: float = 4.0
    corner_look_m: float = 44.0

    elastic_max: int = 16
    cover_spacing_m: float = 0.0
    sweep_start_n: int = 0
    lag_slow_m: float = 15.0
    lag_span_m: float = 30.0
    top_relief: bool = False
    top_relief_max: int = 2
    top_relief_lead_s: float = 60.0
    elastic_fit_s: float = 70.0
    elastic_want_s: float = 45.0
    battery_swap: bool = True
    swap_s: float = 120.0
    hard_stop_s: float = 35.0
    land_reserve_s: float = 75.0

    cap_margin_s: float = 150.0
    land_slot_s: float = 30.0
    land_settle_s: float = 12.0
    par_land: int = 1
    par_pad_gap_m: float = 15.0
    par_clear_m: float = 15.0
    hold_mem_s: float = 120.0
    leave_look_s: float = 12.0

    bitrate_bps: float = 250000.0
    beacon_s: float = 0.5
    cutoff_s: float = 3.5
    fail_notice_s: float = 3.0
    regroup_s: float = 20.0
    adapt_max: float = 3.0
    adapt_dwell_s: float = 10.0
    stale_floor_s: float = 9.0
    stale_base_s: float = 3.0
    stale_hop_s: float = 0.75
    plan_hop_s: float = 0.0
    guard_age_s: float = 8.0
    silent_guard_s: float = 22.0
    deaf_step_cap: float = 9.0

    shape: str = "arm"
    hub_m: float = 250.0
    wiper_gap_deg: float = 0.0
    gate_alt: float = 0.0
    recall_outer_first: bool = False
    sweep_after_recall: bool = False
    hold_free_final: bool = False
    lane_wait: bool = False
    par_follow_safe: bool = False
    land_sep_scale: bool = False
    land_sep_ref_m: float = 20.0
    land_slot_per_m: float = 1.25
    land_reserve_per_m: float = 12.0
    land_sep_applied: bool = False
    recall_sweep: bool = False
    recall_sweep_margin_s: float = 60.0
    tip_gcs_grace: bool = False
    tip_grace_s: float = 15.0
    turn_back_s: float = 0.0

    survivor_markers: tuple = (0, 5)
    survivor_hold_s: float = 60.0
    survivor_reach_m: float = 35.0

    explicit: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "n_sites", int(self.n_sites))
        object.__setattr__(self, "elastic_max", int(self.elastic_max))
        object.__setattr__(self, "par_land", int(self.par_land))
        if self.par_follow_safe and self.par_clear_m > 0.0 and self.par_pad_gap_m > 0.0:
            object.__setattr__(self, "par_clear_m", max(float(self.par_clear_m), float(self.r_safe) + 5.0))
            object.__setattr__(self, "par_pad_gap_m", max(float(self.par_pad_gap_m), float(self.r_safe) + 5.0))
        if self.land_sep_scale and not self.land_sep_applied and self.r_safe > self.land_sep_ref_m:
            extra = self.r_safe - self.land_sep_ref_m
            object.__setattr__(self, "land_slot_s", self.land_slot_s + self.land_slot_per_m * extra)
            object.__setattr__(self, "land_reserve_s", self.land_reserve_s + self.land_reserve_per_m * extra)
            object.__setattr__(self, "land_sep_applied", True)
        object.__setattr__(self, "holds_per_side", int(self.holds_per_side))
        object.__setattr__(self, "gcs", tuple(float(v) for v in self.gcs))
        object.__setattr__(self, "extent", tuple(float(v) for v in self.extent))
        object.__setattr__(self, "pads", tuple((float(p[0]), float(p[1])) for p in self.pads))
        object.__setattr__(self, "survivor_markers", tuple(int(v) for v in self.survivor_markers))
        object.__setattr__(self, "explicit", tuple(sorted(self.explicit)))
        self.validate()

    def validate(self):
        problems = []
        if not 1 <= self.n_sites <= 16:
            problems.append(f"n_sites must be 1 to 16 (the plan carries a 16-bit found mask), got {self.n_sites}")
        if len(self.gcs) != 2 or len(self.extent) != 4:
            problems.append("gcs must be (x, y) and extent must be (xmin, xmax, ymin, ymax)")
        elif not (self.extent[0] < self.extent[1] and self.extent[2] < self.extent[3]):
            problems.append(f"extent is empty: {self.extent}")
        elif self.gcs[0] >= self.extent[0]:
            problems.append(f"the ground station x {self.gcs[0]} must be west of the field edge {self.extent[0]}")
        if not self.pads:
            problems.append("no pads given")
        if len(self.pads) > 24:
            problems.append(f"at most 24 drones: a beacon carries news of 24 others, got {len(self.pads)}")
        positive = ("r_safe", "r_comm", "t_max_s", "t_cap_s", "alt", "land_alt", "speed", "tip_speed", "climb_ms", "descend_ms", "swath", "bitrate_bps",
                    "beacon_s", "cutoff_s", "fail_notice_s", "regroup_s", "land_slot_s", "stale_floor_s", "fence_brake", "corner_accel", "elastic_max",
                    "corner_allow_m", "corner_look_m", "par_pad_gap_m", "par_clear_m", "swap_s", "hold_mem_s", "adapt_max",
                    "apron_front_m", "apron_back_m", "apron_half_m", "holds_per_side")
        for name in positive:
            if not getattr(self, name) > 0:
                problems.append(f"{name} must be positive, got {getattr(self, name)}")
        if self.r_comm_gcs < 0.0:
            problems.append(f"r_comm_gcs cannot be negative (0 means the same as r_comm), got {self.r_comm_gcs}")
        if self.shape not in ("arm", "hub", "ell"):
            problems.append(f"shape must be arm, hub or ell, got {self.shape}")
        if self.gate_alt < 0.0 or self.hub_m < 0.0 or self.wiper_gap_deg < 0.0:
            problems.append("gate_alt, hub_m and wiper_gap_deg cannot be negative")
        if self.r_comm - self.link_margin_m <= abs(self.alt - self.gate_z):
            problems.append(f"r_comm {self.r_comm} minus the link margin cannot climb from the gate height {self.gate_z} to the cruise height {self.alt}")
        elif self.gcs_range - self.link_margin_m <= self.gate_z:
            problems.append(f"ground station range {self.gcs_range} minus the link margin cannot reach the gate height {self.gate_z} from the ground station")
        if self.tip_speed > self.speed:
            problems.append(f"tip_speed {self.tip_speed} is above speed {self.speed}")
        if self.par_land not in (1, 2):
            problems.append(f"par_land must be 1 (one landing at a time) or 2, got {self.par_land}")
        for name in ("leash_m", "recall_sweep_margin_s", "tip_grace_s", "stale_hop_s", "stale_base_s", "plan_hop_s", "inset", "link_margin_m", "ff_blend_m", "fence_margin_m", "cap_margin_s", "land_reserve_s", "hard_stop_s",
                     "land_settle_s", "leave_look_s", "adapt_dwell_s", "guard_age_s", "silent_guard_s", "deaf_step_cap", "survivor_reach_m", "elastic_fit_s", "elastic_want_s",
                     "hold_fence_margin_m", "cover_spacing_m", "hold_lane_extra_m", "lag_slow_m"):
            if getattr(self, name) < 0.0:
                problems.append(f"{name} cannot be negative, got {getattr(self, name)}")
        if self.lag_span_m <= 0.0:
            problems.append(f"lag_span_m must be positive, got {self.lag_span_m}")
        if self.sweep_start_n < 0:
            problems.append(f"sweep_start_n cannot be negative, got {self.sweep_start_n}")
        if problems:
            raise ValueError("bad mission settings: " + "; ".join(problems))

    @property
    def gate_z(self):
        return self.gate_alt if self.gate_alt > 0.0 else self.alt

    @property
    def gcs_range(self):
        return self.r_comm_gcs if self.r_comm_gcs > 0.0 else self.r_comm

    def changed(self, **over):
        return replace(self, **over, explicit=tuple(set(self.explicit) | set(over)))

    def retarget(self, r_comm, spec=None):
        values = profile_for(r_comm, spec)
        values.update({name: getattr(self, name) for name in self.explicit})
        values.update(r_comm=float(r_comm), pads=self.pads, explicit=self.explicit)
        return Settings(**values)


FIELD_NAMES = tuple(f.name for f in fields(Settings))
NOT_FOR_OPERATORS = {"explicit", "r_comm", "pads"}


def load_profiles(path=PROFILE_FILE):
    spec = json.loads(Path(path).read_text())
    known = set(FIELD_NAMES)
    for section in [spec["base"]] + [band["set"] for band in spec["r_comm_bands"]]:
        unknown = sorted((set(section) - known) | (set(section) & NOT_FOR_OPERATORS))
        if unknown:
            raise ValueError(f"unknown settings in {path}: {unknown}")
    return spec


def profile_for(r_comm, spec=None):
    spec = load_profiles() if spec is None else spec
    out = dict(spec["base"])
    for band in spec["r_comm_bands"]:
        if band["min_m"] < float(r_comm) <= band["max_m"]:
            out.update(band["set"])
            return out
    raise ValueError(f"no settings band covers R_COMM {r_comm}")


def default_vehicles(spec=None):
    spec = load_profiles() if spec is None else spec
    return int(spec["vehicles"])


def make_settings(r_comm, pads, over=None, spec=None, **mission):
    over = dict(over or {})
    values = profile_for(r_comm, spec)
    values.update(mission)
    values.update(over)
    given = set(mission) | set(over)
    unknown = sorted((given - set(FIELD_NAMES)) | (given & NOT_FOR_OPERATORS))
    if unknown:
        raise ValueError(f"unknown settings: {unknown}")
    values["r_comm"] = float(r_comm)
    values["pads"] = tuple(tuple(p) for p in pads)
    values["explicit"] = tuple(given)
    return Settings(**values)


def settings_from_params(params, pads, gcs, extent, over=None, spec=None):
    mission = {"r_safe": float(params.get("R_SAFE", 20)), "t_max_s": float(params.get("T_MAX_BATTERY", 20)) * 60.0, "gcs": tuple(gcs), "extent": tuple(extent)}
    if params.get("T_MAX_MISSION") is not None:
        mission["t_cap_s"] = float(params["T_MAX_MISSION"]) * 60.0
    if params.get("N_SITES") is not None:
        mission["n_sites"] = int(params["N_SITES"])
    drone_range, gcs_range = radio_ranges(params)
    if gcs_range != drone_range:
        mission["r_comm_gcs"] = gcs_range
    return make_settings(drone_range, pads, over=over, spec=spec, **mission)


def radio_ranges(params):
    if params.get("R_COMM_UAV") is not None:
        drone = float(params["R_COMM_UAV"])
        gcs = float(params["R_COMM_GCS"]) if params.get("R_COMM_GCS") is not None else float(params.get("R_COMM", drone))
    else:
        drone = float(params.get("R_COMM", 50))
        gcs = float(params["R_COMM_GCS"]) if params.get("R_COMM_GCS") is not None else drone
    return drone, gcs
