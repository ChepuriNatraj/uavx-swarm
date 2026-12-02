#!/usr/bin/env python3
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
MANIFEST = Path(os.environ.get("UAVSIM_MANIFEST", "/tmp/uavsim/rescue/manifest.json"))
PORT = int(os.environ.get("SWARM_RADIO_PORT", "47800"))


def reap(proc):
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=10)


def main():
    label = os.environ.get("FLEET_LABEL", "swarm")
    manifest = json.loads(MANIFEST.read_text())
    count = len(manifest["vehicles"])
    run_dir = HERE / "runs" / f"{label}_{time.strftime('%Y%m%dT%H%M%S')}"
    run_dir.mkdir(parents=True, exist_ok=True)
    import yaml
    params_path = Path(os.environ.get("SWARM_PARAMS", str(HERE.parent / "params.yaml"))).resolve()
    params = yaml.safe_load(params_path.read_text())
    sys.path.insert(0, str(HERE))
    from swarm.common.config import radio_ranges
    drone_range, gcs_range = radio_ranges(params)
    panel_script = HERE / "panel" / "panel_server.py"
    env = dict(os.environ, SWARM_RUN_DIR=str(run_dir), SWARM_R_COMM=str(drone_range), SWARM_R_COMM_GCS=str(gcs_range), SWARM_PARAMS=str(params_path), UAVSIM_MANIFEST=str(MANIFEST.resolve()), PYTHONPATH=str(HERE) + os.pathsep + os.environ.get("PYTHONPATH", ""), PYTHONUNBUFFERED="1", SWARM_EPOCH=str(time.time()))
    faults = {}
    for item in filter(None, os.environ.get("FLEET_FAULTS", "").split(",")):
        index, _, rest = item.partition(":")
        faults[int(index)] = rest
    role_faults = []
    for item in filter(None, os.environ.get("SWARM_ROLE_FAULTS", "").split(",")):
        t, who, kind = item.split(":")
        role_faults.append({"t": float(t), "who": who, "kind": kind, "done": False})
    wall0 = time.time()
    procs = {}
    procs["radio"] = subprocess.Popen([sys.executable, "-m", "swarm.environment.radio_node", str(run_dir / "radio")], env=env, cwd=str(HERE), stdout=open(run_dir / "radio.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(1.0)
    procs["gcs"] = subprocess.Popen([sys.executable, "-m", "swarm.gcs.gcs_node", str(run_dir / "gcs")], env=env, cwd=str(HERE), stdout=open(run_dir / "gcs.log", "w"), stderr=subprocess.STDOUT)
    agents = {}
    for i in range(count):
        aenv = dict(env, AGENT_INDEX=str(i), AGENT_FAULT=faults.get(i, ""))
        agents[i] = subprocess.Popen([sys.executable, "-m", "swarm.drone.agent"], env=aenv, cwd=str(HERE), stdout=open(run_dir / f"agent_{i + 1}.log", "w"), stderr=subprocess.STDOUT)
    if os.environ.get("SWARM_PANEL", "1") == "1" and panel_script.exists():
        panel_args = [sys.executable, str(panel_script), str(run_dir)]
        serve_at = os.environ.get("SWARM_PANEL_SERVE", "")
        if serve_at:
            host, _, port = serve_at.rpartition(":")
            panel_args += ["--mode", "both", "--host", host or "0.0.0.0", "--port", port]
        procs["panel"] = subprocess.Popen(panel_args, env=env, cwd=str(HERE), stdout=open(run_dir / "panel.log", "w"), stderr=subprocess.STDOUT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    wall_limit = float(os.environ.get("SWARM_WALL_LIMIT_S", "86400"))
    codes = {}
    fired = []
    why = None
    while True:
        time.sleep(1.0)
        for i, proc in agents.items():
            if i not in codes and proc.poll() is not None:
                codes[i] = proc.returncode
                print(f"agent {i + 1} exited with code {proc.returncode} after {(time.time() - wall0) / 60:.1f} min", flush=True)
        state = None
        try:
            state = json.loads((run_dir / "gcs" / "state.json").read_text())
        except Exception:
            pass
        if state:
            for f in role_faults:
                if f["done"] or state["t"] < f["t"]:
                    continue
                mem = state.get("members") or []
                target = None
                if f["who"] == "tip" and mem:
                    target = mem[-1]
                elif f["who"] == "root" and mem:
                    target = mem[0]
                elif f["who"] == "mid" and len(mem) >= 3:
                    target = mem[len(mem) // 2]
                elif f["who"].isdigit():
                    target = int(f["who"])
                if target is None:
                    continue
                f["done"] = True
                sock.sendto(b"C" + json.dumps({f["kind"]: target}).encode(), ("127.0.0.1", PORT))
                fired.append({"t": state["t"], "who": f["who"], "kind": f["kind"], "target": target})
                print(f"fault {f['kind']} sent to drone {target} ({f['who']}) at sim {state['t']:.0f} s", flush=True)
        if procs["gcs"].poll() is not None:
            print(f"gcs exited with code {procs['gcs'].returncode}", flush=True)
            if procs["gcs"].returncode != 0:
                why = f"gcs exited with code {procs['gcs'].returncode}"
            break
        if procs["radio"].poll() is not None:
            why = f"radio exited early with code {procs['radio'].returncode}"
            print(why, flush=True)
            break
        if time.time() - wall0 > wall_limit:
            why = "wall limit reached before the mission ended"
            print(why, flush=True)
            break
    (run_dir / "stop").write_text("stop")
    gcs_failed = procs["gcs"].poll() is not None and procs["gcs"].returncode != 0
    if gcs_failed:
        print("gcs failed: drones keep flying on their own and the run waits until each one has landed", flush=True)
    deadline = (wall0 + wall_limit) if gcs_failed else time.time() + 90
    while time.time() < deadline and any(p.poll() is None for p in agents.values()):
        time.sleep(1.0)
    for i, proc in agents.items():
        if proc.poll() is None:
            proc.terminate()
            reap(proc)
        codes.setdefault(i, proc.returncode)
    sock.sendto(b"C" + json.dumps({"stop": True}).encode(), ("127.0.0.1", PORT))
    time.sleep(1.0)
    for proc in procs.values():
        if proc.poll() is None:
            proc.terminate()
            reap(proc)
    status = 0 if why is None else (procs["gcs"].returncode if procs["gcs"].returncode and procs["gcs"].returncode > 0 else 1)
    result = {"label": label, "vehicles": count, "status": status, "failure": why, "gcs_exit_code": procs["gcs"].returncode, "radio_exit_code": procs["radio"].returncode, "faults": faults, "role_faults_fired": fired, "agent_exit_codes": codes, "wall_time_min": round((time.time() - wall0) / 60, 2), "env": {k: v for k, v in os.environ.items() if k.startswith("AGENT_") or k.startswith("FLEET_") or k.startswith("SWARM_")}}
    (run_dir / "fleet.json").write_text(json.dumps(result, indent=1))
    print(f"swarm finished: {run_dir}" + ("" if why is None else f" (failed: {why}, exit {status})"), flush=True)
    return status


if __name__ == "__main__":
    sys.exit(main())
