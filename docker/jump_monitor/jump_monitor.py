"""Supervisor used only by the replication demo (docker/run_demo.py).

It is appended to a temporary copy of worlds/Cury.wbt. It logs the height of the
Cury robot base (translation z) at every basic time step into the CSV file given by
the JUMP_MONITOR_CSV environment variable and quits Webots once the simulated time
reaches JUMP_MONITOR_STOP seconds (default 10.5 s, after my_controller has saved
record.npy at t = 10 s).
"""
import csv
import os

from controller import Supervisor

sup = Supervisor()
timestep = int(sup.getBasicTimeStep())
stop_time = float(os.environ.get("JUMP_MONITOR_STOP", "10.5"))
csv_path = os.environ["JUMP_MONITOR_CSV"]

cury = None
children = sup.getRoot().getField("children")
for i in range(children.getCount()):
    node = children.getMFNode(i)
    name_field = node.getField("name")
    if name_field is not None and name_field.getSFString() == "Cury":
        cury = node
        break
if cury is None:
    raise RuntimeError("Robot 'Cury' not found in the world")

with open(csv_path, "w", newline="", encoding="utf-8") as handle:
    writer = csv.writer(handle)
    writer.writerow(["time", "base_z"])
    while sup.step(timestep) != -1:
        t = sup.getTime()
        writer.writerow([f"{t:.3f}", f"{cury.getPosition()[2]:.6f}"])
        if t >= stop_time:
            break
print("[jump_monitor] done", flush=True)
sup.simulationQuit(0)
