import os
import sys
import subprocess

if "SUMO_HOME" not in os.environ:
    sys.exit("Please set the SUMO_HOME environment variable.")
TOOLS = os.path.join(os.environ["SUMO_HOME"], "tools")
sys.path.append(TOOLS)
import sumolib  # noqa: E402

ROWS, COLS, SPACING = 4, 4, 200          # 16 signalised junctions, 200 m blocks
NET_DIR = "grid_network"
os.makedirs(NET_DIR, exist_ok=True)


def jid(r, c):
    return f"J{r}_{c}"


# ---- nodes ----------------------------------------------------------------
nodes = {}
for r in range(ROWS):
    for c in range(COLS):
        nodes[jid(r, c)] = (c * SPACING, (ROWS - 1 - r) * SPACING, "traffic_light")
nodes["START"] = (-SPACING, 0, "priority")                              # left of bottom-left junction
nodes["HOSPITAL"] = (COLS * SPACING, (ROWS - 1) * SPACING, "priority")  # right of top-right junction

# ---- edges (every road is two-way) ---------------------------------------
pairs = []
for r in range(ROWS):
    for c in range(COLS):
        if c + 1 < COLS:
            pairs.append((jid(r, c), jid(r, c + 1)))
        if r + 1 < ROWS:
            pairs.append((jid(r, c), jid(r + 1, c)))
pairs.append(("START", jid(ROWS - 1, 0)))
pairs.append((jid(0, COLS - 1), "HOSPITAL"))

with open(f"{NET_DIR}/grid.nod.xml", "w") as f:
    f.write("<nodes>\n")
    for nid, (x, y, typ) in nodes.items():
        f.write(f'  <node id="{nid}" x="{x}" y="{y}" type="{typ}"/>\n')
    f.write("</nodes>\n")

with open(f"{NET_DIR}/grid.edg.xml", "w") as f:
    f.write("<edges>\n")
    for a, b in pairs:
        for u, v in ((a, b), (b, a)):
            f.write(f'  <edge id="{u}to{v}" from="{u}" to="{v}" numLanes="1" speed="13.89"/>\n')
    f.write("</edges>\n")

# ---- vehicle type for the ambulance --------------------------------------
with open(f"{NET_DIR}/types.add.xml", "w") as f:
    f.write(
        "<additional>\n"
        '  <vType id="ambulance" vClass="emergency" guiShape="emergency" color="255,0,0" '
        'length="8" width="2.8" height="3" accel="3.5" decel="5" maxSpeed="19.44" speedFactor="1.4" sigma="0"/>\n'
        "</additional>\n"
    )

# ---- build the network ----------------------------------------------------
subprocess.run([
    sumolib.checkBinary("netconvert"),
    "-n", f"{NET_DIR}/grid.nod.xml", "-e", f"{NET_DIR}/grid.edg.xml",
    "-o", f"{NET_DIR}/grid.net.xml",
    "--tls.layout", "opposites",                # opposing roads share a phase
    "--no-turnarounds", "true", "--no-turnarounds.except-deadend", "true",
], check=True)

# ---- background traffic ---------------------------------------------------
subprocess.run([
    sys.executable, os.path.join(TOOLS, "randomTrips.py"),
    "-n", f"{NET_DIR}/grid.net.xml",
    "-o", f"{NET_DIR}/trips.xml", "-r", f"{NET_DIR}/routes.rou.xml",
    "-b", "0", "-e", "600", "-p", "3", "--seed", "42", "--min-distance", "400",
], check=True)

# ---- config ---------------------------------------------------------------
with open(f"{NET_DIR}/grid.sumocfg", "w") as f:
    f.write(
        "<configuration>\n"
        "  <input>\n"
        '    <net-file value="grid.net.xml"/>\n'
        '    <route-files value="routes.rou.xml"/>\n'
        '    <additional-files value="types.add.xml"/>\n'
        "  </input>\n"
        '  <time><begin value="0"/><end value="3000"/></time>\n'
        "</configuration>\n"
    )

print("Done. Network, traffic and config written to", NET_DIR)