import os
import sys
import math
import time
import heapq
import argparse
import xml.etree.ElementTree as ET

if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))
else:
    sys.exit("Please set the SUMO_HOME environment variable.")

import traci          # noqa: E402
import sumolib        # noqa: E402
# Traffic increase at nodes, ml for shortest path, visually better, traffic resolution, time complexity optimization, shortest path, flow control, priority for amb+police+fire,  ambulance at different places so which one to dispatch.
# ---------------------------------------------------------------- settings --
NET_DIR="grid_network"
NET_FILE=f"{NET_DIR}/grid.net.xml"
SUMO_CONFIG=f"{NET_DIR}/grid.sumocfg"
TRIPINFO=f"{NET_DIR}/tripinfo.xml"

START_NODE, END_NODE="START", "HOSPITAL"
AMBULANCE_ID="ambulance"
AMBULANCE_DEPART_S=120      # let traffic build up first so there are real queues

# when to start clearing a junction
WAKE_M=500                  # junction starts watching the ambulance (route distance)
FORCE_M=80                  # always start clearing inside this distance
DISCHARGE_S_PER_CAR=2.0     # time to empty one queued car
MARGIN_S=6                  # safety buffer
MIN_SPEED_MPS=5             # floor for ETA maths so we never divide by ~0
YELLOW_S=2                  # yellow before any forced red
CLEARANCE_S=2               # all-red so the junction box empties

# recovery: held approaches are released one road at a time
RELEASE_MIN_GREEN_S=5       # minimum green per road
RELEASE_MAX_GREEN_S=15      # cap so one long queue can't starve the others
RELEASE_YELLOW_S=2
RELEASE_ALLRED_S=1          # clearance gap between one road and the next

DEFAULT_DELAY_MS=250        # GUI slow-motion while the ambulance is on the move


# ------------------------------------------------- graph built FROM SUMO --
def build_graph(net):
    """Junction graph taken straight from the SUMO network (no hand-typed roads)."""
    graph, edge_between={}, {}
    for e in net.getEdges():
        a, b=e.getFromNode().getID(), e.getToNode().getID()
        graph.setdefault(a, {})[b]=e.getLength()
        graph.setdefault(b, {})
        edge_between[(a, b)]=e.getID()
    return graph, edge_between


def dijkstra(graph, start, end):
    dist={node: float("inf") for node in graph}
    dist[start]=0
    prev={}
    pq=[(0, start)]
    while pq:
        d, node=heapq.heappop(pq)
        if node==end:
            break
        if d > dist[node]:
            continue
        for neighbor, cost in graph[node].items():
            nd=d+ cost
            if nd < dist[neighbor]:
                dist[neighbor]=nd
                prev[neighbor]=node
                heapq.heappush(pq, (nd, neighbor))
    path=[end]
    while path[-1] != start:
        path.append(prev[path[-1]])
    path.reverse()
    return path, dist[end]


# ------------------------------------------------------------- GUI visuals --
def _circle(cx, cy, r, n=24):
    return [(cx+ r * math.cos(2 * math.pi * i / n), cy+ r * math.sin(2 * math.pi * i / n))
            for i in range(n)]


def decorate_gui(net, route_edges):
    """Draw the ambulance route as a thick line and mark START / HOSPITAL."""
    pts=[]
    for eid in route_edges:
        for p in net.getEdge(eid).getLanes()[0].getShape():
            p=(p[0], p[1])
            if not pts or math.dist(pts[-1], p) > 0.1:
                pts.append(p)
    color=(0, 170, 255, 255)
    try:
        traci.polygon.add("amb_route_line", pts, color, fill=False, layer=0, lineWidth=4)
    except TypeError:                                   # older SUMO: no lineWidth argument
        traci.polygon.add("amb_route_line", pts, color, fill=False, layer=0)

    for node_id, col, pid in ((START_NODE, (0, 120, 255, 255), "mark_start"),
                              (END_NODE, (0, 200, 0, 255), "mark_hospital")):
        x, y=net.getNode(node_id).getCoord()
        traci.polygon.add(pid, _circle(x, y, 18), col, fill=True, layer=1)


# ------------------------------------------------------------- junction FSM --
class JunctionFSM:
    """
    NORMAL -> PRE_CLEAR -> ALL_RED -> AMBULANCE_GREEN -> RECOVERY -> NORMAL
    All signal changes go through TraCI.
    """

    def __init__(self, jid, in_edge, out_edge, in_len, in_idx):
        self.id=jid
        self.in_edge, self.out_edge=in_edge, out_edge
        self.in_len=in_len          # length of the approach road
        self.in_idx=in_idx          # its position in the ambulance's route
        self.state="NORMAL"
        self.done=False
        self.keep_green=False       # ambulance's road was already green at trigger time
        self.t0=0
        self.sub=None
        self.release_order=[]
        self.release_i=0

        # map every signal position -> (incoming road, outgoing road)
        self.links=[]
        for idx, group in enumerate(traci.trafficlight.getControlledLinks(jid)):
            for in_lane, out_lane, _via in group:
                self.links.append((idx, traci.lane.getEdgeID(in_lane), traci.lane.getEdgeID(out_lane)))
        self.n=len(traci.trafficlight.getRedYellowGreenState(jid))
        self.amb_idx={i for i, i_e, o_e in self.links if i_e==in_edge and o_e==out_edge}

    # ---- signal helpers ----------------------------------------------------
    def _apply(self, chars):
        traci.trafficlight.setRedYellowGreenState(self.id, "".join(chars))

    def _all_red(self):
        self._apply("r" * self.n)

    def _green_for(self, in_edge):
        """Green for EVERY movement of one approach, everything else red."""
        chars=["r"] * self.n
        for idx, i_e, _ in self.links:
            if i_e==in_edge:
                chars[idx]="G"
        return chars

    def _yellow_on_greens(self):
        current=traci.trafficlight.getRedYellowGreenState(self.id)
        self._apply(["y" if c in "Gg" else c for c in current])

    def _yellow_keep_ambulance(self):
        """Yellow on everyone else; the ambulance's movement stays green."""
        current=traci.trafficlight.getRedYellowGreenState(self.id)
        self._apply(["G" if i in self.amb_idx else ("y" if c in "Gg" else c)
                     for i, c in enumerate(current)])

    def _log(self, t, msg):
        print(f"  t={t:>5.0f}s  [{self.id}] {msg}")

    def _queue_ahead(self, v):
        q=traci.edge.getLastStepHaltingNumber(self.in_edge)
        if v < 0.1 and traci.vehicle.getRoadID(AMBULANCE_ID)==self.in_edge:
            q -= 1                                     # don't count the ambulance itself
        return max(q, 0)

    def _open_for_ambulance(self, t):
        self._apply(self._green_for(self.in_edge))
        self.state="AMBULANCE_GREEN"
        self._log(t, "-> AMBULANCE_GREEN (whole approach green, everything else red)")

    # ---- the state machine -------------------------------------------------
    def update(self, t, present, arrived):
        if self.done:
            return
        d, v, passed=None, 0.0, arrived
        if present:
            v=traci.vehicle.getSpeed(AMBULANCE_ID)
            passed=traci.vehicle.getRouteIndex(AMBULANCE_ID) > self.in_idx
            if not passed:
                dd=traci.vehicle.getDrivingDistance(AMBULANCE_ID, self.in_edge, self.in_len)
                d=max(dd, 0.0) if dd > -1e5 else None   # distance to the stop line along the route

        if passed and self.state in ("NORMAL", "PRE_CLEAR"):
            self.done=True                           # ambulance went by without needing us
            return

        if self.state=="NORMAL":
            if d is not None and d <= WAKE_M:
                self.state="PRE_CLEAR"
                self._log(t, f"NORMAL -> PRE_CLEAR (ambulance {d:.0f} m away)")

        elif self.state=="PRE_CLEAR":
            if d is None:
                return
            q=self._queue_ahead(v)
            lead=YELLOW_S+ CLEARANCE_S+ DISCHARGE_S_PER_CAR * q+ MARGIN_S
            eta=d / max(v, MIN_SPEED_MPS)
            if d <= FORCE_M or eta <= lead:
                current=traci.trafficlight.getRedYellowGreenState(self.id)
                self.keep_green=bool(self.amb_idx) and all(current[i] in "Gg" for i in self.amb_idx)
                self.state, self.sub, self.t0="ALL_RED", "yellow", t
                if self.keep_green:
                    self._yellow_keep_ambulance()
                else:
                    self._yellow_on_greens()
                self._log(t, f"PRE_CLEAR -> ALL_RED (ETA {eta:.0f}s, {q} queued ahead, "
                             f"lead {lead:.0f}s, ambulance road already green: {self.keep_green})")

        elif self.state=="ALL_RED":
            if self.sub=="yellow" and t-self.t0 >= YELLOW_S:
                if self.keep_green:
                    self._open_for_ambulance(t)        # its road never went red
                else:
                    self._all_red()
                    self.sub, self.t0="red", t
            elif self.sub=="red" and t-self.t0 >= CLEARANCE_S:
                self._open_for_ambulance(t)

        elif self.state=="AMBULANCE_GREEN":
            if passed:
                self.state="RECOVERY"
                # busiest approach gets the first turn
                approaches=sorted({i_e for _, i_e, _ in self.links},
                                    key=lambda e: traci.edge.getLastStepHaltingNumber(e), reverse=True)
                self.release_order=[e for e in approaches if traci.edge.getLastStepHaltingNumber(e) > 0]
                self.release_i, self.sub, self.t0=0, None, t
                queues={e: traci.edge.getLastStepHaltingNumber(e) for e in self.release_order}
                self._log(t, f"AMBULANCE_GREEN -> RECOVERY (turn order by queue: {queues})")
                self._advance_release(t)

        elif self.state=="RECOVERY":
            self._advance_release(t)

    def _advance_release(self, t):
        """
        One road per turn: green -> yellow -> all-red -> next road.
        Green lasts at least RELEASE_MIN_GREEN_S, ends early once that queue has
        emptied, and never exceeds RELEASE_MAX_GREEN_S.
        """
        if self.release_i >= len(self.release_order):
            self._finish(t)
            return
        edge=self.release_order[self.release_i]
        elapsed=t-self.t0

        if self.sub is None:                                   # start this road's turn
            self._apply(self._green_for(edge))
            self.sub, self.t0="green", t
            self._log(t, f"RECOVERY: turn {self.release_i+ 1}/{len(self.release_order)} -> {edge} "
                         f"({traci.edge.getLastStepHaltingNumber(edge)} waiting)")
        elif self.sub=="green":
            queue_empty=traci.edge.getLastStepHaltingNumber(edge)==0
            if elapsed >= RELEASE_MAX_GREEN_S or (elapsed >= RELEASE_MIN_GREEN_S and queue_empty):
                self._yellow_on_greens()
                self.sub, self.t0="yellow", t
        elif self.sub=="yellow" and elapsed >= RELEASE_YELLOW_S:
            self._all_red()
            self.sub, self.t0="red", t
        elif self.sub=="red" and elapsed >= RELEASE_ALLRED_S:
            self.release_i+= 1
            self.sub=None
            self._advance_release(t)                           # start the next road immediately

    def _finish(self, t):
        traci.trafficlight.setProgram(self.id, "0")            # hand control back to SUMO's normal cycle
        traci.trafficlight.setPhase(self.id, 0)
        self.state, self.done="NORMAL", True
        self._log(t, "RECOVERY -> NORMAL (default signal program restored)")


# ------------------------------------------------------------- one full run --
def run_scenario(corridor_on, gui, seed=42, delay_ms=0, follow=False):
    net=sumolib.net.readNet(NET_FILE)
    graph, edge_between=build_graph(net)
    route_nodes, total=dijkstra(graph, START_NODE, END_NODE)
    route_edges=[edge_between[(a, b)] for a, b in zip(route_nodes, route_nodes[1:])]
    label="CORRIDOR ON" if corridor_on else "BASELINE (no corridor)"
    print(f"\n===== {label} =====")
    print(f"Route (Dijkstra on SUMO's own network): {' -> '.join(route_nodes)}  ({total:.0f} m)")

    binary=sumolib.checkBinary("sumo-gui" if gui else "sumo")
    cmd=[binary, "-c", SUMO_CONFIG, "--tripinfo-output", TRIPINFO,
           "--seed", str(seed), "--no-step-log", "true", "--no-warnings", "true"]
    if gui:
        cmd+= ["--start", "true", "--quit-on-end", "true"]
    traci.start(cmd)

    traci.route.add("amb_route", route_edges)
    traci.vehicle.add(AMBULANCE_ID, "amb_route", typeID="ambulance", depart=str(AMBULANCE_DEPART_S))
    traci.vehicle.setColor(AMBULANCE_ID, (255, 0, 0, 255))
    if gui:
        decorate_gui(net, route_edges)

    # one state machine per signalised junction on the route
    fsms={}
    tls_ids=set(traci.trafficlight.getIDList())
    for i, (e_in, e_out) in enumerate(zip(route_edges, route_edges[1:])):
        jid=net.getEdge(e_in).getToNode().getID()
        if jid in tls_ids:
            fsms[jid]=JunctionFSM(jid, e_in, e_out, net.getEdge(e_in).getLength(), i)

    amb_seen=False
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            t=traci.simulation.getTime()
            present=AMBULANCE_ID in traci.vehicle.getIDList()
            arrived=amb_seen and not present

            if present:
                if not amb_seen:                                # first step the ambulance exists
                    amb_seen=True
                    if gui:
                        traci.vehicle.highlight(AMBULANCE_ID, (255, 0, 0, 255), size=25)
                        if follow:
                            traci.gui.trackVehicle("View #0", AMBULANCE_ID)
                if int(t) % 10==0:
                    ax, ay=traci.vehicle.getPosition(AMBULANCE_ID)
                    v=traci.vehicle.getSpeed(AMBULANCE_ID)
                    print(f"  t={t:>5.0f}s  ambulance at ({ax:.0f},{ay:.0f}) speed {v * 3.6:.0f} km/h")

            if corridor_on:
                for fsm in fsms.values():
                    fsm.update(t, present, arrived)

            # slow motion only around the ambulance's journey
            if gui and delay_ms > 0 and t >= AMBULANCE_DEPART_S-10 and not arrived:
                time.sleep(delay_ms / 1000.0)
    finally:
        traci.close()

    return read_metrics()


def read_metrics():
    root=ET.parse(TRIPINFO).getroot()
    amb, others=None, []
    for trip in root.iter("tripinfo"):
        rec={"duration": float(trip.get("duration")), "wait": float(trip.get("waitingTime"))}
        if trip.get("id")==AMBULANCE_ID:
            amb=rec
        else:
            others.append(rec)
    return {
        "amb_time": amb["duration"], "amb_wait": amb["wait"],
        "cars": len(others),
        "car_wait": sum(o["wait"] for o in others) / len(others),
        "car_time": sum(o["duration"] for o in others) / len(others),
    }


def print_report(label, m):
    print(f"\n--- {label} ---")
    print(f"  Ambulance travel time : {m['amb_time']:.1f} s   (stopped/waiting {m['amb_wait']:.1f} s)")
    print(f"  Other vehicles        : {m['cars']} cars, avg trip {m['car_time']:.1f} s, avg waiting {m['car_wait']:.1f} s")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--nogui", action="store_true", help="run without the SUMO window")
    ap.add_argument("--compare", action="store_true", help="run baseline+ corridor and compare")
    ap.add_argument("--delay", type=int, default=DEFAULT_DELAY_MS,
                    help="GUI slow-motion in ms per step while the ambulance is active (0=off)")
    ap.add_argument("--follow", action="store_true", help="GUI camera follows the ambulance")
    args=ap.parse_args()
    gui=not args.nogui and not args.compare

    if args.compare:
        import statistics as st
        saved, pct, extra = [], [], []
        for s in range(1, 11):
            base = run_scenario(False, gui=False, seed=s)
            corr = run_scenario(True, gui=False, seed=s)
            saved.append(base["amb_time"] - corr["amb_time"])
            pct.append(100 * saved[-1] / base["amb_time"])
            extra.append(corr["car_wait"] - base["car_wait"])
            print(f"\nSEED {s}: baseline {base['amb_time']:.0f} s, corridor {corr['amb_time']:.0f} s, "
                  f"saved {saved[-1]:.0f} s ({pct[-1]:.0f}%), cars {base['cars']}/{corr['cars']}, "
                  f"extra car wait {extra[-1]:+.1f} s")
        print("\n===== SUMMARY OVER 10 SEEDS =====")
        print(f"Ambulance time saved : mean {st.mean(saved):.1f} s ({st.mean(pct):.0f}%), "
              f"min {min(saved):.0f} s, max {max(saved):.0f} s")
        print(f"Extra waiting per car: mean {st.mean(extra):+.1f} s")
    else:
        print_report("RESULT", run_scenario(True, gui, delay_ms=args.delay, follow=args.follow))