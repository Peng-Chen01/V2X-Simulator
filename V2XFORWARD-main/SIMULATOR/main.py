# main.py

import os
import sys
import time
import yaml
import heapq
import traci
import csv
from collections import defaultdict

from cars import Car
from packet import Packet
from events import Event, EventQueue, car_crash_scenario, generate_traffic, beacon_generation, greedy_test, ttl_test, flood_test, retry_carry_forward, generate_event_alert, monitor_crash_and_alert
from physicallayer import PHYLayer, Channel
from maclayer import MACLayer
from networklayer import NetworkLayer

# --- automatic logfile -------------------------------------------------------
import sys, datetime, os

ts   = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
path = os.path.join(os.getcwd(), f"sim_{ts}.log")
logf = open(path, "w", buffering=1)        # line-buffered

class Tee:
    """Write any message to both the terminal and a file."""
    def __init__(self, *streams):
        self.streams = streams
    def write(self, msg):
        for s in self.streams:
            s.write(msg)
    def flush(self):
        for s in self.streams:
            s.flush()

sys.stdout = Tee(sys.stdout, logf)
sys.stderr = Tee(sys.stderr, logf)
print(f"[LOG] Console output is also being saved to {path}")
# -----------------------------------------------------------------------------

# --- Config upload ---
with open("SIMULATOR/configs.yaml", "r") as f:
    CONFIG = yaml.safe_load(f)

# --- SUMO file path ---
SUMO_CFG = CONFIG['sumo_cfg_file']

# --- SUMO start ---
def start_sumo():
    sumo_binary = "sumo-gui" if CONFIG.get("sumo_gui", False) else "sumo"
    if "SUMO_HOME" in os.environ:
        tools_path = os.path.join(os.environ["SUMO_HOME"], "tools")
        if tools_path not in sys.path:
            sys.path.append(tools_path)
    sumo_cmd = [
        sumo_binary,
        "-c", SUMO_CFG,
        "--step-length", str(CONFIG.get('step_length', 0.1)),
        "--time-to-teleport", "-1",
        "--quit-on-end",
        "--seed", str(CONFIG.get('random_seed', 42)),
        "--collision.action", "warn",         # record collisions (don’t remove/teleport)
        "--collision.stoptime", "300",        # keep them stopped so you can see it
        "--collision.check-junctions",        # also report junction crashes
        "--collision.mingap-factor", "0"      # register only real bumper contact
    ]
    traci_port = CONFIG.get("traci_port", 8813)
    print("Starting SUMO...")
    traci.start(sumo_cmd, port=traci_port, label="default")
    print("SUMO started and TraCI connected.")


class Simulator:
    def __init__(self, config):
        self.config = config
        self.sim_time = 0.0
        self.cars = {}              # {id: Car}
        self.event_queue = EventQueue()
        self.packet_counter = 0
        self.channel = Channel(noise_dbm=config.get('noise_dbm', -100.0))
        self.log_level = ['DEBUG', 'INFO', 'WARN', 'ERROR'].index(config.get('log_level', 'INFO'))

        # LOGGING PARAMETERS
        self.total_forwarding_attempts = 0
        self.total_forwarded_success = 0

        self.event_forwarders = {}  # pkt_id -> first rebroadcasting car_id
        self.event_forwarders_hop = {}   # (pkt_id, hop_at_rx) -> car_id
        self.event_reach = {}       # pkt_id -> set(car_ids) that ever received it
        self.event_hops = {}        # pkt_id -> max hop seen

        self.cbf_hop_times = {}     # pkt_id -> {hop_index: tx_time}
        self.cbf_latency_rows = []  # rows for CSV [{packet_id, hop, tx_time, latency_s, latency_ms, tx_node}]

        # --- End-to-end latency metrics -----------
        self.e2e_src_tx_time = {}     # pkt_id -> time when hop 0 actually started TX
        self.e2e_area_first  = {}     # pkt_id -> {'time': float, 'node': str, 'hop': int}
        self.e2e_first_rx    = {}     # pkt_id -> {node_id: time_of_first_rx}
        self.e2e_rows        = []     # CSV rows to write at end

        #Packet drop stats
        self.events_created = set()   # all EVENT packet ids created
        self.event_drops    = {}      # pkt_id -> list of {"reason":..., "t":..., "node":...}

        # Count of MAC TX attempts per EVENT packet_id
        self.event_tx_counts = defaultdict(int)
        self.event_tx_rows = []   # dicts: {time, packet_id, tx_node, hop}


    # Logging function

    def cbf_mark_hop_tx(self, pkt_id: int, hop: int, tx_node: str):
        """
        Record the transmit-start time for EVENT hop `hop` of packet `pkt_id`,
        and compute the latency from previous hop if available.
        """
        prev = None
        if pkt_id in self.cbf_hop_times and (hop - 1) in self.cbf_hop_times[pkt_id]:
            prev = self.cbf_hop_times[pkt_id][hop - 1]

        # mark this hop's TX start time
        self.cbf_hop_times.setdefault(pkt_id, {})[hop] = self.sim_time

        if prev is not None:
            lat = self.sim_time - prev
            self.cbf_latency_rows.append({
                "packet_id": pkt_id,
                "hop": hop,
                "tx_time": f"{self.sim_time:.6f}",
                "latency_s": f"{lat:.6f}",
                "latency_ms": f"{lat*1000:.3f}",
                "tx_node": tx_node,
            })



    def log_event_trace(self, packet, car):
        if packet.type != "EVENT":
            return
        self.forwarding_log.append({
            "time": f"{self.sim_time:.6f}",
            "packet_id": packet.id,
            "current_node": car.id,
            "hop_count": packet.hop_count,
            "source_id": packet.source_id,
            "packet_type": packet.type,
            "x": f"{car.x:.3f}",
            "y": f"{car.y:.3f}",
        })

    def log(self, level, message, which='running'):
        level = level.upper()
        level_idx = ['DEBUG', 'INFO', 'WARN', 'ERROR'].index(level)
        if level_idx >= self.log_level:
            log_msg = f"{self.sim_time:.3f} [{level}]: {message}"
            print(log_msg)  # Sadece terminale yaz!


    def schedule_event(self, delay, event_type, data=None, priority=10):
        event_time = self.sim_time + delay
        if event_time < self.config['simulation_duration']:
            self.event_queue.push(Event(event_time, event_type, data, priority))


    def update_positions_from_sumo(self):
        # Update vehicles from SUMO, create Car objects if new vehicles arrive, and assign them to layers
        running_ids = set(traci.vehicle.getIDList())
        current_ids = set(self.cars.keys())
        # new vech
        for car_id in running_ids - current_ids:
            pos = traci.vehicle.getPosition(car_id)
            car = Car(car_id, pos[0], pos[1], self.config, self.event_queue)
            # Layer
            car.phy = PHYLayer(car, self.config, self.channel)
            car.mac = MACLayer(car, self.config)
            car.network = NetworkLayer(car, self.config, self) # self added to fix error in ttl
            self.cars[car_id] = car
            self.log('INFO', f"New car detected: {car_id} at position {pos}")
            # İlk beacon event'ini planla
            self.schedule_event(0.0, 'BEACON_GENERATION', {'car_id': car_id}) # 0.01 -> 0.0
        # up pos
        for car_id in running_ids & current_ids:
            pos = traci.vehicle.getPosition(car_id)
            self.cars[car_id].update_position(pos[0], pos[1])
        # delete forwarded
        for car_id in current_ids - running_ids:
            self.log('INFO', f"Car {car_id} left simulation.")
            del self.cars[car_id]
        # upt nb
        all_cars = self.cars
        comm_range = self.config.get('tx_range', 300)
        for car in all_cars.values():
            car.set_neighbors(all_cars, self.config)

    def sim_state_update(self, data=None):
        traci.simulationStep()
        self.update_positions_from_sumo()
        interval = self.config.get('step_length', 0.1)
        self.schedule_event(interval, 'SIM_STATE_UPDATE', priority=1)

    def tx_beacon(self, data):
        # MAC beacon sender
        packet = data['packet']
        car_id = data['car_id']
        if car_id in self.cars:
            car = self.cars[car_id]
            car.mac.attempt_transmission(packet, self.sim_time)
        else:
            self.log('WARN', f"TX_BEACON: Car {car_id} not found.")

    # ------ New functions
    def tx_event(self, data):
        car = self.cars.get(data['car_id'])
        if car is None:
            print(f"[TX_EVENT] car {data['car_id']} not in sim.")
            return
        packet = data['packet']
        # occupy channel & broadcast (PHY will call network.broadcast_packet)

        # mark hop 0 (source TX start time)
        self.cbf_hop_times.setdefault(packet.id, {})[0] = self.sim_time

        self.e2e_src_tx_time[packet.id] = self.sim_time


        print(f"[TX_EVENT] car={car.id} pkt_id={packet.id} type={packet.type} time={self.sim_time:.2f}")

        # car.phy.transmit(packet, self.sim_time)
        car.mac.attempt_transmission(packet, self.sim_time)

    # ------- New Functions

    def run(self):
        # --- SUMO start ---
        start_sumo()

        self.schedule_event(0.0, 'SIM_STATE_UPDATE', priority=1)
        self.schedule_event(10.0, 'CAR_CRASH_SCENARIO', priority=2)
        self.schedule_event(2.0, 'GENERATE_TRAFFIC', priority=2)


        # --- Func map ---
        function_map = {
            'SIM_STATE_UPDATE': self.sim_state_update,

            'BEACON_GENERATION': lambda data: beacon_generation(self, data),

            'TX_BEACON': self.tx_beacon,
            # 'TX_EVENT': self.tx_event, # added by gkt i.e. ds
            #'TX_DATA': self.tx_beacon,
            # 'SIM_STATE_UPDATE': self.sim_state_update,

            # Scenarios / traffic
            'CAR_CRASH_SCENARIO': lambda data: car_crash_scenario(self, data),
            'GENERATE_TRAFFIC': lambda data: generate_traffic(self, data),

            'GENERATE_ALERT': lambda data: generate_event_alert(
                                self,
                                data['car_id'],
                                data.get('size_bytes', 200)
                           ),

            'TX_EVENT': self.tx_event,
            # Store–Carry–Forward retry
            'RETRY_CARRY_FORWARD': lambda data: retry_carry_forward(self, data),

            # RX entry point
            'RECEIVE_PACKET': lambda data: (
            self.cars[data['car_id']].network.receive_packet(data['packet'])
            if data['car_id'] in self.cars else None ),

            # --- CBF ---

            'EVENT_REBROADCAST': lambda data: (
                self.cars[data['car_id']].network._cbf_rebroadcast_timer(data['packet'])
                if data['car_id'] in self.cars else None
            ),

            'CBF_RETRY': lambda data: (
            self.cars[data['car_id']].network.flush_cbf_waitlist()
                if data['car_id'] in self.cars else None
            ),

            'CRASH_MONITOR': lambda data: monitor_crash_and_alert(self, data),
        }

        # --- Event loop ---
        while self.sim_time < self.config['simulation_duration'] and not self.event_queue.empty():
            event = self.event_queue.pop()
            if event is None:
                break

            # Advance simulation clock
            self.sim_time = event.time


            handler = function_map.get(event.type)
            if handler:
                try:
                    handler(event.data)
                except Exception as e:
                    self.log('ERROR', f"Handler failed for {event.type} at t={self.sim_time}: {e}")
            else:
                self.log('ERROR', f"Unknown event type: {event.type}")

        try:
            traci.close()
        except Exception:
            pass

        print("Simulation finished.")

        # OPEN LOG FILES

        print("--- RESULTS ---")

        print("\n--- EVENT REACH SUMMARY ---")
        for pkt_id, cars in self.event_reach.items():
            hop_max = self.event_hops.get(pkt_id, 0)
            print(f"pkt {pkt_id}: reached {len(cars)} cars, max hop {hop_max}")

        
        # ── end-to-end latency results ─────────────────────────────────────

        if self.e2e_area_first:
            print("\n=== End-to-End: Time-To-Area (first entry) ===")
            ttas = []
            for pkt_id, rec in self.e2e_area_first.items():
                print(f"Time-To-Area: pkt {pkt_id}: {rec['time']*1000:.2f} ms via {rec['node']} (hop {rec['hop']})")
                ttas.append(rec['time'])
            if ttas:
                avg = sum(ttas)/len(ttas)
                print(f"Average TTA: {avg*1000:.2f} ms over {len(ttas)} packet(s)")
        else:
            print("\n[INFO] No Time-to-Area measured (no dest_area set or area never reached).")

        # Per-receiver E2E CSV (time from source TX start to first RX per node)
        if self.e2e_first_rx:
            with open("e2e_first_rx.csv", "w", newline="") as f:
                import csv
                w = csv.writer(f)
                w.writerow(["packet_id","node","first_rx_time","e2e_s","e2e_ms"])
                for pkt_id, m in self.e2e_first_rx.items():
                    t0 = self.e2e_src_tx_time.get(pkt_id, None)
                    for node, rx_t in m.items():
                        e2e = (rx_t - t0) if t0 is not None else None
                        w.writerow([pkt_id, node,
                                    f"{rx_t:.6f}",
                                    f"{e2e:.6f}" if e2e is not None else "",
                                    f"{(e2e*1000):.2f}" if e2e is not None else ""])
            print("[INFO] Per-receiver E2E saved to e2e_first_rx.csv")

        if self.e2e_rows:
            with open("e2e_event_latency.csv", "w", newline="") as f:
                import csv
                w = csv.DictWriter(f, fieldnames=["packet_id","metric","value","node","hop_enter"])
                w.writeheader()
                w.writerows(self.e2e_rows)
            print(f"[INFO] E2E metrics saved to e2e_event_latency.csv ({len(self.e2e_rows)} rows)")

        # -- Packet drop summary ------------
        created = len(self.events_created)
        if created > 0:
            # Any event that never entered the destination area -> drop
            for pkt_id in self.events_created:
                if pkt_id not in self.e2e_area_first:
                    self.event_drops.setdefault(pkt_id, []).append({"reason": "no_area_reached"})

            dropped_ids = [pid for pid, reasons in self.event_drops.items() if reasons]
            dropped = len(set(dropped_ids))
            drop_pct = 100.0 * dropped / created

            print(f"\n=== EVENT Drop Summary ===")
            print(f"Created: {created}, Dropped: {dropped} ,  Drop Rate: {drop_pct:.1f}%")

            # Reason breakdown
            reason_count = {}
            for reasons in self.event_drops.values():
                # count each reason once per pkt_id (avoid double counting same reason)
                seen = set(r["reason"] for r in reasons)
                for r in seen:
                    reason_count[r] = reason_count.get(r, 0) + 1
            if reason_count:
                print("By reason:", ", ".join(f"{r}={n}" for r, n in reason_count.items()))

        # --- CHANNEL OVERHEAD SUMMARY (EVENT) ---
        print("\n==== CHANNEL OVERHEAD SUMMARY (EVENT) ====")
        if self.event_tx_counts:
            # Print a short summary
            total_tx = sum(self.event_tx_counts.values())
            unique_pkts = len(self.event_tx_counts)
            print(f"\n[OVERHEAD] EVENT MAC TX total={total_tx} (across {unique_pkts} packets)")
            # (optional) write a CSV with all per-TX rows
            try:
                import csv, os, datetime
                ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                path = os.path.join(os.getcwd(), f"event_channel_overhead_{ts}.csv")
                with open(path, "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=["time","packet_id","tx_node","hop"])
                    w.writeheader()
                    w.writerows(self.event_tx_rows)
                print(f"[OVERHEAD] Saved per-TX log to {path} ({len(self.event_tx_rows)} rows)")
            except Exception as e:
                print(f"[OVERHEAD] CSV export failed: {e}")
        else:
            print("\n[OVERHEAD] No EVENT TX recorded.")
        

    def shutdown(self):

        
    # 1) Close TraCI / kill SUMO cleanly
        try:
            import traci
            # if you use labels, switch to the one you started
            try:
                traci.switch("default")
            except Exception:
                pass
            # False -> don't raise on already-closed
            traci.close(False)
        except Exception:
            pass

        # 2) Clear event queue and sim-wide bookkeeping
        if hasattr(self, "event_queue") and hasattr(self.event_queue, "clear"):
            self.event_queue.clear()
        for attr in [
            "e2e_first_rx", "e2e_area_first", "e2e_src_tx_time",
            "event_reach", "event_hops", "event_drops"
        ]:
            d = getattr(self, attr, None)
            if isinstance(d, dict):
                d.clear()

        # 3) Per-car cleanup
        for car in getattr(self, "cars", {}).values():
            # neighbors
            if hasattr(car, "neighbors"): car.neighbors.clear()

            # network-layer state
            nl = getattr(car, "network", None)
            if nl:
                getattr(nl, "received_packet_ids", set()).clear()
                getattr(nl, "carry_queue", list()).clear()
                getattr(nl, "cbf_wait", dict()).clear()
                getattr(nl, "cbf_pending", dict()).clear()
                getattr(nl, "forwarded_packets", set()).clear()

            # MAC state (cw/backoff counters)  ⬇︎ from maclayer.py
            mac = getattr(car, "mac", None)
            if mac:
                mac.retransmit_count.clear()           # :contentReference[oaicite:3]{index=3}
                mac.cw = mac.cw_min                    # :contentReference[oaicite:4]{index=4}

            # PHY/channel in-flight TX list  ⬇︎ from physicallayer.py
            phy = getattr(car, "phy", None)
            if phy and getattr(phy, "channel", None):
                phy.channel.transmitting_cars.clear()  # :contentReference[oaicite:5]{index=5}

        # 4) (Optional) close/restore logging if you tee stdout to a file
        import sys
        for stream in ("__stdout__", "__stderr__"):
            if hasattr(sys, stream):
                if stream == "__stdout__": sys.stdout = getattr(sys, stream)
                else:                       
                    sys.stderr = getattr(sys, stream)
      


if __name__ == "__main__":
    simulator = Simulator(CONFIG)
    try:
        simulator.run()
    finally:
        simulator.shutdown