# Events.py

"""
Event: The object representing all occurrences in the simulation (beacon, traffic, crash, etc.)
Event queue: A priority queue structure where all events are stored and processed in chronological order
"""

import heapq
from packet import Packet

class Event:
    def __init__(self, time, type, data=None, priority=10):
        """
        :param time: Simulation time at which the event will occur
        :param type: Type of the event (e.g., 'BEACON_GENERATION', 'CAR_CRASH_SCENARIO')
        :param data: Additional event-specific information (as a dict)
        :param priority: Priority for events occurring at the same time (lower value is processed first)

        """
        self.time = time
        self.type = type
        self.data = data
        self.priority = priority

    def __lt__(self, other):
        # Comparison for priority queue: sorts first by time, then by priority
        if self.time == other.time:
            return self.priority < other.priority
        return self.time < other.time

    def __repr__(self):
        return (f"Event(time={self.time:.3f}, type={self.type}, priority={self.priority})")

class EventQueue:
    """
    Simple priority queue–based event queue (using heapq)
    """
    def __init__(self):
        self._queue = []

    def push(self, event):
        heapq.heappush(self._queue, event)

    def pop(self):
        return heapq.heappop(self._queue) if self._queue else None

    def empty(self):
        return len(self._queue) == 0

    def __len__(self):
        return len(self._queue)

def make_loop_route(edges: str, min_length: int = 20) -> str:
    edge_list = edges.strip().split()
    looped = edge_list.copy()
    while len(looped) < min_length:
        # Son edge ile ilk edge arasında geçiş bağlantısı var mı kontrol etmeden ekleme
        looped += edge_list[1:]  # İlk edge tekrar eklenmesin
    return " ".join(looped)

def car_crash_scenario(sim, data=None):
    """
    Starts a crash scenario in SUMO by placing the relevant vehicles on a looping route and stopping them at the collision location.
    """
    import traci
    config = sim.config

    try:
        # vehicle type
        traci.vehicletype.copy("DEFAULT_VEHTYPE", "car")
        traci.vehicletype.setMinGap("car", 0.1)

        # Routes with loop
        route1_raw = config.get("crash_route1", "")
        route2_raw = config.get("crash_route2", "")
        route1 = make_loop_route(route1_raw)
        route2 = make_loop_route(route2_raw)
        traci.route.add("route1", route1.split())
        traci.route.add("route2", route2.split())

        # Crash position
        crash_edge = config.get("crash_edge", "208131990")
        crash_lane = crash_edge + "_0"
        lane_length = traci.lane.getLength(crash_lane)
        crash_pos = lane_length - 0.5

        # Add crashers and observer
        traci.vehicle.add("crasher1", "route1", typeID="car")
        traci.vehicle.setColor("crasher1", (255, 0, 0, 255))
        traci.vehicle.setStop("crasher1", crash_edge, crash_pos, laneIndex=0, duration=30)

        traci.vehicle.add("crasher2", "route2", typeID="car")
        traci.vehicle.setColor("crasher2", (0, 0, 255, 255))
        traci.vehicle.setStop("crasher2", crash_edge, crash_pos, laneIndex=0, duration=30)

        traci.vehicle.add("observer", "route1", typeID="car")
        traci.vehicle.setSpeed("observer", 15)

        sim.log("INFO", "Crash scenario initialized.")

        # Give SIM_STATE_UPDATE a moment to create Car objects & start beaconing
        sim.schedule_event(60.0, 'GENERATE_ALERT', {'car_id': 'crasher2', 'size_bytes': 256}, priority=3)

        # Monitor The Crash
        # sim.schedule_event(0.5, "CRASH_MONITOR", priority=2)

        # # Schedule traffic generation
        # sim.schedule_event(2.0, 'GENERATE_TRAFFIC', {'vehicle_counter': 0}, priority=5)

    except Exception as e:
        sim.log("ERROR", f"Failed to set up crash scenario: {e}")

def generate_traffic(sim, data):
    """
    Regularly adds new vehicles to the simulation on a looping route.
    """
    import traci

    try:
        if data is None:
            data = {}

        sim_time_now = sim.sim_time
        vehicle_counter = data.get('vehicle_counter', 0)

        if int(sim_time_now) % 50 == 0:
            route1_raw = sim.config.get("crash_route1", "")
            looped_route = make_loop_route(route1_raw)
            route_id = f"route_auto_{vehicle_counter}"
            traci.route.add(route_id, looped_route.split())

            veh_id = f"autoVeh{vehicle_counter}"
            traci.vehicle.add(veh_id, route_id, typeID="car")
            traci.vehicle.setColor(veh_id, (255, 255, 0, 255))
            traci.vehicle.setSpeed(veh_id, 15)
            sim.log("INFO", f"[{sim_time_now:.1f}] {veh_id} added")

            vehicle_counter += 1

        interval = sim.config.get('step_length', 0.1)
        sim.schedule_event(interval, 'GENERATE_TRAFFIC', {
            'vehicle_counter': vehicle_counter
        }, priority=5)
    except Exception as e:
        sim.log("ERROR", f"Traffic generation error: {e}")

def beacon_generation(sim, data):
    """
    Produces periodic beacon message.
    """
    from packet import Packet
    import random
    car_id = data['car_id']
    if car_id not in sim.cars:
        # Araç silinmiş, event'i işleme!
        return
    car = sim.cars[car_id]
    sim.packet_counter += 1
    beacon_packet = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=car.id,
        destination_id='BROADCAST',
        packet_size=sim.config['Beacon_packet_size'],
        type='BEACON',
        data={'x': car.x, 'y': car.y}
    )
    sim.schedule_event(0.00001, 'TX_BEACON', {'car_id': car.id, 'packet': beacon_packet}, priority=3)

    next_beacon_delay = sim.config['beacon_slot']
    jitter = random.uniform(-next_beacon_delay * 0.05, next_beacon_delay * 0.05)
    final_delay = max(0.001, next_beacon_delay + jitter)
    sim.schedule_event(final_delay, 'BEACON_GENERATION', {'car_id': car.id})

def greedy_test(sim, _data=None):
    """
    After cars have spawned, send one DATA packet from the first
    detected car to the last detected car.  Uses whatever routing
    algorithm is active in configs.yaml.
    """
    cars = list(sim.cars.values())
    if len(cars) < 2 or cars[-1].id not in cars[0].location_table:
        sim.schedule_event(0.2, 'GREEDY_TEST')  # retry in 0.2 seconds
        return

    src, dst = cars[0], cars[-1]
    sim.packet_counter += 1

    pkt = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=src.id,
        destination_id=dst.id,
        packet_size=256,
        type='DATA',
    )
    # start at MAC so we exercise the full stack
    sim.schedule_event(0.0, 'TX_DATA', {'car_id': src.id, 'packet': pkt})
    sim.log('INFO', f"Greedy-test packet {pkt.id}  {src.id} -> {dst.id}")

def ttl_test(sim, _data=None):
    """
    Fire three DATA packets with different TTL settings and print what happens.
      case A  ➜ ttl_hops = 1      (should die at 2nd hop)
      case B  ➜ ttl_hops = 5      (should reach the destination)
      case C  ➜ ttl_time = 0.05 s (should die on the clock even if hops allow)
    The cars must already be discovered by the beacon exchange, so we wait
    until we have ≥ 3 cars and src knows dst’s position.
    """
    from packet import Packet                       # local import to avoid loops

    cars = list(sim.cars.values())
    if len(cars) < 3 or cars[-1].id not in cars[0].location_table:
        # retry a bit later until topology & location-tables are ready
        sim.schedule_event(0.2, 'TTL_TEST')
        return

    src, mid, dst = cars[0], cars[1], cars[2]       # simple 3-hop chain

    # ---- CASE A: hop-TTL = 1 ------------------------------------------------
    sim.packet_counter += 1
    pkt_a = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=src.id,
        destination_id=dst.id,
        packet_size=256,
        type='DATA',
        ttl_hops=1,         # expire after exactly one forward
        ttl_time=None
    )
    sim.schedule_event(0.0, 'TX_DATA', {'car_id': src.id, 'packet': pkt_a})
    sim.log('INFO', f"TTL-A  hops=1   id={pkt_a.id}  {src.id}->{dst.id}")

    # ---- CASE B: hop-TTL = 5 (should succeed) -------------------------------
    sim.packet_counter += 1
    pkt_b = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=src.id,
        destination_id=dst.id,
        packet_size=256,
        type='DATA',
        ttl_hops=5,
        ttl_time=None
    )
    sim.schedule_event(0.01, 'TX_DATA', {'car_id': src.id, 'packet': pkt_b})
    sim.log('INFO', f"TTL-B  hops=5   id={pkt_b.id}  {src.id}->{dst.id}")

    # ---- CASE C: time-TTL = 0.05 s (should expire on the clock) ------------
    sim.packet_counter += 1
    pkt_c = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=src.id,
        destination_id=dst.id,
        packet_size=256,
        type='DATA',
        ttl_hops=None,       # ignore hop limit
        ttl_time=0.05        # 50 ms lifetime
    )
    # delay a little so the lifetime really passes before 2nd hop
    sim.schedule_event(0.1, 'TX_DATA', {'car_id': src.id, 'packet': pkt_c})
    sim.log('INFO', f"TTL-C  time=0.05s id={pkt_c.id}  {src.id}->{dst.id}")


# ─── FLOOD-TEST EVENT ───────────────────────────────────────────────────────
def flood_test(sim, _data=None):
    """
    Create one DATA packet and forward it with simple flooding only.
    * waits until at least two cars are present so src knows a neighbour
    * sets routing_algo: FLOOD through the global config
    * schedules a single TX_DATA event from src
    """
    from packet import Packet

    # need at least a source + one neighbour
    if len(sim.cars) < 2:
        sim.schedule_event(0.5, 'FLOOD_TEST')     # try again in 0.5 s
        return

    src, dst = list(sim.cars.values())[:2]

    # tell NetworkLayer to use pure flooding
    sim.config['routing_algo'] = 'FLOOD'

    sim.packet_counter += 1
    pkt = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=src.id,
        destination_id=dst.id,
        packet_size=128,
        type='DATA',
        ttl_hops=sim.config.get('max_hops', 8),   # honour hop TTL
        ttl_time=None
    )
    sim.schedule_event(0.0, 'TX_DATA',      # immediate TX from src
                       {'car_id': src.id, 'packet': pkt})
    sim.log('INFO', f"FLOOD-TEST pkt {pkt.id} {src.id}->{dst.id} "
                    f"(max_hops={pkt.ttl_hops})")


def retry_carry_forward(sim, data):
    car_id = data['car_id']
    pkt = data['packet']

    car = sim.cars.get(car_id)
    if not car:
        return

    if pkt.id in car.network.received_packet_ids:
        return  # Already delivered or dropped

    print(f"[RETRY] Car {car.id} retrying carry-forward for pkt {pkt.id}")
    forwarded = car.network._greedy_forward(pkt)

    if not forwarded:
        # Still can't forward? Try again later
        #car.network.schedule_carry_retry(pkt, delay=1.0)

        # exponential back-off so we eventually give up
        next_delay = data.get('delay', 1.0) * 2
        if next_delay < 16:  # cap at 16 s
            car.network.schedule_carry_retry(pkt, delay=next_delay)


#-------------- GENERATE EVENT ALERT --------------------

def generate_event_alert(sim, car_id, size_bytes=200):

    print(f"[EVENT] Car {car_id} generating event alert")


    dest_center  = sim.config.get('dest_center')      # e.g., (1850.0, 940.0)
    dest_radius  = float(sim.config.get('dest_radius_m', 150.0))

    if car_id not in sim.cars:
        # car not discovered yet; try again shortly
        sim.schedule_event(0.5, 'GENERATE_ALERT', {'car_id': car_id, 'size_bytes': size_bytes}, priority=3)
        return  
    
    car = sim.cars[car_id]

    sim.packet_counter += 1
    pkt = Packet(
        creation_time=sim.sim_time,
        packet_id=sim.packet_counter,
        source_id=car.id,
        destination_id='BROADCAST',
        packet_size=size_bytes,
        type='EVENT',
        data={
            'src_pos': (car.x, car.y),
            'last_tx_pos': (car.x, car.y),
            'dest_center': dest_center,       # NEW
            'dest_radius_m': dest_radius,     # NEW
            'goal_reached': False             # NEW (we can flip this later)
        }
    )
    # First hop: broadcast immediately

    car.network.received_packet_ids.add(pkt.id)

    sim.events_created.add(pkt.id)
    
    sim.schedule_event(0.01, 'TX_EVENT', {'car_id': car.id, 'packet': pkt}, priority=3)
    sim.schedule_event(10.0, 'GENERATE_ALERT', {'car_id': car_id, 'size_bytes': size_bytes}, priority=3)

# ----------- Crash Monitor Event --------
def monitor_crash_and_alert(sim, _data=None):
    import traci
    if getattr(sim, "_crash_announced", False):

        return
    
    try:
        traci.getConnection("default").simulation.getMinExpectedNumber()

        try:
            colls = traci.simulation.getCollisions() 
            if colls:
                sim._crash_announced = True
                sim.log("INFO", f"{len(colls)} collision(s) @ t={sim.sim_time:.2f} — sending EVENT.")
                generate_event_alert(sim, "crasher1", size_bytes=256)
                return
        except Exception as e:
            sim.log("ERROR", f"COLLISION_MONITOR failed: {e}")
        sim.schedule_event(sim.config.get('step_length', 0.1), "CRASH_MONITOR", priority=2)
        
    except Exception:
        print("TRACI is dead, cannot monitor crash.")
        return 