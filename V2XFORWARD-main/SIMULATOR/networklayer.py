# NetworkLayer.py

"""
Network Layer
Packet reception, broadcast, forwarding, and routing operations are handled here.
Algorithms like flooding and greedy forwarding can be easily added.
"""

import math
from physicallayer import euclidean
from physicallayer import received_power_dbm
import random
from packet import Packet
import copy

def _dist(pos1, pos2):
    """Euclidean distance between two (x, y) positions."""
    return math.hypot(pos1[0] - pos2[0], pos1[1] - pos2[1])

def _clamp(a, lo=0.0, hi=1.0):
    return max(lo, min(hi, a))



class NetworkLayer:
    def __init__(self, car, config, sim):
        """
        :param car: The Car object representing the local vehicle
        :param config: Project settings (dict)
        """
        self.car = car
        self.config = config
        self.sim = sim
        self.received_packet_ids = set()  # Duplicate rejection
        self.carry_queue = []

        # New param
        self.forwarded_packets = set()  # which packets I actually rebroadcasted
        self.cbf_pending = {}  # pkt_id -> (deadline_time)
        

        self.cbf_Tmax = self.config.get("cbf_Tmax", 0.15)  # 150 ms
        self.min_progress_m = self.config.get("min_progress_m", 5.0)
        self.max_event_hops = self.config.get("max_event_hops", 12)
        self.cbf_radius = self.config.get("cbf_radius", 800.0)  # scale for normalization
        self.cbf_wait = {}      # pkt_id -> {"pkt": pkt, "next_delay": 0.5}


    def get_neighbors(self):
        """
        Returns the neighbors (vehicles within communication range)
        """
        return self.car.neighbors

    # New Function

    # Helper Functions for CBF

    def _cbf_predict_new_receivers(self, packet):
        """
        If I broadcast 'packet' now, how many cars would newly receive it
        (i.e., have not yet seen this pkt.id and would be above sensitivity)?
        Uses actual current positions (same as your EVENT path).
        """

        if self.config.get("routing_algorithm") == "CBF_SCF":
            cfg = self.config
            new_cnt = 0
            for car_id, car in self.sim.cars.items():
                if car_id == self.car.id:
                    continue
                dx = self.car.x - car.x
                dy = self.car.y - car.y
                distance = (dx*dx + dy*dy) ** 0.5
                rx_pwr = received_power_dbm(
                    cfg['tx_power_dbm'], distance,
                    cfg['log_distance_exponent'], cfg['reference_distance'],
                    cfg['path_loss_at_reference'],
                    cfg.get('tx_antenna_gain_dbm', 0), cfg.get('rx_antenna_gain_dbm', 0),
                )
                if rx_pwr >= cfg['sensitivity_dbm']:
                    if packet.id not in car.network.received_packet_ids:
                        new_cnt += 1
            return new_cnt
    
        else:
            return

    def _cbf_wait_or_retry(self, pkt, initial=False):
        """
        Put pkt on a CBF waitlist and schedule a retry.
        Exponential-ish backoff with a soft cap to avoid spamming.
        """
        
        if self.config.get("routing_algorithm") == "CBF_SCF":

            ent = self.cbf_wait.get(pkt.id)
            if not ent:
                ent = {"pkt": pkt, "next_delay": 0.5 if initial else 1.0}
                self.cbf_wait[pkt.id] = ent
            delay = ent["next_delay"]
            ent["next_delay"] = min(delay * 5.0, 15.0)  # cap at 8 s
            
            # schedule a retry event for me
            self.sim.schedule_event(delay, "CBF_RETRY", {"car_id": self.car.id, "packet_id": pkt.id}, priority=5)
        
        else:
            return

    def flush_cbf_waitlist(self):
        """
        Called when neighbor set changes (cars move) or by timer.
        Re-evaluate packets on the waitlist; if they now have new receivers,
        schedule the standard CBF backoff again.
        """


        if self.config.get("routing_algorithm") == "CBF_SCF":

            for pkt_id, ent in list(self.cbf_wait.items()):
                pkt = ent["pkt"]
                # still worth trying?
                if pkt.hop_count >= self.max_event_hops:
                    self.cbf_wait.pop(pkt_id, None)
                    continue
                new_cnt = self._cbf_predict_new_receivers(pkt)
                if new_cnt > 0:
                    # Re-run the normal CBF scheduling path from RX side
                    # (use last_tx_pos already in pkt)
                    self._handle_event_packet(pkt)
                    self.cbf_wait.pop(pkt_id, None)
                else:

                # still no one new in range → RESCHEDULE another retry
                    delay = ent["next_delay"]
                    # grow the backoff for the following round (cap it)
                    ent["next_delay"] = min(delay * 2.0, 8.0)  # or 15.0 if you prefer the other cap
                    self.sim.schedule_event(
                        delay, "CBF_RETRY",
                        {"car_id": self.car.id, "packet_id": pkt.id},
                        priority=5
                    )
                    # print(f"[CBF] {self.car.id} will re-check pkt {pkt.id} in {delay:.2f}s (still waiting)")
        else:
            return



    def _handle_event_packet(self, pkt):

        print("------------------ _handle_event_packet called by car", self.car.id ,"for packet id:",pkt.id,  "---------------")


        if self.config.get("routing_algorithm") == "FLOOD_AREA":
            """
            Destination-Area Targeted Flooding (no CBF):
            • Outside the area: rebroadcast immediately only if I am closer to the
                destination center than the previous transmitter (monotonic progress).
            • Inside the area: rebroadcast immediately once (area fill).
            • Hop cap and existing E2E metrics preserved.
            """
            # Safety: hop cap
            if pkt.hop_count >= self.max_event_hops:
                self.sim.event_drops.setdefault(pkt.id, []).append(
                    {"reason": "hop_cap", "t": self.sim.sim_time, "node": self.car.id}
                )
                return

            # Destination area params (already set at generation time)
            dest = pkt.data.get('dest_center')
            R    = pkt.data.get('dest_radius_m')

            # We REQUIRE last_tx_pos (or fallback to origin) to check monotonicity
            last_pos = pkt.data.get('last_tx_pos') or pkt.data.get('origin_pos') or pkt.data.get('src_pos')
            my_pos   = self.car.get_position()

            # If no dest specified, fall back to plain flooding forward (rare)
            if not dest or not R:
                # Plain flood—forward once (no backoff)
                next_hop = pkt.hop_count + 1
                if next_hop > self.max_event_hops:
                    return
                # per-hop latency mark (keep your existing CSV/metrics flow)
                self.sim.cbf_mark_hop_tx(pkt.id, hop=next_hop, tx_node=self.car.id)
                pkt.hop_count = next_hop
                pkt.data['last_tx_pos'] = my_pos
                self.broadcast_packet(pkt)
                return


            d_prev = _dist(last_pos , dest)     # distance from last transmitter to the destination center
            d_me   = _dist(my_pos, dest)       # distance from me to the destination center

            # --- INSIDE AREA: flood within the circle, one-time ---
            if d_me <= R:
                next_hop = pkt.hop_count + 1
                if next_hop > self.max_event_hops:
                    return
                # Record per-hop TX start (re-using cbf_mark_hop_tx for consistency)
                self.sim.cbf_mark_hop_tx(pkt.id, hop=next_hop, tx_node=self.car.id)
                pkt.hop_count = next_hop
                pkt.data['last_tx_pos'] = my_pos
                self.broadcast_packet(pkt)
                return

            # --- OUTSIDE AREA: only rebroadcast if strictly closer than previous TX ---
            min_progress_m = float(self.config.get("min_progress_m", 5.0))
            progress = d_prev - d_me  # positive means closer to destination

            if progress < min_progress_m:
                # Not strictly closer → do not forward (prevents backflow & storms)
                return

            next_hop = pkt.hop_count + 1
            if next_hop > self.max_event_hops:
                return

            # Record per-hop TX start (keep your per-hop CSV)
            self.sim.cbf_mark_hop_tx(pkt.id, hop=next_hop, tx_node=self.car.id)

            # Advance hop, stamp last_tx_pos, and flood
            pkt.hop_count = next_hop
            pkt.data['last_tx_pos'] = my_pos
            self.broadcast_packet(pkt)
        
        elif self.config.get("routing_algorithm") == "CBF_SCF" or self.config.get("routing_algorithm") == "CBF":
                    # TTL/hop guard
            if pkt.hop_count >= self.max_event_hops:
                print("[CBF] Hop count exceeded max hops")

                self.sim.event_drops.setdefault(pkt.id, []).append(
                    {"reason": "hop_cap", "t": self.sim.sim_time, "node": self.car.id}
        )
                return

            dest = pkt.data.get('dest_center')
            R    = pkt.data.get('dest_radius_m')


            if dest and R:
                # -------- Targeted-CBF mode (toward a destination area) --------
                me_pos   = self.car.get_position()
                d_me     = _dist(me_pos, dest)             # my distance to destination
                last_pos = pkt.data.get('last_tx_pos') or pkt.data.get('origin_pos')

                print("R:", R, "d_me:", d_me)

                if not last_pos:
                    print("[CBF] No last_tx_pos or origin_pos in pkt data")
                    return
                d_prev   = _dist(last_pos, dest)           # previous hop’s distance

                # If already inside the area, either stop or "fill" the area
                if d_me <= R:

                    print(f"[CBF] {self.car.id} inside destination area for pkt {pkt.id}")
                    # return

                    # switch to area fill using your existing logic
                    ref_pos = last_pos
                    d_from_ref = _dist(me_pos, ref_pos)
                    if d_from_ref < self.min_progress_m:
                        self._cbf_wait_or_retry(pkt, initial=True)
                        return
                    progress_norm = _clamp(d_from_ref / max(self.cbf_radius, 1.0))
                    backoff = self.cbf_Tmax * (1.0 - progress_norm)

                    fire_at = self.sim.sim_time + backoff
                    self.cbf_pending[pkt.id] = fire_at
                    self.cbf_rx_hop = getattr(self, "cbf_rx_hop", {})
                    self.cbf_rx_hop[pkt.id] = pkt.hop_count
                    self.sim.schedule_event(backoff, 'EVENT_REBROADCAST',
                                            {'car_id': self.car.id, 'packet': pkt}, priority=4)
                    return

                # Outside the area → require positive progress toward dest
                progress_toward = d_prev - d_me  # meters gained toward the destination
                if progress_toward < self.min_progress_m:
                    # not enough toward-destination progress; wait for mobility / retry
                    self._cbf_wait_or_retry(pkt, initial=True)
                    return

                # Normalize "goodness" by a toward-dest radius (reuse cbf_radius or add a new param)
                progress_norm = _clamp(progress_toward / max(self.cbf_radius, 1.0))
                # add small random jitter (±j ms), clipped by Tmin
                j_ms   = self.config.get("cbf_jitter_ms", 1.0)  # e.g., 1 ms
                Tmin   = getattr(self, "cbf_Tmin", 0.002)       # keep your floor if you use one
                backoff = max(Tmin, self.cbf_Tmax * (1.0 - progress_norm) + random.uniform(-j_ms/1000.0, j_ms/1000.0))


                fire_at = self.sim.sim_time + backoff
                self.cbf_pending[pkt.id] = fire_at
                self.cbf_rx_hop = getattr(self, "cbf_rx_hop", {})
                self.cbf_rx_hop[pkt.id] = pkt.hop_count
                self.sim.schedule_event(backoff, 'EVENT_REBROADCAST',
                                        {'car_id': self.car.id, 'packet': pkt}, priority=4)
                return




            # -------- Fallback: outward CBF (unchanged) --------

            ref_pos = pkt.data.get("last_tx_pos") or pkt.data.get("origin_pos")
            print("ref_pos:", ref_pos)
            if not ref_pos:
                return

            me = self.car.get_position()
            d_me = _dist(me, ref_pos)

            # Outward-progress filter (distance-based suppression)
            if d_me < self.min_progress_m:
                print(f"[CBF] {self.car.id} defers pkt {pkt.id} (d_me={d_me:.1f} < min_progress={self.min_progress_m}) - will retry")
                print("Cars seen by car ", self.car.id, ":", self.sim.cars.keys())
                # Not enough outward progress yet — wait for mobility
                self._cbf_wait_or_retry(pkt, initial=True)  
                return

            # Distance-normalized "goodness" (best → larger progress_norm)
            progress_norm = _clamp(d_me / max(self.cbf_radius, 1.0))
            backoff = self.cbf_Tmax * (1.0 - progress_norm)  # best waits least


            # Schedule a local rebroadcast attempt after backoff
            fire_at = self.sim.sim_time + backoff
            self.cbf_pending[pkt.id] = fire_at

            self.cbf_rx_hop = getattr(self, "cbf_rx_hop", {})
            self.cbf_rx_hop[pkt.id] = pkt.hop_count  # freeze hop at RX for this contention round

            # We schedule a timer; if we overhear the same pkt before my timer → suppression
            self.sim.schedule_event(backoff, 'EVENT_REBROADCAST', {'car_id': self.car.id, 'packet': pkt}, priority=4)


    def _cbf_rebroadcast_timer(self, pkt):


        print("------------------ _cbf_rebroadcast_timer called ---------------")

        # If I already forwarded or my timer is stale/canceled, stop
        if pkt.id in self.forwarded_packets:

            return

        fire_at = self.cbf_pending.get(pkt.id)
        if fire_at is None:
            return
        remain = fire_at - self.sim.sim_time
        if remain > 1e-6:
            # not time yet; reschedule precisely for the remaining time
            self.sim.schedule_event(remain, 'EVENT_REBROADCAST', {'car_id': self.car.id, 'packet': pkt}, priority=4)
            return
    

        #per hop suppression: if my hop is no longer the same as at RX time, I lose
        rx_hop = getattr(self, "cbf_rx_hop", {}).get(pkt.id, pkt.hop_count)
        forwarder = self.sim.event_forwarders_hop.get((pkt.id, rx_hop))
        if forwarder is not None and forwarder != self.car.id:
            self.cbf_pending.pop(pkt.id, None)
            print(f"[CBF] {self.car.id} suppressed for pkt {pkt.id} at t={self.sim.sim_time:.3f} (by {forwarder})")
            return

        # --- we are the winner for this hop ---
        self.sim.event_forwarders_hop[(pkt.id, rx_hop)] = self.car.id

        print(f"[CBF] {self.car.id} won rebroadcast contention for pkt {pkt.id} at hop {pkt.hop_count} t={self.sim.sim_time:.3f}")

        # If this TX would not reach anyone new, don't waste the hop; wait.
        new_cnt = self._cbf_predict_new_receivers(pkt)
        if new_cnt == 0:
            # clear pending; put on waitlist and retry later
            self.cbf_pending.pop(pkt.id, None)
            print(f"[CBF] {self.car.id} defers pkt {pkt.id} (0 new receivers now) - will retry")
            self._cbf_wait_or_retry(pkt, initial=True)
            return        

        # Re-check TTL
        if pkt.hop_count >= self.max_event_hops:
            return


        # hop++, mark, clear, send
        pkt.hop_count += 1

        # --- METRIC: per-hop latency mark (rebroadcast start time for next_hop) ---
        self.sim.cbf_mark_hop_tx(pkt.id, hop=pkt.hop_count, tx_node=self.car.id)

        
        if pkt.hop_count > self.max_event_hops:
            print(f"[CBF] drop: hop cap reached ({pkt.hop_count}>{self.max_event_hops}) for pkt {pkt.id}")
            self.cbf_pending.pop(pkt.id, None)
            return

        self.forwarded_packets.add(pkt.id)
        self.cbf_pending.pop(pkt.id, None)

        # set the new last-tx position
        pkt.data['last_tx_pos'] = self.car.get_position()

        # whichever you use in your codebase:
        self.broadcast_packet(pkt)
        # or: self.car.phy.transmit(pkt, self.sim.sim_time)

        print(f"[CBF] {self.car.id} rebroadcast pkt {pkt.id} at hop {pkt.hop_count} t={self.sim.sim_time:.3f}")

        # # I win → increment hop and broadcast to all neighbors
        # pkt.hop_count += 1
        # self.forwarded_packets.add(pkt.id)
        # self.cbf_pending.pop(pkt.id, None)  # clear pending timer
        # # remember who forwarded (for suppression by others)
        # self.sim.event_forwarders[pkt.id] = self.car.id

        # # Rebroadcast using the NetworkLayer fan-out (same pkt id is kept)
        # self.broadcast_packet(pkt)
        # print(f"[CBF] {self.car.id} rebroadcast pkt {pkt.id} at hop {pkt.hop_count} t={self.sim.sim_time:.3f}")

    def receive_packet(self, packet):
        """
        After receiving the packet, perform duplicate check and process accordingly.
        """

        if packet.type == "EVENT":
            print("EVENT type packet is received by car ", self.car.id)        


        # There methods for the prevenet broadcast storm
        if packet.id in self.received_packet_ids:
            # already processed this packet before, ignore!
            print("------------------ receive_packet called: duplicate packet ---------------")
            return

        if packet.type == "EVENT" and packet.hop_count >= self.max_event_hops:
 
            return

        self.received_packet_ids.add(packet.id)

        if packet.type == "EVENT":
            s = self.sim.event_reach.setdefault(packet.id, set())
            s.add(self.car.id)
            # track max hop seen
            self.sim.event_hops[packet.id] = max(self.sim.event_hops.get(packet.id, 0), packet.hop_count)


            # --- E2E: per-receiver first RX time ---
            pkt_map = self.sim.e2e_first_rx.setdefault(packet.id, {})
            if self.car.id not in pkt_map:
                pkt_map[self.car.id] = self.sim.sim_time

            # --- E2E: Time-to-Area (first time any node is inside the target area) ---
            dest = packet.data.get('dest_center')
            R    = packet.data.get('dest_radius_m')
            if dest and R and packet.id not in self.sim.e2e_area_first:
                me_x, me_y = self.car.get_position()
                # tiny local helper if you don't already have one here:

                d_me = _dist((me_x, me_y), dest)
                if d_me <= R:
                    t0 = self.sim.e2e_src_tx_time.get(packet.id, packet.creation_time)
                    tta = self.sim.sim_time - t0
                    self.sim.e2e_area_first[packet.id] = {
                        "time": tta,
                        "node": self.car.id,
                        "hop": packet.hop_count    # hop that *delivered* the packet inside
                    }
                    print(f"[E2E] pkt {packet.id} reached AREA: TTA={tta*1000:.2f} ms via {self.car.id} (hop {packet.hop_count})")
                    self.sim.e2e_rows.append({
                        "packet_id": packet.id,
                        "metric": "time_to_area_s",
                        "value": f"{tta:.6f}",
                        "node": self.car.id,
                        "hop_enter": packet.hop_count
                    })




        # Action based on packet type: BEACON, EVENT, DATA, etc
        if packet.type == "BEACON":
            
            sender_id = packet.source_id
            pos = (packet.data.get("x"), packet.data.get("y"))
            self.car.location_table[sender_id] = pos

            return

        elif packet.type == "EVENT":
            print("[EVENT]------------------ EVENT packet received ---------------]")
            self._handle_event_packet(packet)
        else:
            return
            # # DATA
            # self.forward_packet(packet)

        

    def _greedy_forward(self, pkt):
        # Lookup destination position from local table
        dst_pos = self.car.location_table.get(pkt.destination_id)


        if dst_pos is None:
        # keep the packet until we learn the destination’s position
            if pkt not in self.carry_queue:
                print(f"[SCF] {pkt.id} stored on {self.car.id} (dest position unknown)")
                self.carry_queue.append(pkt)
                self.schedule_carry_retry(pkt)
            return False


        # Find the neighbor that hasn't seen this packet and is closest to the destination
        best = min(
            (
                nbr for nbr in self.get_neighbors()
                if pkt.id not in nbr.network.received_packet_ids
            ),
            key=lambda n: _dist(n.get_position(), dst_pos),
            default=None
        )

        if best is None:
            if pkt not in self.carry_queue:
                print(f"[SCF] {pkt.id} stored on {self.car.id}")
                self.carry_queue.append(pkt)
                self.schedule_carry_retry(pkt)
            return False

        # Forward the packet to the best neighbor

        if pkt in self.carry_queue:
            self.carry_queue.remove(pkt)
        print(f"[SCF] {pkt.id}: {self.car.id} -> {best.id}")
        
        # best.network.receive_packet(pkt)

        # Calculate delay (transmission, forwarding, etc.)
        data_rate = self.config.get("data_rate_bps", 6000000)
        transmission_time = (pkt.packet_size * 8) / data_rate
        phy_overhead = self.config.get("phy_overhead_time", 0.0)
        forwarding_delay = self.config.get("forwarding_delay", 0.001)
        jitter_max = 0.1 * transmission_time
        total_delay = transmission_time + phy_overhead + forwarding_delay + random.uniform(0, jitter_max)

        self.sim.schedule_event(
            total_delay,
            "RECEIVE_PACKET",
            {"car_id": best.id, "packet": pkt}
)
        return True

    def flush_carry_queue(self):
        """
        Try to forward everything that is currently stored.
        Called when neighbour set changes.
        """
        for pkt in self.carry_queue[:]:          # iterate over a copy
            if self._greedy_forward(pkt):        # pops on success
                print(f"[SCF] {self.car.id} flushed pkt {pkt.id}")


    def schedule_carry_retry(self, pkt, delay=1.0):
        """Schedules a retry for a carried packet."""
        self.sim.schedule_event(delay, "RETRY_CARRY_FORWARD", {
            'car_id': self.car.id,
            'packet': pkt
        })
        print(f"[RETRY] Checking for retry of pkt {pkt.id} from car {self.car.id}")

        # rename the old flooding code so we can still call it
    def _flood_forward(self, packet):
        packet.hop_count += 1
        max_hops = self.config.get("max_hops", 10)
        if packet.hop_count > max_hops:
            print(f"[NET] {packet.id} dropped – max_hops reached")
            return
        for nbr in self.get_neighbors():
            if packet.id in nbr.network.received_packet_ids:
                continue

            # nbr.network.receive_packet(packet)

            # Calculate delay (transmission, forwarding, etc.)
            data_rate = self.config.get("data_rate_bps", 6000000)
            transmission_time = (packet.packet_size * 8) / data_rate
            phy_overhead = self.config.get("phy_overhead_time", 0.0)
            forwarding_delay = self.config.get("forwarding_delay", 0.001)
            jitter_max = 0.1 * transmission_time
            total_delay = transmission_time + phy_overhead + forwarding_delay + random.uniform(0, jitter_max)

            self.sim.schedule_event(
                total_delay,
                "RECEIVE_PACKET",
                {"car_id": nbr.id, "packet": packet}
)

    def forward_packet(self, pkt):
        # Increment the hop count
        pkt.hop_count += 1

        max_hops = self.config.get("max_hops", 10)  # Read from config

        if pkt.hop_count > max_hops:
            print(f"[NET] Packet {pkt.id} dropped – max_hops reached ({pkt.hop_count})")
            return  # Drop packet

        # Increment the forwarding attempt counter
        self.sim.total_forwarding_attempts += 1

        # --- LOG THE FORWARDING EVENT ---
        if hasattr(self.sim, "forwarding_log"):
            self.sim.forwarding_log.append({
                "time": self.sim.sim_time,
                "packet_id": pkt.id,
                "current_node": self.car.id,
                "hop_count": pkt.hop_count,
                "source_id": pkt.source_id,
                "destination_id": pkt.destination_id,
                "packet_type": pkt.type,
                "x": self.car.x,
                "y": self.car.y
            })
        # --- END LOGGING ---


        #now = self.car.event_queue.sim_time  # current sim clock
        now = self.sim.sim_time
        #if not (self._ttl_hops_ok(pkt) and self._ttl_time_ok(pkt, now)):
        #    print(f"[NET] {pkt.id} dropped — TTL expired")
        #    return

        #if not pkt.ttl_alive(now, self.config):
        #    return  # dead, stop right here

        if self._greedy_forward(pkt):
            print(f"[NET] {pkt.id} greedy-forwarded at hop {pkt.hop_count}")

    def broadcast_packet(self, packet):
        """
        Sends the packet to all neighbors within communication range (according to propagation model).
        Only neighbors who would physically receive the packet (power >= sensitivity) will get it.
        """

        config = self.config  # Or pass it as needed


        print("Car with id ", self.car.id, " is broadcasting a packet of type ", packet.type, "Its neighbors are:", [n.id for n in self.get_neighbors()])

        if packet.type == "EVENT":
            print("EVENT type packet is broadcasting by car ", self.car.id)

            # --- CHANNEL OVERHEAD METRIC (EVENT only) ---
            # sim time is the current scheduler time; hop_count already set by the caller
            self.sim.event_tx_counts[packet.id] += 1
            self.sim.event_tx_rows.append({
                "time": f"{self.sim.sim_time:.6f}",
                "packet_id": packet.id,
                "tx_node": self.car.id,
                "hop": packet.hop_count,
            })



        if packet.type in ("BEACON", "EVENT"):
            # deliver to all cars using true positions
            for car_id, car in self.sim.cars.items():
                if car_id == self.car.id:
                    continue
                dx = self.car.x - car.x
                dy = self.car.y - car.y
                distance = (dx**2 + dy**2) ** 0.5
                rx_pwr = received_power_dbm(
                    config['tx_power_dbm'], distance,
                    config['log_distance_exponent'], config['reference_distance'],
                    config['path_loss_at_reference'],
                    config.get('tx_antenna_gain_dbm', 0),
                    config.get('rx_antenna_gain_dbm', 0),
                )
                data_rate = config.get("data_rate_bps", 6000000)
                transmission_time = (packet.packet_size * 8) / data_rate
                phy_overhead = config.get("phy_overhead_time", 0.0)
                forwarding_delay = config.get("forwarding_delay", 0.001)
                jitter_max = 0.1 * transmission_time
                total_delay = transmission_time + phy_overhead + forwarding_delay + random.uniform(0, jitter_max)

                if rx_pwr >= config['sensitivity_dbm']:
                    self.sim.schedule_event(
                        total_delay, "RECEIVE_PACKET",
                        {"car_id": car.id, "packet": packet}
                    )
        

        # Other packets: use neighbor list (location_table-based)
        else:
            for neighbor in self.get_neighbors():
                # Use last-known position (from BEACONs) for power calc
                # You may want to use current position if you prefer, but "realistic" means location_table here
                pos = self.car.location_table.get(neighbor.id)
                if pos is None:
                    continue
                dx = self.car.x - pos[0]
                dy = self.car.y - pos[1]
                distance = (dx ** 2 + dy ** 2) ** 0.5
                rx_pwr = received_power_dbm(
                    config['tx_power_dbm'],
                    distance,
                    config['log_distance_exponent'],
                    config['reference_distance'],
                    config['path_loss_at_reference'],
                    config.get('tx_antenna_gain_dbm', 0),
                    config.get('rx_antenna_gain_dbm', 0),
                )

                data_rate = config.get("data_rate_bps", 6000000)
                transmission_time = (packet.packet_size * 8) / data_rate
                phy_overhead = config.get("phy_overhead_time", 0.0)
                forwarding_delay = config.get("forwarding_delay", 0.001)
                jitter_max = 0.1 * transmission_time
                total_delay = transmission_time + phy_overhead + forwarding_delay + random.uniform(0, jitter_max)

                if rx_pwr >= config['sensitivity_dbm']:
                    self.sim.schedule_event(
                        total_delay,
                        "RECEIVE_PACKET",
                        {"car_id": neighbor.id, "packet": packet}
                    )
            # else: drop packet, neighbor does not recieve it

    def _ttl_hops_ok(self, pkt):
        pkt.ttl_hops = (pkt.ttl_hops
                        if pkt.ttl_hops is not None
                        else self.config.get("default_ttl_hops", 8)) - 1
        return pkt.ttl_hops >= 0  # True -> still alive

    def _ttl_time_ok(self, pkt, now):
        ttl = pkt.ttl_time if pkt.ttl_time is not None \
            else self.config.get("default_ttl_time")
        return ttl is None or (now - pkt.creation_time) <= ttl

    def __repr__(self):
        return f"NetworkLayer(car_id={self.car.id})"
