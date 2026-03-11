# MACLayer.py

"""
MAC (Medium Access Control) Layer
 - Listens to the channel before transmitting (listen-before-talk)
 - If the channel is busy, performs backoff and retries (slot-time/contention window)
 - If the channel is clear, forwards the packet to the PHY layer for transmission
"""

import random
from events import Event

class MACLayer:
    def __init__(self, car, config):
        """
        :param car: The vehicle object (Car) using the MAC
        :param config: Project settings (dict)
        """
        self.car = car
        self.config = config
        # MAC parametreleri (config'den alınır)
        self.sensitivity_dbm = config['sensitivity_dbm']
        self.slot_time = config['slot_time']
        self.cw_min = config['cw_min']
        self.cw_max = config['cw_max']
        self.max_retransmissions = config.get('max_retransmissions', 4)
        self.cw = self.cw_min
        self.retransmit_count = {}  # {packet_id: deneme_sayısı}

    def can_transmit(self, current_time):
        """
        Is there a transmission on the channel at its own position (dBm)? If it's below the threshold, transmission is allowed.
        """
        sensed_power = self.car.phy.sense_channel(current_time)
        busy = sensed_power > self.sensitivity_dbm
        # print(f"[MAC] {self.car.id} senses {sensed_power:.1f} dBm at {current_time:.6f} (busy={busy}, sens={self.sensitivity_dbm})")
        return not busy

    def schedule_retry(self, packet, current_time):
        """
        If the channel is busy, perform backoff and retry.
        """
        slots = random.randint(0, self.cw)
        backoff = slots * self.slot_time
        retry_time = current_time + backoff
        # print(f"[MAC] {self.car.id} backoff {slots} slots ({backoff:.6f}s) at {current_time:.3f} (CW={self.cw})")
        self.car.event_queue.push(Event(retry_time, "TX_BEACON", {"car_id": self.car.id, "packet": packet}))
        # Not: Burada doğrudan tekrar TX_BEACON event’i ekliyoruz!

    def attempt_transmission(self, packet, current_time):
        """
        If the channel is available, forwards to PHY; otherwise, schedules a backoff.
        """
        if self.can_transmit(current_time):
            self.car.phy.transmit(packet, current_time)
            # print(f"[MAC] {self.car.id} transmitted packet {packet.id} at {current_time:.6f}")

            # --- CHANNEL OVERHEAD METRIC (EVENTS only) ---
            # MACLayer doesn’t hold a direct sim ref, but NetworkLayer does:
            # sim = getattr(getattr(self.car, "network", None), "sim", None)
            # if sim and packet.type == "EVENT":
            #     sim.event_tx_counts[packet.id] += 1
            #     # hop is maintained by NetworkLayer; we log current seen value
            #     sim.event_tx_rows.append({
            #         "time": f"{current_time:.6f}",
            #         "packet_id": packet.id,
            #         "tx_node": self.car.id,
            #         "hop": packet.hop_count,
            #     })
            # ---------------------------------------------


            self.cw = self.cw_min
            self.retransmit_count[packet.id] = 0
        else:
            # Collision or busy channel, perform backoff and retry
            # print(f"[DEBUG] There is a collusion")
            packet_id = packet.id
            self.retransmit_count[packet_id] = self.retransmit_count.get(packet_id, 0) + 1
            if self.retransmit_count[packet_id] > self.max_retransmissions:
                # print(f"[MAC] {self.car.id} dropped packet {packet_id} after {self.max_retransmissions} retries")

                self.car.sim.event_drops.setdefault(packet_id, []).append(
                    {"reason": "mac_max_retries", "t": current_time, "node": self.car.id}
    )
                self.cw = self.cw_min
                self.retransmit_count[packet_id] = 0
                return
            self.cw = min(self.cw * 2, self.cw_max)
            self.schedule_retry(packet, current_time)
