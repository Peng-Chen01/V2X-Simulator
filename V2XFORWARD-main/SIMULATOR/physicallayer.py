# PhysicalLayer.py

"""
PHYLayer: The physical layer of each vehicle, responsible for transmission and sensing operations

Channel: A shared medium used by all vehicles, managing active transmissions and noise
"""

import math

def euclidean(pos1, pos2):
    return math.hypot(pos1[0] - pos2[0], pos1[1] - pos2[1])

def received_power_dbm(tx_power_dbm, distance, log_distance_exponent, reference_distance, path_loss_at_reference, tx_ant_gain, rx_ant_gain):
    if distance < reference_distance:
        distance = reference_distance
    path_loss_db = path_loss_at_reference + 10 * log_distance_exponent * math.log10(distance / reference_distance)
    return tx_power_dbm + tx_ant_gain + rx_ant_gain - path_loss_db

class Channel:
    """
    Shared channel object: All PHYLayers share this object.
    Who is transmitting on the channel, for how long, and what is the noise level?
    """
    def __init__(self, noise_dbm=-100.0):
        self.transmitting_cars = []  # [(car, tx_end_time), ...]
        self.noise_dbm = noise_dbm

    def occupy(self, car, now, duration):
        """A vehicle occupies the channel for the specified 'duration'."""
        self.transmitting_cars.append((car, now + duration))

    def update(self, now):
        """Removes expired transmissions whose time has come."""
        self.transmitting_cars = [(car, end_time) for car, end_time in self.transmitting_cars if end_time > now]

    def is_busy(self, car, now, car_position, config):
        """
        At the given vehicle's position, how strong is the current transmission on the channel? (Returns the strongest transmission.)
        """
        sensed_power = self.noise_dbm
        for tx_car, end_time in self.transmitting_cars:
            if tx_car == car or end_time <= now:
                continue
            dist = euclidean(tx_car.get_position(), car_position)
            rx_pwr = received_power_dbm(
                config['tx_power_dbm'], dist,
                config['log_distance_exponent'], config['reference_distance'],
                config['path_loss_at_reference'],
                config.get('tx_antenna_gain_dbm', 0), config.get('rx_antenna_gain_dbm', 0)
            )
            if rx_pwr > sensed_power:
                sensed_power = rx_pwr
        return sensed_power  # dBm cinsinden

    def get_other_active_transmitters(self, now, observer_car):
        self.update(now)
        return [car.id for car, _ in self.transmitting_cars if car != observer_car]

class PHYLayer:
    """
    Physical layer class to be assigned to each vehicle.
    Monitors channel status and initiates transmissions.
    """
    def __init__(self, car, config, channel):
        self.car = car
        self.channel = channel
        self.config = config
        # The transmission duration of each packet can be defined here if needed.
        self.tx_duration = config.get('phy_overhead_time')

    def sense_channel(self, current_time):
        self.channel.update(current_time)
        power = self.channel.is_busy(self.car, current_time, self.car.get_position(), self.config)
        # print(f"[DEBUG] {self.car.id} senses {power:.1f} dBm at {current_time:.6f} (active_tx={len(self.channel.transmitting_cars)})")
        active_ids = self.channel.get_other_active_transmitters(current_time, self.car)
        print(f"[DEBUG] {self.car.id} senses {power:.1f} dBm at {current_time:.6f} (active_tx={len(active_ids)}; ids={active_ids})")
        return power


    def transmit(self, packet, current_time):
        """
        Occupies the channel and initiates a network broadcast.
        """
        duration = self.tx_duration
        self.channel.occupy(self.car, current_time, duration)
        # print(f"[PHY] {self.car.id} occupies channel at {current_time:.6f} for {duration:.6f}s")
        # The broadcast operation will be handled at the network layer.
        self.car.network.broadcast_packet(packet)


