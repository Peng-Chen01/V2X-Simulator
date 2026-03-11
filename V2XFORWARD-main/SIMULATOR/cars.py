# Cars.py

from physicallayer import received_power_dbm


"""
Car (Vehicle) object: Represents each vehicle, its position, neighbors, and references to upper layers.
Each vehicle has its own MAC/PHY/NetworkLayer objects and manages its own packet queue.
"""

class Car:
    def __init__(self, car_id, x, y, config, event_queue):
        """
        :param car_id: Vehicle ID (should match in both SUMO and the simulation)
        :param x: Initial x position
        :param y: Initial y position
        :param config: Project settings (dict)
        :param event_queue: Global event queue (for event scheduling)

        """
        self.id = car_id
        self.x = x
        self.y = y
        self.config = config
        self.event_queue = event_queue

        # Its own buffer and auxiliary data structures.
        self.last_beacon_time = 0.0
        self.packet_queue = []          # Packets waiting to be sent.
        self.location_table = {}        # Positions of other vehicles (updated via beacons)
        self.received_packets = set()   # Received packet IDs (to prevent duplicated flooding)

        # List of neighboring vehicles (updated at each simulation step)
        self.neighbors = []

        # Layer references (to be assigned at run-time)
        self.mac = None
        self.phy = None
        self.network = None

    def update_position(self, new_x, new_y):
        """Update vehicle position (retrieved from SUMO)"""
        self.x = new_x
        self.y = new_y

    def get_position(self):
        """Returns the current position as a tuple."""
        return (self.x, self.y)

    def set_neighbors(self, all_cars, config):
        """
        Updates this car's neighbor list based on received power and BEACON-based awareness.

        :param all_cars (dict or list): All vehicles in the simulation 
        :param config (dict): Simulator and radio configuration parameters, must include:
            - tx_power_dbm
            - sensitivity_dbm
            - log_distance_exponent
            - reference_distance
            - path_loss_at_reference
            - tx_antenna_gain_dbm (optional)
            - rx_antenna_gain_dbm (optional)

        """
        self.neighbors = []
        for car_id, pos in self.location_table.items():
            if car_id == self.id:
                continue  

            car = all_cars.get(car_id)
            if car is None:
                continue  # Vehicle may have left the simulation

            # Calculate distance from self to last known position of this car
            dx = self.x - pos[0]
            dy = self.y - pos[1]
            distance = (dx ** 2 + dy ** 2) ** 0.5

            # Calculate expected received power using the propagation model
            rx_pwr = received_power_dbm(
                config['tx_power_dbm'],
                distance,
                config['log_distance_exponent'],
                config['reference_distance'],
                config['path_loss_at_reference'],
                config.get('tx_antenna_gain_dbm', 0),
                config.get('rx_antenna_gain_dbm', 0),
            )

            # Only include as neighbor if above radio sensitivity threshold
            if rx_pwr >= config['sensitivity_dbm']:
                self.neighbors.append(car)

        if self.network:
            self.network.flush_carry_queue()
            self.network.flush_cbf_waitlist()

    def create_beacon_packet(self, current_time, packet_id):
        """
        Generates a beacon packet containing its own position and ID.
        """
        from packet import Packet  
        return Packet(
            creation_time=current_time,
            packet_id=packet_id,
            source_id=self.id,
            destination_id="BROADCAST",
            packet_size=self.config.get("Beacon_packet_size", 64),
            type="BEACON",
            data={"x": self.x, "y": self.y}
        )

    def __repr__(self):
        return f"Car(id={self.id}, x={self.x:.1f}, y={self.y:.1f}, neighbors={len(self.neighbors)})"


