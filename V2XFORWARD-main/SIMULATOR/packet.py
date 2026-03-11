# Packet.py
"""
Packet: The common structure for all data units transmitted in the network.
Supports different types of packets (BEACON, EVENT, EMERGENCY, DATA, etc.).
Includes hop count, source, destination, payload, and other metadata.
"""

class Packet:
    def __init__(self, creation_time, packet_id, source_id, destination_id,
                 packet_size, type='BEACON', data=None,
                 hop_count=0, original_source_id=None, dest_area=None, ttl_hops=None, ttl_time=None):
        """
        :param creation_time: Simulation time when the packet was created
        :param packet_id: Globally unique packet ID
        :param source_id: ID of the vehicle that generated the packet
        :param destination_id: Packet's destination (or 'BROADCAST')
        :param packet_size: Size of the packet in bytes
        :param type: Packet type (BEACON, EVENT, EMERGENCY, DATA, etc.)
        :param data: Payload/metadata specific to the packet (as a dict)
        :param hop_count: Number of hops the packet has passed through so far (default is 0)
        :param original_source_id: (Optional) The vehicle where the packet originally originated
        :param dest_area: (Optional) Target area for event-based routing

        """
        self.creation_time = creation_time
        self.id = packet_id
        self.source_id = source_id
        self.destination_id = destination_id
        self.packet_size = packet_size
        self.type = type
        self.data = data if data is not None else {}
        self.hop_count = hop_count
        self.original_source_id = original_source_id if original_source_id else source_id
        self.dest_area = dest_area
        self.ttl_hops = None #ttl_hops  # e.g. 10
        self.ttl_time = None #ttl_time # e.g. 2.0 s


    def __repr__(self):
        return (f"Packet(id={self.id}, src={self.source_id}, dst={self.destination_id}, "
                f"type={self.type}, hops={self.hop_count}, size={self.packet_size})")



"""
    def ttl_alive(self, now, cfg):
        if self.ttl_hops is None:
            self.ttl_hops = cfg.get("default_ttl_hops", 8)
        self.ttl_hops -= 1
        if self.ttl_hops < 0:
            return False

        ttl_t = self.ttl_time if self.ttl_time is not None \
            else cfg.get("default_ttl_time")
        return ttl_t is None or (now - self.creation_time) <= ttl_t
"""