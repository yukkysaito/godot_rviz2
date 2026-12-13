"""Emit a Godot ConfigFile for a rootless Android Ethernet subscriber."""
from ipaddress import IPv4Address
import sys
import os
import json

def profile(ip, domain, peer="", *, partial=False, full=False, radius=120,
            cloud="/perception/obstacle_segmentation/pointcloud"):
    if not 10 <= radius <= 500:
        raise ValueError("Partial map radius must be between 10 and 500 metres")
    if partial and full:
        raise ValueError("Choose either partial or full map reception")
    address = IPv4Address(ip)
    domain = int(domain)
    discovery = ""
    if not 0 <= domain <= 232:
        raise ValueError("Invalid ROS domain")
    for value in [address] + ([IPv4Address(peer)] if peer else []):
        if value.is_multicast or value.is_loopback or value.is_unspecified or value.is_reserved:
            raise ValueError(f"Not a unicast LAN address: {value}")
    if peer:
        if address == IPv4Address(peer):
            raise ValueError("ECU and tablet must have distinct addresses")
        discovery = ("<ParticipantIndex>auto</ParticipantIndex>"
                     f"<Peers><Peer address='{peer}'/></Peers>")
    xml = (f"<CycloneDDS><Domain><General><Interfaces><NetworkInterface address='{address}'/></Interfaces>"
           "<AllowMulticast>default</AllowMulticast><MaxMessageSize>1400B</MaxMessageSize></General>"
           f"<Discovery>{discovery}</Discovery><Internal><SocketReceiveBufferSize max='10MB'/>"
           "<Watermarks><WhcHigh>500kB</WhcHigh></Watermarks></Internal></Domain></CycloneDDS>")
    return (f'[ros]\ndomain={domain}\ntopic="/planning/trajectory"\n'
            f'partial_map={json.dumps(partial)}\npointcloud_map={json.dumps(full)}\n'
            f'partial_map_radius={radius}\ncloud={json.dumps(cloud)}\nxml="{xml}"')

if __name__ == "__main__":
    print(profile(*sys.argv[1:], partial=os.getenv("PARTIAL_MAP") == "true",
                  radius=float(os.getenv("PARTIAL_MAP_RADIUS", "120")),
                  full=os.getenv("POINTCLOUD_MAP") == "true",
                  cloud=os.getenv("CLOUD_TOPIC", "/perception/obstacle_segmentation/pointcloud")))
