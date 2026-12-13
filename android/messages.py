"""Generate final, unkeyed DDS structures for the selected Humble .msg subset."""
from pathlib import Path
import sys

root = Path(sys.argv[1])
primitives = dict(float64='double', float32='float', int32='long',
                  uint32='unsigned long', uint8='octet', bool='boolean', string='string')
known = {}

def generate(name):
    if name in primitives:
        return primitives[name]
    if name in known:
        return known[name]
    pkg, msg = name.split('/')
    base = root if pkg.startswith('autoware_') else Path('/opt/ros/humble/share')
    fields = []
    for line in (base / pkg / 'msg' / (msg + '.msg')).read_text().splitlines():
        line = line.partition('#')[0].strip()
        if not line or '=' in line:
            continue
        token, field = line.split()[:2]
        raw = token.removesuffix('[]')
        if '/' not in raw and raw not in primitives:
            raw = pkg + '/' + raw
        kind = generate(raw)
        if token.endswith('[]'):
            kind = f'sequence<{kind}>'
        fields.append(f'  {kind} {field};')
    print(f'module {pkg} {{ module msg {{ module dds_ {{ @final struct {msg}_ {{')
    print(*fields, sep='\n')
    print('}; }; }; };')
    known[name] = f'::{pkg}::msg::dds_::{msg}_'
    return known[name]

for topic in ['std_msgs/String', 'autoware_planning_msgs/Trajectory',
              'autoware_vehicle_msgs/VelocityReport', 'sensor_msgs/PointCloud2']:
    generate(topic)
