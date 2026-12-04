#!/usr/bin/env python3
"""
Send the custom NODE_SERVICE (id 11070) MAVLink message to an ArduCopter
vehicle running the SWARM DROP flight mode (mode 29).

Python bindings with NODE_SERVICE must be generated from the modified
ardupilotmega.xml first (run once):

  PM=$(python3 -c "import pymavlink,os;print(os.path.dirname(pymavlink.__file__))")
  python3 -m pymavlink.tools.mavgen --lang=Python --wire-protocol=2.0 \
      --output=$PM/dialects/v20/ardupilotmega.py \
      modules/mavlink/message_definitions/v1.0/ardupilotmega.xml

Examples:
  # node 0 tells the vehicle to go to a point, 20 m above home
  ./send_node_service.py --connect udpout:127.0.0.1:14550 \
      --node-id 0 --service-type 1 --lat -35.3620 --lon 149.1650 --alt 20 --state 1

  # switch the vehicle into SWARM DROP as well
  ./send_node_service.py ... --set-mode
"""

import argparse
import os
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

mavutil.set_dialect("ardupilotmega")

SWARM_DROP_MODE = 29


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--connect", default="udpout:127.0.0.1:14550", help="MAVLink connection string")
    p.add_argument("--node-id", type=int, default=0)
    p.add_argument("--drop-type", type=int, choices=[0, 1], default=0)
    p.add_argument("--lat", type=float, required=True, help="degrees")
    p.add_argument("--lon", type=float, required=True, help="degrees")
    p.add_argument("--alt", type=float, required=True, help="metres above home")
    p.add_argument("--drop_state", type=int, choices=[0, 1], default=1, help="drop_state")
    p.add_argument("--rate", type=float, default=1.0, help="send rate in Hz")
    p.add_argument("--count", type=int, default=5, help="number of messages (0 = forever)")
    p.add_argument("--set-mode", action="store_true", help="also switch vehicle to SWARM DROP")
    args = p.parse_args()

    master = mavutil.mavlink_connection(args.connect, source_system=250)
    print("Waiting for heartbeat...")
    master.wait_heartbeat()
    print(f"Connected to system {master.target_system}")

    if args.set_mode:
        master.mav.set_mode_send(master.target_system,
                                 mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                 SWARM_DROP_MODE)

    sent = 0
    while args.count == 0 or sent < args.count:
        master.mav.node_service_send(
            node_id=args.node_id,
            drop_type=args.drop_type,
            lat=int(args.lat * 1e7),
            lon=int(args.lon * 1e7),
            num_nodes=0,
            alt=args.alt,
            drop_state=args.drop_state,
        )
        sent += 1
        print(f"sent NODE_SERVICE #{sent}: node={args.node_id} type={args.drop_type} "
              f"lat={args.lat} lon={args.lon} alt={args.alt} state={args.drop_state}")
        # print any STATUSTEXT replies from the vehicle
        end = time.time() + 1.0 / args.rate
        while time.time() < end:
            m = master.recv_match(type="STATUSTEXT", blocking=True, timeout=max(0.0, end - time.time()))
            if m:
                print("  vehicle:", m.text)


if __name__ == "__main__":
    main()


