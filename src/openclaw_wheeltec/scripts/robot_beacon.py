#!/usr/bin/env python
import socket
import time
import json
import rospy

def get_machine_ip():
    """Get the active local IP address of the machine."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('10.255.255.255', 1))
        IP = s.getsockname()[0]
    except Exception:
        IP = '127.0.0.1'
    finally:
        s.close()
    return IP

def start_beacon(device_id="ucar_03", device_type="car", port=9090, broadcast_port=12345):
    """
    Continuously broadcast the device's identity and IP address over UDP.
    """
    rospy.init_node('openclaw_beacon', anonymous=False)

    my_ip = get_machine_ip()
    rospy.loginfo("Starting beacon for [%s] as type [%s] on IP: %s:%d", device_id, device_type, my_ip, port)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    payload = {
        "device_id": device_id,
        "device_type": device_type,
        "ip": my_ip,
        "port": port,
        "capabilities": ["move", "lidar"]
    }

    message = json.dumps(payload).encode('utf-8')

    rospy.loginfo("Broadcasting to subnet via UDP port %d every 3 seconds...", broadcast_port)
    try:
        while not rospy.is_shutdown():
            sock.sendto(message, ('<broadcast>', broadcast_port))
            time.sleep(3.0)
    except KeyboardInterrupt:
        rospy.loginfo("Beacon stopped.")
    finally:
        sock.close()

if __name__ == '__main__':
    start_beacon(device_id="ucar_03", device_type="car", port=9090)
