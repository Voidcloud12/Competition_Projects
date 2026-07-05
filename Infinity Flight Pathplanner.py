import numpy as np
from pymavlink import mavutil
import time

the_connection = mavutil.mavlink_connection('udp:127.0.0.1:14550')
the_connection.wait_heartbeat()
print("Connected")

# Force arm
the_connection.mav.command_long_send(
    the_connection.target_system,
    the_connection.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0, 1, 0, 0, 0, 0, 0, 0
)
msg = the_connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
print("Arm:", msg)
time.sleep(2)

# Switch to TAKEOFF mode
the_connection.mav.set_mode_send(
    the_connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    13
)
print("Takeoff mode set")
time.sleep(20)

# Wait until aircraft reaches ~50m
while True:
    hud = the_connection.recv_match(type='VFR_HUD', blocking=True)
    if hud.alt > 45:
        break

gps = the_connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
centre_lat = gps.lat / 1e7
centre_lon = gps.lon / 1e7
print(f"Pattern centre: {centre_lat:.6f}, {centre_lon:.6f}")

# Generate waypoints in GPS coordinates directly
def generate_waypoints(no, sp, centre_lat, centre_lon):
    t = np.linspace(0, 2*np.pi, no)
    R = 6371000
    
    # Lemniscate in meters
    x = (sp * np.cos(t)) / (1 + np.sin(t)**2)
    y = (sp * np.cos(t) * np.sin(t)) / (1 + np.sin(t)**2)
    
    # Convert meters offset to GPS
    lat = centre_lat + (x / R) * (180 / np.pi)
    lon = centre_lon + (y / (R * np.cos(centre_lat * np.pi / 180))) * (180 / np.pi)
    
    return lat, lon

lat_positions, lon_positions = generate_waypoints(30, 300, centre_lat, centre_lon)
print(f"Centre: {centre_lat:.6f}, {centre_lon:.6f}")
print(f"WP0: {lat_positions[0]:.6f}, {lon_positions[0]:.6f}")
print(f"WP0 raw x offset degrees: {lat_positions[0] - centre_lat:.6f}")
print(f"WP0 raw y offset degrees: {lon_positions[0] - centre_lon:.6f}")

for i, (lat, lon) in enumerate(zip(lat_positions, lon_positions)):
    print(f"WP{i+2}: lat={lat:.6f}, lon={lon:.6f}, lat_int={int(lat*1e7)}, lon_int={int(lon*1e7)}")


# Switch to CRUISE — flies straight and level
the_connection.mav.set_mode_send(
    the_connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    7
)
print("CRUISE mode — flying straight")
time.sleep(15)

# Switch to GUIDED
the_connection.mav.set_mode_send(
    the_connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    15
)
time.sleep(2)
print("GUIDED mode set")

# Set airspeed
the_connection.mav.command_long_send(
    the_connection.target_system,
    the_connection.target_component,
    mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
    0, 0, 15, -1, 0, 0, 0, 0
)



# Send using GPS coordinates
for lat, lon in zip(lat_positions, lon_positions):
    print(f"Sending waypoint: lat={lat:.6f}, lon={lon:.6f}")
    the_connection.mav.set_position_target_global_int_send(
        0,
        the_connection.target_system,
        the_connection.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        int(lat * 1e7),
        int(lon * 1e7),
        50,
        0, 0, 0,
        0, 0, 0,
        0, 0
    )

    start_time = time.time()
    while True:
        if time.time() - start_time > 60:
            print("Timeout — next waypoint")
            break

        gps = the_connection.recv_match(
            type='GLOBAL_POSITION_INT',
            blocking=True,
            timeout=2
        )
        if gps is None:
            continue

        current_lat = gps.lat / 1e7
        current_lon = gps.lon / 1e7

        if (abs(current_lat - lat) < 0.0003 and
            abs(current_lon - lon) < 0.0003):
            print(f"Reached: {lat:.6f}, {lon:.6f}")
            break

        time.sleep(0.5)

# Switch to AUTOLAND
the_connection.mav.set_mode_send(
    the_connection.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    20
)
print("Landing sequence initiated")