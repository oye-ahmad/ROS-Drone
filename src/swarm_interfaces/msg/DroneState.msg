# What every drone tells every other drone, 5 times a second, on /swarm/states
std_msgs/Header header
uint8 drone_id
string phase          # BOOT, READY, ARMING, TAKEOFF, AT_LAYER, MISSION, RETURN, LANDING, LANDED
bool connected
bool armed
string mode
float64 latitude
float64 longitude
float32 rel_alt       # metres above its own home
bool map_valid        # true once map_x/y/z are set (needs a mission file and a GPS fix)
float64 map_x         # shared map frame (frame_id "map", ENU about the mission origin):
float64 map_y         #   x East, y North, z Up, metres. Compare drones with these,
float64 map_z         #   never with their own mavros/local_position.
float32 battery_pct   # -1 = unknown
bool holding          # true while giving way to another drone
