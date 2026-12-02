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
float32 battery_pct   # -1 = unknown
bool holding          # true while giving way to another drone
