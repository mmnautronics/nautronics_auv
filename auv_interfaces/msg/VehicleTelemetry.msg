# Live telemetry for the C2 screen. Every value is the vehicle's own estimate
# (EKF + sensors); nothing here is simulated or interpolated by the C2.
std_msgs/Header header

bool position_valid
float64 latitude          # WGS84 degrees, vehicle-estimated
float64 longitude
float64 east_m            # local frame relative to the datum (start point)
float64 north_m
string position_source    # e.g. "EKF (DVL+IMU+depth)"

float64 heading_deg       # compass heading (kerteriz), 0 = true north, clockwise
bool altitude_valid
float64 altitude_m        # height above the seabed (irtifa); NaN when not valid
float64 depth_m           # below the surface, positive down
float64 speed_mps         # horizontal speed over ground
float64 odom_age_s        # age of the newest odometry sample when this was published
