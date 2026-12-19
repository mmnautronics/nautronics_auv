# The vehicle's track (seyir izi) since the mission started, WGS84 degrees.
# When frozen is true the last point is the finish mark (spec 7.3.1): it must
# be drawn differently and no new point is ever appended after it.
std_msgs/Header header
float64[] latitudes
float64[] longitudes
float64[] mission_times_s
bool frozen
