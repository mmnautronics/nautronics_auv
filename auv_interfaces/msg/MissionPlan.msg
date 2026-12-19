# Mission plan uploaded from the C2 UI to the vehicle BEFORE the mission starts.
# Once the mission is running the vehicle rejects any new plan (spec 7.2.2:
# no commands over the tether during the autonomous mission).
std_msgs/Header header
uint32 plan_id                              # assigned by the vehicle when accepted (0 in a request)
auv_interfaces/GeoWaypoint[] waypoints      # route, in visiting order (the C2 needs >= 3 points)
auv_interfaces/MissionSquare[] squares      # Kare 1 and Kare 2
auv_interfaces/GeoWaypoint start            # start point given by the referees (datum of the local frame)
auv_interfaces/GeoWaypoint finish           # finish point entered by the referee as a waypoint
float64 finish_radius_m                     # acceptance radius of the finish point (spec: 4 m)
