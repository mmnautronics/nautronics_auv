# Every event of the current mission, oldest first. Re-published (latched) on
# each new event so a C2 screen that connects late still shows the full log.
std_msgs/Header header
auv_interfaces/MissionEvent[] events
