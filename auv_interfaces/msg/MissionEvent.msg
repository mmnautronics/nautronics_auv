# One entry of the mission event log shown on the C2 screen.
# header.stamp is the vehicle time of the event.
std_msgs/Header header

uint8 PLAN_UPLOADED=0
uint8 MISSION_STARTED=1
uint8 MISSION_ABORTED=2
uint8 SQUARE_ENTERED=3
uint8 SQUARE_EXITED=4
uint8 SURFACED=5
uint8 DIVED=6
uint8 TARGET_DETECTED=7
uint8 FINISH_REACHED=8
uint8 TIME_LIMIT=9
uint8 MISSION_RESET=10
uint8 INFO=11
uint8 WARNING=12
uint8 type

string square            # "Kare 1" / "Kare 2" when the event happened in (or is about) a square
float64 mission_time_s   # seconds since Start was pressed; negative before the start
float64 latitude         # vehicle-estimated position at the event (NaN if unknown)
float64 longitude
string text              # human readable line shown verbatim in the event log (Turkish)
