# Mission state as computed on the vehicle, for the C2 "mission control" panel.
std_msgs/Header header

uint8 IDLE=0          # no plan loaded
uint8 READY=1         # plan loaded, waiting for the referee's Start
uint8 RUNNING=2       # autonomous mission in progress
uint8 FINISHED=3      # finish point reached, trail frozen
uint8 ABORTED=4       # Abort pressed (or a safety stop)
uint8 state
string state_text

bool simulation       # true when the vehicle runs on simulated time: the UI shows a SIMULATION banner

uint32 plan_id
bool plan_loaded
float64 elapsed_s     # since Start (frozen when the mission ends)
float64 time_limit_s  # 600 s in the competition

bool position_valid
string datum_source   # how the local frame was tied to WGS84 (e.g. "start_point", "gps")
string current_square # "" when outside every square

string[] square_names
bool[] square_entered
float64[] square_entry_time_s   # mission time of the first entry, -1 if never entered
bool[] square_surfaced

bool surfaced
uint32 surface_count
float64 surface_time_s          # total time spent at the surface since Start

bool target_detected
string target_square

float64 distance_to_finish_m    # NaN without a plan or position
bool finish_reached
bool trail_frozen
