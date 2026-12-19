# Automatic detection of the target object, produced on the vehicle.
# header.stamp is the stamp of the camera frame the object was detected in.
std_msgs/Header header
float64 mission_time_s            # seconds since Start at the detection

string class_name
float32 confidence

# Bounding box in snapshot pixels, origin top-left.
float32 bbox_x
float32 bbox_y
float32 bbox_width
float32 bbox_height
uint32 image_width
uint32 image_height

# JPEG of the frame at the moment of detection. The bounding box, detection
# time and estimated coordinates are drawn onto it (Tespit Kaydi bonus).
sensor_msgs/CompressedImage image

float64 latitude                  # estimated object position, WGS84 degrees
float64 longitude
float64 east_m
float64 north_m
string location_method            # how the position was estimated
string square                     # "Kare 1" / "Kare 2", "" if outside both squares
