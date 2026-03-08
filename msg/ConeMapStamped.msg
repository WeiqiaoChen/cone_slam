# ConeMapStamped.msg
# Full cone map output
std_msgs/Header header

int32[] ids                        # unique cone IDs
geometry_msgs/Point[] positions    # global x, y, z
int32[] colors                     # cone color labels
int32[] observation_count          # how many times each cone was observed
