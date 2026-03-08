# ConeArray.msg
# Array of cone detections from camera
std_msgs/Header header

geometry_msgs/Point[] positions   # x, y, z in camera/vehicle frame
int32[] colors                    # 0=unknown, 1=yellow, 2=blue, 3=orange
float32[] confidences             # detection confidence [0,1]
