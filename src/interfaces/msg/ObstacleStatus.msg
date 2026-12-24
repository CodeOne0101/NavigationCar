# 心跳与最新源点云时间独立。valid=false 时禁止按空旷区域通行。
std_msgs/Header header
builtin_interfaces/Time sample_stamp
bool valid
string reason
float32 ground_z
# 近场点相对矩形车体的最小平面距离（m）。无近场回波时为 NaN。
float32 clearance
float32 processing_ms
uint32 input_points
uint32 output_points
