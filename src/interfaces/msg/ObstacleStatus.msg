# 心跳与最新源点云时间独立。valid=false 时禁止按空旷区域通行。
std_msgs/Header header
builtin_interfaces/Time sample_stamp
# 与近场点云完全一致的扫描末点时刻。无有效近场时为零。
builtin_interfaces/Time near_stamp
bool valid
# 仅用于短时等待配对，等待期间必须保持零速。
bool recoverable
string reason
float32 ground_z
# 近场点相对矩形车体的最小平面距离（m）。无近场回波时为 NaN。
float32 clearance
float32 processing_ms
uint32 input_points
uint32 output_points
