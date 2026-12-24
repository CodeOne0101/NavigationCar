# header.stamp 为状态心跳时间。采样和有效输出均基于同一 ROS 时钟。
uint8 INITIALIZING=0
uint8 TRACKING=1
uint8 DEGRADED=2
uint8 LOST=3
std_msgs/Header header
builtin_interfaces/Time sample_stamp
builtin_interfaces/Time last_valid_stamp
uint8 state
string reason
uint32 dropped_frames
uint32 queue_depth
float32 processing_ms
