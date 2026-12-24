# TF 重发不更新 last_valid_stamp，定位过期以最近一次有效配准的采样时刻计算。
uint8 INITIALIZING=0
uint8 CONFIRMED=1
uint8 DEGRADED=2
uint8 LOST=3
std_msgs/Header header
builtin_interfaces/Time sample_stamp
builtin_interfaces/Time last_valid_stamp
uint8 state
string reason
uint32 consecutive_matches
float32 overlap
float32 rmse
float32 processing_ms
