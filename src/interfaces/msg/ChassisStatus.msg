# 原始 V1 状态，ready 表示桥接器已收到本次授权下的零速确认
std_msgs/Header header
uint8 mode
uint16 seq
uint16 grant
uint8 flags
uint8 motors
uint16 fault
uint16 ack
bool ready
