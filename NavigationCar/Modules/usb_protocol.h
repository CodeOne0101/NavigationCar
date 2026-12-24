#ifndef NAV_USB_PROTOCOL_H
#define NAV_USB_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#define NAV_FRAME_SIZE 16U
typedef struct {
    uint8_t enable;
    uint16_t seq, grant;
    int16_t vx, vy, wz;
} NavCommand;
typedef struct {
    uint8_t mode, flags, motors;
    uint16_t seq, grant, fault, ack;
} NavStatus;
typedef struct {
    uint8_t data[NAV_FRAME_SIZE];
    uint8_t used;
    uint32_t bad_frames;
} NavParser;
uint16_t Nav_CRC16(const uint8_t *data, size_t len);
int Nav_SeqNewer(uint16_t next, uint16_t previous);
void Nav_ParserReset(NavParser *parser);
int Nav_ParseByte(NavParser *parser, uint8_t byte, NavCommand *command);
void Nav_EncodeStatus(const NavStatus *status, uint8_t frame[NAV_FRAME_SIZE]);
#endif
