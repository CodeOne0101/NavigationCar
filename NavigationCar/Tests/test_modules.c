#include "usb_protocol.h"
#include "control_session.h"
#include "chassis_kinematics.h"
#include "motor.h"
#include "chassis_config.h"
#include <string.h>
#include <math.h>
volatile unsigned test_checks;
volatile unsigned test_failure_line;
#define CHECK(x) do { ++test_checks; if (!(x)) { test_failure_line = __LINE__; return test_failure_line; } } while (0)
static int close_to(float a, float b) { return fabsf(a - b) < 0.01f; }
unsigned run_tests(void)
{
    static const uint8_t samples[][16] = {
        {0xa5,0x5a,0x81,0x02,0x00,0x10,0x34,0x12,0x01,0x0f,0x00,0x00,0x00,0x00,0x0e,0x4c},
        {0xa5,0x5a,0x01,0x01,0x01,0x00,0x34,0x12,0x00,0x00,0x00,0x00,0x00,0x00,0xb7,0x82},
        {0xa5,0x5a,0x81,0x02,0x01,0x10,0x34,0x12,0x03,0x0f,0x00,0x00,0x01,0x00,0x3a,0x9b},
        {0xa5,0x5a,0x01,0x01,0x02,0x00,0x34,0x12,0x2c,0x01,0x38,0xff,0xf4,0x01,0xaf,0x0e},
        {0xa5,0x5a,0x81,0x02,0x02,0x10,0x34,0x12,0x03,0x0f,0x00,0x00,0x02,0x00,0xa6,0x7f},
        {0xa5,0x5a,0x01,0x01,0x03,0x00,0x34,0x12,0x00,0x00,0x00,0x00,0x00,0x00,0x3d,0x5c},
        {0xa5,0x5a,0x01,0x00,0x04,0x00,0x34,0x12,0x00,0x00,0x00,0x00,0x00,0x00,0x8e,0x98},
        {0xa5,0x5a,0x81,0x02,0x03,0x10,0x00,0x00,0x01,0x0f,0x00,0x00,0x00,0x00,0xe8,0xe3},
        {0xa5,0x5a,0x81,0x02,0x03,0x10,0x00,0x00,0x01,0x0f,0x08,0x00,0x00,0x00,0x2b,0x66}
    };
    NavParser parser; NavCommand cmd = {0}; NavSession s;
    NavStatus status = {2,3,15,0x1001,0x1234,0,1};
    NavGeometry g = {0.05f,0.15f,0.10f,19.0f,10000.0f,{1,1,1,1},1};
    NavMotor motor = {0}; NavPID pid;
    uint8_t frame[16], damaged[16], feedback[8] = {0x10,0x00,0xff,0x9c,0,1,30,0};
    unsigned i, j, received;
    float rpm[4], reference[4]; uint16_t old_grant;
    test_checks = test_failure_line = 0;
    CHECK(Nav_CRC16((const uint8_t *)"123456789", 9) == 0x29b1U);
    for (i = 0; i < sizeof(samples)/sizeof(samples[0]); ++i)
        CHECK(Nav_CRC16(samples[i],14) == (uint16_t)(samples[i][14] | ((uint16_t)samples[i][15] << 8)));
    Nav_EncodeStatus(&status, frame); CHECK(memcmp(frame,samples[2],16) == 0);
    CHECK(Nav_SeqNewer(0,65535)); CHECK(!Nav_SeqNewer(1,1));
    CHECK(!Nav_SeqNewer(65535,0)); CHECK(Nav_SeqNewer(32767,0)); CHECK(!Nav_SeqNewer(32768,0));
    Nav_ParserReset(&parser);
    for (i = 0; i < 8; ++i) CHECK(!Nav_ParseByte(&parser,samples[3][i],&cmd));
    for (; i < 15; ++i) CHECK(!Nav_ParseByte(&parser,samples[3][i],&cmd));
    CHECK(Nav_ParseByte(&parser,samples[3][15],&cmd));
    CHECK(cmd.vx == 300 && cmd.vy == -200 && cmd.wz == 500 && cmd.grant == 0x1234);
    /* Coalesced packets, noise, a trailing A5, wrong CRC and every one-bit corruption. */
    received = 0;
    for (j = 0; j < 3; ++j)
        for (i = 0; i < 16; ++i) received += Nav_ParseByte(&parser,samples[1][i],&cmd);
    CHECK(received == 3);
    CHECK(!Nav_ParseByte(&parser,0,&cmd)); CHECK(!Nav_ParseByte(&parser,0xa5,&cmd));
    received = 0;
    for (i = 0; i < 16; ++i) received += Nav_ParseByte(&parser,samples[1][i],&cmd);
    CHECK(received == 1);
    for (j = 0; j < 128; ++j) {
        Nav_ParserReset(&parser); memcpy(damaged,samples[1],16);
        damaged[j/8] ^= (uint8_t)(1U << (j%8)); received = 0;
        for (i = 0; i < 16; ++i) received += Nav_ParseByte(&parser,damaged[i],&cmd);
        CHECK(received == 0);
        for (i = 0; i < 16; ++i) received += Nav_ParseByte(&parser,samples[1][i],&cmd);
        CHECK(received == 1);
    }
    Nav_SessionInit(&s);
    Nav_SessionTick(&s,0,1,1,1); Nav_SessionTick(&s,1,1,1,1); CHECK(s.grant == 0);
    Nav_SessionTick(&s,2,1,0,1); Nav_SessionTick(&s,3,1,1,1); CHECK(s.grant != 0);
    memset(&cmd,0,sizeof(cmd)); cmd.grant = s.grant; cmd.enable = 1; cmd.seq = 65535;
    cmd.vx = 100; CHECK(!Nav_AcceptCommand(&s,&cmd,4));
    cmd.vx = 0; CHECK(Nav_AcceptCommand(&s,&cmd,5)); CHECK(s.enabled && s.ack == 65535);
    CHECK(!Nav_AcceptCommand(&s,&cmd,6)); CHECK(s.last_valid_ms == 5);
    cmd.seq = 0; cmd.vx = 100; CHECK(Nav_AcceptCommand(&s,&cmd,10)); CHECK(s.ack == 0);
    cmd.grant++; cmd.seq = 1; CHECK(!Nav_AcceptCommand(&s,&cmd,11)); cmd.grant--;
    cmd.enable = 2; CHECK(!Nav_AcceptCommand(&s,&cmd,12)); cmd.enable = 0;
    CHECK(!Nav_AcceptCommand(&s,&cmd,13)); CHECK(s.last_valid_ms == 10);
    old_grant = s.grant;
    Nav_SessionTick(&s,209,1,1,1); CHECK(s.enabled);
    Nav_SessionTick(&s,210,1,1,1); CHECK(!s.enabled && !s.grant && s.timed_out && !s.target.vx && !s.ack);
    cmd.enable = 1; CHECK(!Nav_AcceptCommand(&s,&cmd,210));
    Nav_SessionTick(&s,211,1,1,1); CHECK(!s.grant);
    Nav_SessionTick(&s,212,1,0,1); Nav_SessionTick(&s,213,1,1,1);
    CHECK(s.grant && s.grant != old_grant && !s.timed_out);
    cmd.grant = s.grant; cmd.seq = 1; cmd.vx = 0; CHECK(Nav_AcceptCommand(&s,&cmd,214));
    cmd.enable = 0; cmd.seq = 2; CHECK(Nav_AcceptCommand(&s,&cmd,215)); CHECK(!s.grant && !s.enabled);
    Nav_SessionTick(&s,216,1,1,1); CHECK(!s.grant);
    Nav_SessionTick(&s,217,1,0,1); Nav_SessionTick(&s,218,1,1,1); CHECK(s.grant);
    Nav_SessionTick(&s,219,1,1,0); CHECK(!s.grant);
    Nav_SessionTick(&s,220,1,1,1); CHECK(!s.grant);
    Nav_SessionTick(&s,221,1,0,1); Nav_SessionTick(&s,222,1,1,1);
    Nav_SessionTick(&s,223,0,1,1); CHECK(!s.grant);
    Nav_SessionTick(&s,224,1,1,1); CHECK(!s.grant);
    Nav_SessionTick(&s,225,1,0,1); s.counter = 65535;
    Nav_SessionTick(&s,226,1,1,1); CHECK(s.grant == 1);
    cmd.grant = 1; cmd.enable = 1; cmd.seq = 1;
    CHECK(Nav_AcceptCommand(&s,&cmd,0xfffffff0U));
    Nav_SessionTick(&s,0x000000b7U,1,1,1); CHECK(s.enabled);
    Nav_SessionTick(&s,0x000000b8U,1,1,1); CHECK(!s.enabled && s.timed_out);
    CHECK(Nav_Kinematics(&g,0.1f,0,0,rpm));
    for (i = 0; i < 4; ++i) CHECK(rpm[i] > 0 && close_to(rpm[i],rpm[0]));
    CHECK(Nav_Kinematics(&g,0,0.1f,0,rpm)); CHECK(rpm[0]<0 && rpm[1]>0 && rpm[2]<0 && rpm[3]>0);
    CHECK(Nav_Kinematics(&g,0,0,0.1f,rpm)); CHECK(rpm[0]<0 && rpm[1]>0 && rpm[2]>0 && rpm[3]<0);
    CHECK(Nav_Kinematics(&g,0.2f,0.1f,0.3f,reference)); g.max_rpm = 100;
    CHECK(Nav_Kinematics(&g,0.2f,0.1f,0.3f,rpm));
    for (i = 0; i < 4; ++i) {
        CHECK(fabsf(rpm[i]) <= 100.001f);
        CHECK(close_to(rpm[i]*reference[1],rpm[1]*reference[i]));
    }
    g.radius = 0; CHECK(!Nav_Kinematics(&g,1,0,0,rpm));
    for (i = 0; i < 4; ++i) CHECK(rpm[i] == 0);
    g.radius = 0.05f; g.model = 0; CHECK(!Nav_Kinematics(&g,1,0,0,rpm));
    g.model = 1; CHECK(!Nav_Kinematics(&g,NAN,0,0,rpm));
    g.model = 2; g.radius = 0.075f; g.max_rpm = 10000;
    g.half_length = g.half_width = 0.14142135624f;
    CHECK(Nav_Kinematics(&g,0.1f,0,0,rpm));
    for (i = 0; i < 4; ++i) CHECK(close_to(rpm[i],171.06011f));
    CHECK(Nav_Kinematics(&g,0,0.1f,0,rpm));
    CHECK(rpm[0]<0 && rpm[1]>0 && rpm[2]<0 && rpm[3]>0);
    CHECK(Nav_Kinematics(&g,0,0,0.5f,rpm));
    CHECK(close_to(rpm[0],-241.91551f) && close_to(rpm[1],241.91551f));
    CHECK(close_to(rpm[2],241.91551f) && close_to(rpm[3],-241.91551f));
    CHECK(Nav_Kinematics(&g,0.2f,0.1f,0.3f,reference));
    g.max_rpm = 100; CHECK(Nav_Kinematics(&g,0.2f,0.1f,0.3f,rpm));
    for (i = 0; i < 4; ++i) {
        CHECK(fabsf(rpm[i]) <= 100.001f);
        CHECK(close_to(rpm[i]*reference[1],rpm[1]*reference[i]));
    }
    g.max_rpm = 10000; g.sign[0] = -1;
    CHECK(Nav_Kinematics(&g,0.1f,0,0,rpm)); CHECK(close_to(rpm[0],-rpm[1]));
    /* Non-square case: tangent projections follow measured wheel positions. */
    g.sign[0] = 1; g.half_length = 0.12f; g.half_width = 0.16f;
    CHECK(Nav_Kinematics(&g,0.1f,0,0,rpm)); CHECK(close_to(rpm[0],193.53241f));
    CHECK(Nav_Kinematics(&g,0,0.1f,0,rpm)); CHECK(close_to(rpm[0],-145.14931f));
    CHECK(!Nav_MotorReady(&motor,0)); Nav_MotorFeedback(&motor,feedback,100);
    CHECK(motor.rpm == -100 && motor.angle == 4096 && motor.current == 1);
    CHECK(Nav_MotorReady(&motor,199)); CHECK(!Nav_MotorReady(&motor,200));
    motor.temperature = NAV_MOTOR_MAX_TEMP; CHECK(!Nav_MotorReady(&motor,101));
    {
        const NavPIDGains reference_gains = {2.5f, 25.0f, 0.020f};
        const NavPIDGains custom[4] = {{1,0,0}, {2,0,0}, {1,10,0}, {1,0,0.01f}};
        NavPID channels[4] = {0};
        Nav_PIDReset(&pid);
        CHECK(Nav_PIDStep(&pid,&reference_gains,100000,0,0.01f) == NAV_MAX_CURRENT);
        CHECK(Nav_PIDStep(&pid,&reference_gains,-100000,0,0.01f) == -NAV_MAX_CURRENT);
        Nav_PIDReset(&pid); CHECK(!pid.initialized && pid.integral == 0 && pid.filtered_d == 0);
        CHECK(Nav_PIDStep(&pid,&reference_gains,0,0,0.01f) == 0);
        /* At 20 ms the derivative uses first-order LPF (tau = 0.010 s, alpha = 2/3). */
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,100,0,0.02f),366.66667f));
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,80,0,0.02f),298.88889f));
        Nav_PIDReset(&pid);
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,100,0,0.01f),275.0f));
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,100,0,0.01f),300.0f));
        /* At 2 ms (500 Hz), a 1 RPM step spike is attenuated 6x by the D-term LPF. */
        Nav_PIDReset(&pid); CHECK(Nav_PIDStep(&pid,&reference_gains,0,0,0.002f) == 0);
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,1,0,0.002f),4.21667f));
        CHECK(close_to(Nav_PIDStep(&pid,&reference_gains,1,0,0.002f),3.98889f));
        CHECK(close_to(NAV_SPEED_D_TAU_S,0.010f));
        CHECK(close_to(NAV_MAX_INTEGRAL,2500.0f));

        for (i = 0; i < 4; ++i) Nav_PIDStep(&channels[i],&custom[i],100,0,0.01f);
        CHECK(close_to(Nav_PIDStep(&channels[0],&custom[0],80,0,0.01f),80.0f));
        CHECK(close_to(Nav_PIDStep(&channels[1],&custom[1],80,0,0.01f),160.0f));
        CHECK(close_to(Nav_PIDStep(&channels[2],&custom[2],80,0,0.01f),98.0f));
        CHECK(close_to(Nav_PIDStep(&channels[3],&custom[3],80,0,0.01f),70.0f));
        Nav_PIDReset(&channels[2]);
        CHECK(!channels[2].initialized && close_to(channels[2].integral,0.0f) && close_to(channels[2].filtered_d,0.0f));
        CHECK(channels[3].initialized && close_to(channels[3].previous,80.0f));
        CHECK(close_to(Nav_PIDStep(&channels[2],&custom[2],80,0,0.01f),88.0f));
        CHECK(close_to(Nav_PIDStep(&channels[3],&custom[3],100,0,0.01f),105.0f));
    }
    return 0;
}
