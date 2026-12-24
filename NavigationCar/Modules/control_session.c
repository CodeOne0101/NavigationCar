#include "control_session.h"
#include "chassis_config.h"
#include <string.h>
void Nav_SessionInit(NavSession *s) { memset(s, 0, sizeof(*s)); }
void Nav_Revoke(NavSession *s)
{
    memset(&s->target, 0, sizeof(s->target));
    s->grant = 0; s->ack = 0; s->enabled = 0; s->have_seq = 0;
}
void Nav_SessionTick(NavSession *s, uint32_t now, int connected, int arm, int healthy)
{
    if (!arm) s->timed_out = 0;
    if (!connected || !healthy || !arm) Nav_Revoke(s);
    if (s->enabled && (uint32_t)(now - s->last_valid_ms) >= NAV_COMMAND_TIMEOUT_MS) {
        s->timed_out = 1;
        Nav_Revoke(s);
    }
    /* A rising physical arm edge is required after boot, reconnect or any fault. */
    if (connected && s->connected && healthy && arm && !s->previous_arm && !s->grant && !s->timed_out) {
        if (++s->counter == 0U) ++s->counter;
        s->grant = s->counter;
        s->have_seq = 0;
    }
    s->previous_arm = (uint8_t)(arm != 0);
    s->connected = (uint8_t)(connected != 0);
}
int Nav_AcceptCommand(NavSession *s, const NavCommand *c, uint32_t now)
{
    int zero = c->vx == 0 && c->vy == 0 && c->wz == 0;
    if (!s->grant || c->grant != s->grant || c->enable > 1U) return 0;
    if (s->have_seq && !Nav_SeqNewer(c->seq, s->last_seq)) return 0;
    if (!c->enable) {
        if (!zero) return 0;
        Nav_Revoke(s);
        return 1;
    }
    if (!s->enabled && !zero) return 0;
    s->target = *c;
    s->last_seq = c->seq; s->ack = c->seq; s->have_seq = 1;
    s->enabled = 1; s->last_valid_ms = now;
    return 1;
}
