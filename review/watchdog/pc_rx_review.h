/* Host-only review adapter. Not wired into USB or motor tasks.
 * Caller owns serialized RX events, session identity and buffer lifetime.
 * A transport event is NOT a cached topic publication.
 */
#ifndef PC_RX_REVIEW_H
#define PC_RX_REVIEW_H
#include "pc_command_watchdog.h"
#include <stddef.h>
#include <string.h>
/* The accepted command is independent of receive freshness. Timeout,
 * disconnect and rearm must not erase it or invoke the command sink. */
typedef struct { wd guard; uint8_t buf[33], last_valid[33]; size_t used; bool has_valid, has_epoch; } pc_rx_review;
typedef void (*pc_rx_sink)(const uint8_t *, size_t);
static inline void pc_rx_init(pc_rx_review *r, uint32_t timeout) {
    wd_init(&r->guard, timeout); r->used=0; r->has_valid=false; r->has_epoch=false;
}
/* Review contract: the transport supplies a monotonically advancing
 * 32-bit session generation after explicit authorization. Serial-number
 * arithmetic supports wrap, with advances restricted to less than half
 * the range. Never reuse an earlier generation or clear a partial frame
 * by repeating an authorization. No wire-level epoch exists yet. */
static inline void pc_rx_rearm(pc_rx_review *r, uint32_t epoch) {
    const uint32_t delta=epoch-r->guard.epoch;
    if (r->has_epoch && (delta==0 || delta>=UINT32_C(0x80000000))) return;
    r->has_epoch=true;
    r->used=0; wd_rearm(&r->guard,epoch);
}
static inline bool pc_rx_held(const pc_rx_review *r, uint8_t out[33]) {
    if (!r->has_valid) return false;
    memcpy(out,r->last_valid,33); return true;
}
static inline void pc_rx_disconnect(pc_rx_review *r) {
    r->used=0; wd_disconnect(&r->guard);
}
static inline void pc_rx_poll(pc_rx_review *r, uint32_t now) {
    wd_poll(&r->guard,now);
    if (!r->guard.armed) r->used=0;
}
static inline void pc_rx_drop(pc_rx_review *r) {
    --r->used; memmove(r->buf,r->buf+1,r->used);
}
static inline void pc_rx_feed(pc_rx_review *r, uint32_t now, uint32_t epoch,
                             bool fresh_rx, const uint8_t *p, size_t n, pc_rx_sink sink) {
    pc_rx_poll(r,now);
    if (!fresh_rx || !r->guard.armed || epoch!=r->guard.epoch) return;
    for (size_t i=0;i<n;++i) {
        r->buf[r->used++]=p[i];
        while (r->used) {
            if (r->buf[0]!=0xff || (r->used>=2 && r->buf[1]!=5) ||
                (r->used>=3 && r->buf[2]!=0x21) ||
                (r->used>=4 && r->buf[3]!=27)) { pc_rx_drop(r); continue; }
            if (r->used<33) break;
            uint8_t s=0,a=0;
            for (size_t j=0;j<31;++j) { s=(uint8_t)(s+r->buf[j]); a=(uint8_t)(a+s); }
            if (s!=r->buf[31] || a!=r->buf[32]) { pc_rx_drop(r); continue; }
            /* Reject reserved signed torque values. Other control semantics
             * still require ownership and physical safety policy validation. */
            uint8_t g=r->buf[28];
            if ((g<=100 || g>=156) && wd_accept(&r->guard,now,epoch,true,true)) {
                memcpy(r->last_valid,r->buf,33);
                r->has_valid=true;
                sink(r->buf,33);
            }
            r->used=0;
        }
    }
}
#endif
