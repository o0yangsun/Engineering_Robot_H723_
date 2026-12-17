/* Standalone review model. No motor or RTOS dependencies.
 * Call only from one serialized context. Epoch must be supplied by transport,
 * and cached topic publication must never call accept().
 */
#ifndef PC_COMMAND_WATCHDOG_H
#define PC_COMMAND_WATCHDOG_H
#include <stdint.h>
#include <stdbool.h>
typedef enum { WD_WAIT, WD_ACTIVE, WD_TIMEOUT } wd_state;
typedef struct { wd_state state; uint32_t epoch, last, timeout; bool armed; } wd;
static inline void wd_init(wd *w, uint32_t timeout) {
    *w = (wd){.state=WD_WAIT,.timeout=timeout};
}
static inline void wd_rearm(wd *w, uint32_t epoch) {
    w->epoch=epoch; w->state=WD_WAIT; w->armed=true; w->last=0;
}
static inline void wd_poll(wd *w, uint32_t now) {
    if (w->state==WD_ACTIVE && (uint32_t)(now-w->last)>=w->timeout) {
        w->state=WD_TIMEOUT; w->armed=false;
    }
}
static inline void wd_disconnect(wd *w) {
    w->armed=false; w->state=WD_WAIT; w->last=0;
}
static inline bool wd_accept(wd *w,uint32_t now,uint32_t epoch,bool valid,bool fresh_rx) {
    wd_poll(w,now);
    if (!w->armed || !w->timeout || epoch!=w->epoch || !valid || !fresh_rx) return false;
    w->last=now; w->state=WD_ACTIVE; return true;
}
#endif
