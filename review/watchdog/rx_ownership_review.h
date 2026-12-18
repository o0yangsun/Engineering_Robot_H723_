/* Review-only queue/lease contract. ALL calls require one external
 * serialization domain (host mutex in tests). No ISR port implemented.
 * A lease is a task-owned copy; only a bounded candidate-state copy may
 * commit under the same domain. Never perform motor/USB I/O in commit.
 * Epoch and arrival ticks are trusted inputs, not a wire protocol.
 */
#ifndef RX_OWNERSHIP_REVIEW_H
#define RX_OWNERSHIP_REVIEW_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define OWN_CAP 2048u
#define OWN_SLOTS 2u
typedef struct {
    uint32_t epoch, tick, seq;
    size_t len;
    uint8_t data[OWN_CAP];
} own_event;
typedef struct {
    own_event slots[OWN_SLOTS];
    size_t head,count;
    uint32_t epoch,next_seq,lease_seq,lease_tick;
    bool has_epoch,armed,leased;
} own_queue;
typedef struct {
    uint32_t epoch,seq;
    uint8_t bytes[33]; /* opaque test candidate only */
} own_candidate;
static inline void own_fault(own_queue *q) {
    q->armed=false; q->leased=false; q->head=0; q->count=0;
}
static inline bool own_rearm(own_queue *q,uint32_t epoch) {
    if(q->has_epoch) {
        uint32_t delta=epoch-q->epoch;
        if(delta==0 || delta>=UINT32_C(0x80000000)) return false;
    }
    own_fault(q);
    q->has_epoch=true; q->epoch=epoch; q->next_seq=0; q->armed=true;
    return true;
}
static inline bool own_push(own_queue *q,uint32_t epoch,uint32_t tick,const uint8_t *p,size_t n) {
    if(!q->armed || epoch!=q->epoch || n==0) return false;
    /* No sequence reuse in the same generation. Fault on exhaustion. */
    if(!p || n>OWN_CAP || q->count==OWN_SLOTS || q->next_seq==UINT32_MAX) {
        own_fault(q); return false;
    }
    own_event *e=&q->slots[(q->head+q->count)%OWN_SLOTS];
    e->epoch=epoch; e->tick=tick; e->seq=q->next_seq++; e->len=n;
    memcpy(e->data,p,n); ++q->count; return true;
}
static inline bool own_fresh(uint32_t now,uint32_t tick,uint32_t ttl) {
    return ttl>0 && ttl<UINT32_C(0x80000000) && now-tick<ttl;
}
static inline bool own_take(own_queue *q,uint32_t now,uint32_t ttl,own_event *out) {
    if(!q->armed || !q->count || q->leased) return false;
    own_event *e=&q->slots[q->head];
    if(!own_fresh(now,e->tick,ttl)) {own_fault(q);return false;}
    out->epoch=e->epoch;out->tick=e->tick;out->seq=e->seq;out->len=e->len;
    memcpy(out->data,e->data,e->len);
    q->head=(q->head+1)%OWN_SLOTS; --q->count;
    q->leased=true;q->lease_seq=out->seq;q->lease_tick=out->tick;
    return true;
}
static inline bool own_commit(own_queue *q,uint32_t now,uint32_t ttl,
        const own_candidate *c,bool valid,own_candidate *held) {
    if(!q->armed || !q->leased || c->epoch!=q->epoch || c->seq!=q->lease_seq) return false;
    q->leased=false;
    if(!own_fresh(now,q->lease_tick,ttl)) {own_fault(q);return false;}
    if(!valid) return false;
    *held=*c; /* only a small, model-local copy; not actuator execution */
    return true;
}
#endif
