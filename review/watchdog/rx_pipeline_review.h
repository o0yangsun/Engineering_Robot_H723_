/* Isolated transactional RX pipeline. External serialization for take,
 * commit, poll and fault; parse operates only on detached work.
 * Strict known-frame stream: invalid batch faults, no resync policy chosen.
 * Test limits are not deployment parameters. No motor/USB I/O.
 */
#ifndef RX_PIPELINE_REVIEW_H
#define RX_PIPELINE_REVIEW_H
#include "rx_ownership_review.h"
#include "command_candidate_review.h"
#include "pc_command_watchdog.h"
#define PIPE_BATCH 8u
typedef struct {uint8_t bytes[35]; size_t used; uint32_t first;} pipe_partial;
typedef struct {
    command_candidate value;
    uint8_t bytes[35]; size_t len; uint32_t tick;
} pipe_record;
typedef struct {
    own_queue q;
    wd guard;
    bool vehicle,has_target,has_rx;
    uint32_t last_rx,ttl;
    pipe_partial partial;
    pipe_record target,requests[PIPE_BATCH];
    size_t count;
} pipe_review;
typedef struct {
    own_event event;
    pipe_partial partial;
    pipe_record records[PIPE_BATCH];
    size_t count;
    bool vehicle,valid;
} pipe_work;
static inline void pipe_fault(pipe_review *p) {
    own_fault(&p->q);wd_disconnect(&p->guard);
    p->partial.used=0;p->count=0;p->has_rx=false;
}
static inline bool pipe_init(pipe_review *p,bool vehicle,uint32_t ttl) {
    if(!ttl||ttl>=UINT32_C(0x80000000))return false;
    *p=(pipe_review){.vehicle=vehicle,.ttl=ttl};wd_init(&p->guard,ttl);return true;
}
static inline bool pipe_rearm(pipe_review *p,uint32_t epoch) {
    if(!own_rearm(&p->q,epoch))return false;
    wd_rearm(&p->guard,epoch);p->partial.used=0;p->count=0;p->has_rx=false;return true;
}
static inline void pipe_poll(pipe_review *p,uint32_t now) {
    wd_poll(&p->guard,now);
    if(!p->q.armed||!p->guard.armed||
       (p->partial.used&&!own_fresh(now,p->partial.first,p->ttl)))pipe_fault(p);
    for(size_t i=0;i<p->count;i++)
        if(!own_fresh(now,p->requests[i].tick,p->ttl)){pipe_fault(p);break;}
}
static inline bool pipe_push(pipe_review *p,uint32_t epoch,uint32_t tick,const uint8_t *b,size_t n) {
    bool ok=own_push(&p->q,epoch,tick,b,n);
    if(!p->q.armed)pipe_fault(p);
    return ok;
}
static inline bool pipe_take(pipe_review *p,uint32_t now,pipe_work *w) {
    pipe_poll(p,now);
    if(!own_take(&p->q,now,p->ttl,&w->event)){
        if(!p->q.armed)pipe_fault(p);
        return false;
    }
    w->partial=p->partial;w->vehicle=p->vehicle;w->count=0;w->valid=false;return true;
}
/* No shared access in this function. A batch is all-or-nothing. */
static inline void pipe_parse(pipe_work *w) {
    pipe_partial *s=&w->partial;
    for(size_t i=0;i<w->event.len;i++){
        if(!s->used)s->first=w->event.tick;
        if(s->used>=sizeof s->bytes)return;
        s->bytes[s->used++]=w->event.data[i];
        if(s->bytes[0]!=255||(s->used>=2&&s->bytes[1]!=5))return;
        if(s->used<4)continue;
        size_t n=(size_t)s->bytes[3]+6;
        if(n>sizeof s->bytes)return;
        if(s->used<n)continue;
        if(w->count==PIPE_BATCH)return;
        pipe_record *r=&w->records[w->count];
        if(!cand_decode(s->bytes,n,&r->value))return;
        if(w->vehicle!=(r->value.kind==CAND_VEHICLE_TARGET))return;
        r->len=n;r->tick=s->first;memcpy(r->bytes,s->bytes,n);
        ++w->count;s->used=0;
    }
    w->valid=true;
}
static inline bool pipe_commit(pipe_review *p,uint32_t now,const pipe_work *w) {
    pipe_poll(p,now);
    if(!p->q.armed||!p->q.leased||w->event.epoch!=p->q.epoch||
       w->event.seq!=p->q.lease_seq)return false;
    /* Caller owns the work object; do not accept untrusted forged leases. */
    if(!w->valid||w->vehicle!=p->vehicle||
       !own_fresh(now,p->q.lease_tick,p->ttl)||
       (p->has_rx&&w->event.tick-p->last_rx>=UINT32_C(0x80000000))||
       (w->partial.used&&!own_fresh(now,w->partial.first,p->ttl))){
        pipe_fault(p);return false;
    }
    wd trial=p->guard;size_t extra=0;
    for(size_t i=0;i<w->count;i++){
        const pipe_record *r=&w->records[i];
        if(!own_fresh(now,r->tick,p->ttl)){pipe_fault(p);return false;}
        if(r->value.kind==CAND_VEHICLE_TARGET||r->value.kind==CAND_LEADER_TARGET){
            if((trial.state==WD_ACTIVE&&r->tick-trial.last>=UINT32_C(0x80000000))||
               !wd_accept(&trial,r->tick,p->q.epoch,true,true)){pipe_fault(p);return false;}
        }else ++extra;
    }
    if(extra>PIPE_BATCH-p->count){pipe_fault(p);return false;}
    /* Serialized, bounded state publication only; never call hardware here. */
    p->q.leased=false;p->guard=trial;p->partial=w->partial;
    p->last_rx=w->event.tick;p->has_rx=true;
    for(size_t i=0;i<w->count;i++){
        const pipe_record *r=&w->records[i];
        if(r->value.kind==CAND_VEHICLE_TARGET||r->value.kind==CAND_LEADER_TARGET){
            p->target=*r;p->has_target=true;
        }else p->requests[p->count++]=*r;
    }
    return true;
}
/* Model-local consumption only. A popped request is NOT executed or acked.
 * An external executor must still fence authority and I/O after taking it.
 */
static inline bool pipe_pop_request(pipe_review *p,uint32_t now,pipe_record *out) {
    pipe_poll(p,now);
    if(!p->q.armed||!p->count)return false;
    *out=p->requests[0];--p->count;
    memmove(p->requests,p->requests+1,p->count*sizeof p->requests[0]);return true;
}
#endif
