#include "rx_pipeline_review.h"
#include <assert.h>
#include <stdio.h>
static pipe_review p;
static pipe_work w;
static uint8_t a[33]={255,5,33,27},b[33]={255,5,33,27};
static uint8_t l[35]={255,5,97,29},hold[7]={255,5,99,1,1};
static uint8_t enable[7]={255,5,98,1,1},beep[9]={255,5,100,3,2,3,1};
static void checksum(uint8_t *f,size_t n){
    uint8_t s=0,c=0;
    for(size_t i=0;i<n-2;i++){s=(uint8_t)(s+f[i]);c=(uint8_t)(c+s);}
    f[n-2]=s;f[n-1]=c;
}
static void start(bool vehicle){
    assert(pipe_init(&p,vehicle,20));assert(pipe_rearm(&p,1));
}
static bool ingest(uint32_t tick,uint32_t now,const uint8_t *f,size_t n){
    if(!n)return true;
    assert(pipe_push(&p,p.q.epoch,tick,f,n));
    if(!pipe_take(&p,now,&w))return false;
    pipe_parse(&w);return pipe_commit(&p,now,&w);
}
static void retained(const uint8_t *f,size_t n){
    assert(p.has_target&&p.target.len==n&&!memcmp(p.target.bytes,f,n));
}
int main(void){
    a[4]=10;a[28]=216;a[29]=1;a[30]=6;checksum(a,33);
    b[4]=20;b[28]=40;b[29]=1;b[30]=0;checksum(b,33);
    l[4]=25;l[32]=1;checksum(l,35);checksum(hold,7);checksum(enable,7);checksum(beep,9);
    unsigned split_count=0;
    for(size_t i=0;i<=33;i++){
        start(true);
        assert(ingest(1,1,a,i));
        assert(ingest(2,2,a+i,33-i));retained(a,33);
        assert(p.guard.last==(i?1u:2u));++split_count;
    }
    uint8_t joined[58];
    memcpy(joined,l,35);memcpy(joined+35,hold,7);memcpy(joined+42,enable,7);memcpy(joined+49,beep,9);
    for(size_t i=0;i<=sizeof joined;i++){
        start(false);
        assert(ingest(1,1,joined,i));assert(ingest(2,2,joined+i,sizeof joined-i));
        retained(l,35);assert(p.count==3);
        pipe_record r;
        assert(pipe_pop_request(&p,3,&r)&&r.value.kind==CAND_HOLD_REQUEST);
        assert(pipe_pop_request(&p,3,&r)&&r.value.kind==CAND_ENABLE_REQUEST);
        assert(pipe_pop_request(&p,3,&r)&&r.value.kind==CAND_BEEP_REQUEST);
        assert(!pipe_pop_request(&p,3,&r));retained(l,35);++split_count;
    }
    /* Valid frame followed by corrupt frame: no partial publication. */
    start(true);assert(ingest(1,1,a,33));
    uint8_t mix[66];memcpy(mix,b,33);memcpy(mix+33,b,33);mix[65]^=1;
    assert(!ingest(2,2,mix,66));retained(a,33);assert(!p.q.armed);
    /* A fragment may not become fresh when its tail arrives. */
    start(true);assert(ingest(1,1,a,33));
    assert(ingest(2,2,b,10));assert(!ingest(22,22,b+10,23));retained(a,33);
    start(true);assert(ingest(1,1,a,33));
    assert(pipe_push(&p,1,2,b,33));assert(pipe_take(&p,2,&w));pipe_parse(&w);
    assert(pipe_push(&p,1,3,b,33));assert(pipe_push(&p,1,3,b,33));
    assert(!pipe_push(&p,1,3,b,33));assert(!pipe_commit(&p,4,&w));retained(a,33);
    assert(pipe_rearm(&p,2));assert(!pipe_commit(&p,4,&w));retained(a,33);
    assert(!pipe_push(&p,1,4,b,33));assert(ingest(4,4,b,33));retained(b,33);
    assert(!pipe_commit(&p,4,&w));
    /* Detached parsing expires before commit, even without first target. */
    start(true);assert(pipe_push(&p,1,1,a,33));assert(pipe_take(&p,1,&w));pipe_parse(&w);
    assert(!pipe_commit(&p,21,&w)&&!p.has_target);
    /* Cross-role frame and unknown/invalid frames are outside contract. */
    start(true);assert(!ingest(1,1,l,35)&&!p.has_target);
    start(false);assert(!ingest(1,1,a,33)&&!p.has_target);
    /* Requests do not refresh target watchdog and are not cached targets. */
    start(false);assert(ingest(1,1,l,35));assert(ingest(10,10,hold,7));
    assert(p.guard.last==1&&p.count==1);pipe_poll(&p,21);
    retained(l,35);assert(!p.q.armed&&!p.count);
    assert(pipe_rearm(&p,2));pipe_record r;assert(!pipe_pop_request(&p,22,&r));
    assert(ingest(22,22,enable,7));assert(p.guard.state==WD_WAIT);
    assert(pipe_pop_request(&p,22,&r)&&r.value.kind==CAND_ENABLE_REQUEST);
    assert(!pipe_pop_request(&p,22,&r));retained(l,35);
    /* Duplicate wire requests are separate events in this candidate,
       not replay-proof. Popping one never repeats it via target hold. */
    assert(ingest(23,23,hold,7));assert(ingest(23,23,hold,7));assert(p.count==2);
    assert(pipe_pop_request(&p,23,&r));assert(pipe_pop_request(&p,23,&r));
    assert(!pipe_pop_request(&p,23,&r));
    /* Bounded batch and pending-request overflow fail the whole batch. */
    uint8_t many[63];for(unsigned i=0;i<9;i++)memcpy(many+7*i,hold,7);
    start(false);assert(!ingest(1,1,many,sizeof many)&&!p.count);
    start(false);assert(ingest(1,1,many,56)&&p.count==8);
    assert(!ingest(2,2,hold,7)&&!p.count);
    /* Tick wrap and oldest receipt timestamp. */
    start(true);assert(ingest(UINT32_MAX-2,UINT32_MAX-2,a,10));
    assert(ingest(1,1,a+10,23));retained(a,33);assert(p.guard.last==UINT32_MAX-2);
    pipe_poll(&p,17);assert(!p.q.armed);retained(a,33);
    /* Request expiry before first target. */
    start(false);assert(ingest(1,1,hold,7));
    assert(!pipe_pop_request(&p,21,&r)&&!p.q.armed);
    /* Timestamp regression rejects instead of restamping. */
    start(true);assert(ingest(10,10,a,33));assert(!ingest(9,11,b,33));retained(a,33);
    printf("RX pipeline: %u split boundaries; atomic batch, oldest fragment, fault fencing, request isolation PASS\n",split_count);
    return 0;
}
