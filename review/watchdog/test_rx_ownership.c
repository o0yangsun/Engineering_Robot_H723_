/* Host pthread tests of the external serialization and lease contract. */
#include "rx_ownership_review.h"
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
static own_queue q;
static own_candidate held;
static pthread_mutex_t lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv=PTHREAD_COND_INITIALIZER;
static unsigned phase,scenario,accepted,rejected;
static const uint8_t first[33]={255,5,33,27,1};
static const uint8_t second[33]={255,5,33,27,2};
static own_candidate candidate(const own_event *e) {
    own_candidate c={.epoch=e->epoch,.seq=e->seq};
    assert(e->len==sizeof c.bytes);
    memcpy(c.bytes,e->data,e->len);return c;
}
static void *consumer(void *unused) {
    (void)unused;
    pthread_mutex_lock(&lock);
    while(phase!=1) pthread_cond_wait(&cv,&lock);
    own_event e;
    assert(own_take(&q,10,20,&e));
    phase=2;pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&lock);
    /* Model parsing outside the serialization domain. */
    own_candidate c=candidate(&e);
    pthread_mutex_lock(&lock);
    while(phase!=3) pthread_cond_wait(&cv,&lock);
    assert(!memcmp(e.data,first,sizeof first));
    bool ok=own_commit(&q,scenario==3?30:12,20,&c,true,&held);
    if(scenario==0){assert(ok);++accepted;}
    else {assert(!ok);++rejected;}
    phase=4;pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&lock);
    return NULL;
}
static void *producer(void *unused) {
    (void)unused;
    pthread_mutex_lock(&lock);
    uint8_t scratch[33];memcpy(scratch,first,33);
    assert(own_push(&q,1,10,scratch,33));
    memset(scratch,0,33); /* driver immediately reuses source */
    phase=1;pthread_cond_broadcast(&cv);
    while(phase!=2) pthread_cond_wait(&cv,&lock);
    if(scenario==0) {
        assert(own_push(&q,1,11,second,33));
        assert(own_push(&q,1,11,second,33));
    } else if(scenario==1) {
        assert(own_push(&q,1,11,second,33));
        assert(own_push(&q,1,11,second,33));
        assert(!own_push(&q,1,11,second,33)); /* overflow fences lease */
    } else if(scenario==2) {
        assert(own_rearm(&q,2));
        assert(!own_push(&q,1,11,second,33));
        assert(own_push(&q,2,11,second,33));
    } else if(scenario==4) {
        own_fault(&q); /* disconnect while parsing */
    }
    phase=3;pthread_cond_broadcast(&cv);
    while(phase!=4) pthread_cond_wait(&cv,&lock);
    pthread_mutex_unlock(&lock);
    return NULL;
}
int main(void) {
    /* Directed boundary tests, independent of scheduler timing. */
    own_event e;own_candidate c;
    assert(!own_push(&q,0,0,first,33));
    assert(own_rearm(&q,UINT32_MAX));
    assert(!own_rearm(&q,UINT32_MAX));
    assert(!own_rearm(&q,UINT32_MAX-1));
    assert(own_push(&q,UINT32_MAX,UINT32_MAX-2,first,33));
    assert(own_take(&q,1,10,&e)); /* tick wrap */
    assert(!own_take(&q,1,10,&e)); /* one outstanding lease */
    c=candidate(&e);assert(own_commit(&q,2,10,&c,true,&held));
    assert(!own_commit(&q,2,10,&c,true,&held));
    assert(own_rearm(&q,0)); /* epoch wrap */
    assert(!own_push(&q,UINT32_MAX,3,second,33));
    assert(own_push(&q,0,3,second,33));
    assert(own_take(&q,4,10,&e));c=candidate(&e);
    assert(!own_commit(&q,4,10,&c,false,&held));
    assert(!memcmp(held.bytes,first,33));
    assert(own_push(&q,0,5,second,33));
    assert(!own_take(&q,15,10,&e)); /* exact age boundary */
    assert(!q.armed && !memcmp(held.bytes,first,33));
    assert(own_rearm(&q,1));
    uint8_t large[OWN_CAP];memset(large,0xab,sizeof large);
    assert(own_push(&q,1,16,large,sizeof large));
    assert(own_take(&q,16,10,&e) && e.len==OWN_CAP);
    assert(!memcmp(large,e.data,sizeof large));
    own_fault(&q);
    assert(own_rearm(&q,2));
    assert(!own_push(&q,2,17,large,OWN_CAP+1) && !q.armed);
    assert(own_rearm(&q,3));q.next_seq=UINT32_MAX;
    assert(!own_push(&q,3,17,first,33) && !q.armed);
    assert(!own_fresh(1,2,10)); /* future tick */
    assert(!own_fresh(1,1,0));
    assert(!own_fresh(1,1,UINT32_C(0x80000000)));
    puts("ownership boundaries: PASS");
    /* Explicit two-thread schedules force a producer intervention while
       the consumer owns a detached snapshot. Repeat each 100 times. */
    for(unsigned i=0;i<500;i++){
        memset(&q,0,sizeof q);assert(own_rearm(&q,1));
        memset(&held,0,sizeof held);memcpy(held.bytes,second,33);
        phase=0;scenario=i%5;
        pthread_t p,t;
        assert(!pthread_create(&p,NULL,producer,NULL));
        assert(!pthread_create(&t,NULL,consumer,NULL));
        assert(!pthread_join(p,NULL));assert(!pthread_join(t,NULL));
        assert(!memcmp(held.bytes,scenario==0?first:second,33));
        if(scenario==0){assert(q.count==2);assert(own_take(&q,12,20,&e));c=candidate(&e);assert(own_commit(&q,12,20,&c,true,&held));}
        if(scenario==2){assert(q.epoch==2&&q.count==1);assert(own_take(&q,12,20,&e));c=candidate(&e);assert(own_commit(&q,12,20,&c,true,&held));}
    }
    assert(accepted==100&&rejected==400);
    printf("ownership: 500 forced pthread interleavings; %u valid commits, %u stale leases rejected; PASS\n",accepted,rejected);
    printf("host sizes: queue=%zu event=%zu candidate=%zu bytes\n",sizeof(own_queue),sizeof(own_event),sizeof(own_candidate));
    return 0;
}
