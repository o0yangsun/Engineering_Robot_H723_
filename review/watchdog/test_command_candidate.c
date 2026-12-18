/* Host-only complete-frame decoder and unchanged-output rejection tests. */
#include "command_candidate_review.h"
#include <assert.h>
#include <stdio.h>
static void check(uint8_t *p,size_t n) {
    uint8_t s=0,a=0;
    for(size_t i=0;i<n-2;i++){s=(uint8_t)(s+p[i]);a=(uint8_t)(a+s);}
    p[n-2]=s;p[n-1]=a;
}
int main(void) {
    command_candidate c={0},before;
    uint8_t car[33]={255,5,33,27};
    car[4]=0;car[5]=0;car[6]=0;car[7]=128; /* INT32_MIN */
    car[8]=255;car[9]=255;car[10]=255;car[11]=127;
    car[28]=156;car[29]=1;car[30]=6;check(car,33);
    assert(cand_decode(car,33,&c)&&c.kind==CAND_VEHICLE_TARGET);
    assert(c.angle[0]==INT32_MIN&&c.angle[1]==INT32_MAX&&c.effort==-100&&c.control==1&&c.process==6);
    before=c;
    for(size_t i=0;i<33;i++){
        car[i]^=1;assert(!cand_decode(car,33,&c));assert(!memcmp(&c,&before,sizeof c));car[i]^=1;
    }
    for(size_t n=0;n<33;n++){assert(!cand_decode(car,n,&c));assert(!memcmp(&c,&before,sizeof c));}
    for(unsigned t=101;t<=155;t++){
        car[28]=(uint8_t)t;check(car,33);assert(!cand_decode(car,33,&c));assert(!memcmp(&c,&before,sizeof c));
    }
    uint8_t leader[35]={255,5,97,29};leader[32]=1;check(leader,35);
    assert(cand_decode(leader,35,&c)&&c.kind==CAND_LEADER_TARGET&&c.flag==1);
    uint8_t enable[7]={255,5,98,1,1};check(enable,7);
    assert(cand_decode(enable,7,&c)&&c.kind==CAND_ENABLE_REQUEST&&c.flag==1);
    enable[4]=0;check(enable,7);assert(cand_decode(enable,7,&c)&&c.flag==0);
    uint8_t hold[7]={255,5,99,1,1};check(hold,7);
    assert(cand_decode(hold,7,&c)&&c.kind==CAND_HOLD_REQUEST);
    uint8_t beep[9]={255,5,100,3,2,3,1};check(beep,9);
    assert(cand_decode(beep,9,&c)&&c.kind==CAND_BEEP_REQUEST&&c.code==2&&c.repeat==3&&c.drive==1);
    before=c;
    uint8_t unknown[7]={255,5,18,1,0};check(unknown,7);
    assert(!cand_decode(unknown,7,&c)&&!memcmp(&c,&before,sizeof c));
    leader[3]=25;check(leader,31);assert(!cand_decode(leader,31,&c));
    puts("pure candidates: five message IDs, signed bounds, 121 corrupt/truncated/effort cases PASS");
    return 0;
}
