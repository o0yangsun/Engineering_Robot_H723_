/* Review-only pure decoder for known arm/leader message formats.
 * No global state, I/O, authority or application-side effects.
 * The caller must separately fence/authorize candidate publication.
 * Vehicle chassis/keyboard/voice are deliberately outside this scope.
 */
#ifndef COMMAND_CANDIDATE_REVIEW_H
#define COMMAND_CANDIDATE_REVIEW_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
typedef enum { CAND_VEHICLE_TARGET, CAND_LEADER_TARGET, CAND_ENABLE_REQUEST,
               CAND_HOLD_REQUEST, CAND_BEEP_REQUEST } cand_kind;
typedef struct {
    cand_kind kind;
    int32_t angle[7];
    int16_t effort;
    uint8_t control,process,flag,code,repeat,drive;
} command_candidate;
static inline int32_t cand_i32(const uint8_t *p) {
    uint32_t u=(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
    return u<=INT32_MAX?(int32_t)u:-1-(int32_t)(UINT32_MAX-u);
}
static inline bool cand_decode(const uint8_t *p,size_t n,command_candidate *out) {
    if(!p||!out||n<6||p[0]!=255||p[1]!=5||n!=(size_t)p[3]+6) return false;
    uint8_t s=0,a=0;
    for(size_t i=0;i<n-2;i++){s=(uint8_t)(s+p[i]);a=(uint8_t)(a+s);}
    if(p[n-2]!=s||p[n-1]!=a) return false;
    command_candidate c={0};
    switch(p[2]){
    case 0x21:
        if(p[3]!=27) return false;
        c.kind=CAND_VEHICLE_TARGET;
        for(unsigned i=0;i<6;i++)c.angle[i]=cand_i32(p+4+4*i);
        c.effort=p[28]<=127?(int16_t)p[28]:(int16_t)p[28]-256;
        if(c.effort< -100||c.effort>100) return false;
        c.control=p[29];c.process=p[30];break;
    case 0x61:
        if(p[3]!=29) return false;
        c.kind=CAND_LEADER_TARGET;
        for(unsigned i=0;i<7;i++)c.angle[i]=cand_i32(p+4+4*i);
        c.flag=p[32];break;
    case 0x62:
        if(p[3]!=1) return false;
        c.kind=CAND_ENABLE_REQUEST;c.flag=(uint8_t)(p[4]!=0);break;
    case 0x63:
        if(p[3]!=1) return false;
        c.kind=CAND_HOLD_REQUEST;break;
    case 0x64:
        if(p[3]!=3) return false;
        c.kind=CAND_BEEP_REQUEST;c.code=p[4];c.repeat=p[5];c.drive=p[6];break;
    default:return false;
    }
    /* Only successful decoding replaces caller-owned output. */
    *out=c;return true;
}
#endif
