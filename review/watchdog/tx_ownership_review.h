/* Review-only TX ownership. External serialization required.
 * Driver must retain the immutable buffer until completion or proven
 * endpoint quiescence; synthetic tokens are not provided by the ST stack.
 */
#ifndef TX_OWNERSHIP_REVIEW_H
#define TX_OWNERSHIP_REVIEW_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define TX_REVIEW_CAP 65u
typedef enum { TXR_IDLE, TXR_IN_FLIGHT, TXR_QUARANTINE } txr_state;
typedef struct {
    txr_state state;
    uint32_t token;
    size_t len;
    uint8_t data[TX_REVIEW_CAP];
} txr_slot;
static inline bool txr_prepare(txr_slot *s,const uint8_t *p,size_t n,uint32_t *token) {
    if(s->state!=TXR_IDLE || !p || !n || n>TX_REVIEW_CAP || s->token==UINT32_MAX) return false;
    memcpy(s->data,p,n);s->len=n;++s->token;*token=s->token;s->state=TXR_IN_FLIGHT;return true;
}
static inline bool txr_complete(txr_slot *s,uint32_t token) {
    if(s->state!=TXR_IN_FLIGHT || token!=s->token) return false;
    s->state=TXR_IDLE;return true;
}
static inline void txr_uncertain(txr_slot *s) {
    if(s->state==TXR_IN_FLIGHT) s->state=TXR_QUARANTINE;
}
/* Only after external proof no old endpoint read/completion remains.
 * Never reset token on ordinary link reset. */
static inline bool txr_quiesced(txr_slot *s,bool proven) {
    if(!proven || s->state!=TXR_QUARANTINE) return false;
    s->state=TXR_IDLE;return true;
}
#endif
