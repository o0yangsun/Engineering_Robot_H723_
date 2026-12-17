/* Serialized host model only: actual ISR/task locking is not implemented.
 * Overflow invalidates the queued events; a new session is required.
 */
#ifndef RX_QUEUE_REVIEW_H
#define RX_QUEUE_REVIEW_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define RX_CAPACITY 2048u
#define RX_SLOTS 2u
typedef struct { uint32_t epoch; size_t len; uint8_t data[RX_CAPACITY]; } rx_event;
typedef struct { rx_event slots[RX_SLOTS]; size_t head,count; uint32_t epoch; bool armed; } rx_queue;
static inline void rx_reset(rx_queue *q,uint32_t epoch) {
    q->head=0; q->count=0; q->epoch=epoch; q->armed=true;
}
static inline void rx_fault(rx_queue *q) { q->head=0; q->count=0; q->armed=false; }
static inline bool rx_push(rx_queue *q,uint32_t epoch,const uint8_t *p,size_t n) {
    if (!q->armed || epoch!=q->epoch) return false;
    if (!n) return false;
    if (n>RX_CAPACITY || q->count==RX_SLOTS) { rx_fault(q); return false; }
    rx_event *e=&q->slots[(q->head+q->count)%RX_SLOTS];
    e->epoch=epoch; e->len=n; memcpy(e->data,p,n); ++q->count; return true;
}
static inline bool rx_pop(rx_queue *q,rx_event *out) {
    if (!q->armed || !q->count) return false;
    *out=q->slots[q->head]; q->head=(q->head+1)%RX_SLOTS; --q->count; return true;
}
#endif
