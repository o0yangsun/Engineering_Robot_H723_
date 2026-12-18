/* Single-producer (USB OTG ISR) / single-consumer (task) CDC packet queue.
 * Queue overflow, USB reset/disconnect, or a CDC DTR session transition is latched.
 * The task must call
 * usb_cdc_rx_take_fault_task() with the USB IRQ masked (FreeRTOS critical
 * section); it flushes pending packets, increments the transport epoch and
 * preserves the caller's last accepted command state.
 *
 * This module never calls RTOS APIs and never performs motor or USB I/O.
 */
#ifndef USB_CDC_RX_QUEUE_H
#define USB_CDC_RX_QUEUE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdatomic.h>

#define USB_CDC_RX_PACKET_SIZE 64u
#define USB_CDC_RX_QUEUE_DEPTH 32u
#define USB_CDC_RX_QUEUE_MASK (USB_CDC_RX_QUEUE_DEPTH - 1u)

#if (USB_CDC_RX_QUEUE_DEPTH & USB_CDC_RX_QUEUE_MASK) != 0
#error "USB_CDC_RX_QUEUE_DEPTH must be a power of two"
#endif
#if ATOMIC_INT_LOCK_FREE != 2
#error "CDC ISR queue requires lock-free unsigned int atomics"
#endif
_Static_assert(sizeof(atomic_uint) == sizeof(uint32_t),
               "CDC queue indexes must be 32-bit atomics");

typedef struct {
    uint32_t tick_ms;
    uint32_t epoch;
    uint16_t len;
    uint8_t data[USB_CDC_RX_PACKET_SIZE];
} usb_cdc_rx_event_t;

typedef struct {
    atomic_uint head;          /* producer-owned */
    atomic_uint tail;          /* consumer-owned */
    atomic_uint epoch;
    atomic_uint overflow_latched;
    atomic_uint link_reset_latched;
    usb_cdc_rx_event_t slots[USB_CDC_RX_QUEUE_DEPTH];
} usb_cdc_rx_queue_t;

static inline void usb_cdc_rx_init(usb_cdc_rx_queue_t *q)
{
    if (q == NULL) return;
    atomic_init(&q->head, 0u);
    atomic_init(&q->tail, 0u);
    atomic_init(&q->epoch, 1u);
    atomic_init(&q->overflow_latched, 0u);
    atomic_init(&q->link_reset_latched, 0u);
}

static inline bool usb_cdc_rx_push_isr(usb_cdc_rx_queue_t *q,
                                        uint32_t tick_ms,
                                        const uint8_t *data,
                                        size_t len)
{
    if (q == NULL) return false;
    if (len == 0u) return true; /* Ignore USB ZLPs. */
    if (data == NULL || len > USB_CDC_RX_PACKET_SIZE) {
        atomic_store_explicit(&q->overflow_latched, 1u, memory_order_release);
        return false;
    }

    const uint32_t head = atomic_load_explicit(&q->head, memory_order_relaxed);
    const uint32_t next = (head + 1u) & USB_CDC_RX_QUEUE_MASK;
    const uint32_t tail = atomic_load_explicit(&q->tail, memory_order_acquire);
    if (next == tail) {
        atomic_store_explicit(&q->overflow_latched, 1u, memory_order_release);
        return false;
    }

    usb_cdc_rx_event_t *slot = &q->slots[head];
    slot->tick_ms = tick_ms;
    slot->epoch = atomic_load_explicit(&q->epoch, memory_order_relaxed);
    slot->len = (uint16_t)len;
    memcpy(slot->data, data, len);
    atomic_store_explicit(&q->head, next, memory_order_release);
    return true;
}

static inline bool usb_cdc_rx_pop_task(usb_cdc_rx_queue_t *q,
                                        usb_cdc_rx_event_t *out)
{
    if (q == NULL || out == NULL) return false;
    const uint32_t tail = atomic_load_explicit(&q->tail, memory_order_relaxed);
    const uint32_t head = atomic_load_explicit(&q->head, memory_order_acquire);
    if (tail == head) return false;

    *out = q->slots[tail];
    atomic_store_explicit(&q->tail, (tail + 1u) & USB_CDC_RX_QUEUE_MASK,
                          memory_order_release);
    return true;
}

/* Safe in the USB ISR: a single atomic latch only. */
static inline void usb_cdc_rx_note_link_reset_isr(usb_cdc_rx_queue_t *q)
{
    if (q != NULL)
        atomic_store_explicit(&q->link_reset_latched, 1u, memory_order_release);
}

/* Called from CDC_Control_HS in USB control-request context (USB IRQ).
 * DTR is bit 0 of CDC_SET_CONTROL_LINE_STATE; RTS-only changes are ignored.
 * The first observed state and every later DTR transition fence the receive
 * stream without changing the last command accepted by the consumer task. */
static inline bool usb_cdc_rx_note_dtr_state_isr(usb_cdc_rx_queue_t *q,
                                                  uint16_t control_line_state,
                                                  uint8_t *state_known,
                                                  uint8_t *last_dtr)
{
    if (q == NULL || state_known == NULL || last_dtr == NULL)
        return false;
    const uint8_t dtr = (control_line_state & 0x0001u) != 0u ? 1u : 0u;
    if (*state_known == 0u || *last_dtr != dtr) {
        *state_known = 1u;
        *last_dtr = dtr;
        usb_cdc_rx_note_link_reset_isr(q);
        return true;
    }
    return false;
}

/* Call only from the consumer task while the USB IRQ is masked. */
static inline bool usb_cdc_rx_take_fault_task(usb_cdc_rx_queue_t *q,
                                               uint32_t *new_epoch)
{
    if (q == NULL) return false;
    const bool fault =
        atomic_load_explicit(&q->overflow_latched, memory_order_acquire) != 0u ||
        atomic_load_explicit(&q->link_reset_latched, memory_order_acquire) != 0u;

    if (fault) {
        const uint32_t head = atomic_load_explicit(&q->head, memory_order_acquire);
        atomic_store_explicit(&q->tail, head, memory_order_release);
        atomic_store_explicit(&q->overflow_latched, 0u, memory_order_relaxed);
        atomic_store_explicit(&q->link_reset_latched, 0u, memory_order_relaxed);

        uint32_t epoch = atomic_load_explicit(&q->epoch, memory_order_relaxed) + 1u;
        if (epoch == 0u) epoch = 1u;
        atomic_store_explicit(&q->epoch, epoch, memory_order_release);
    }

    if (new_epoch != NULL)
        *new_epoch = atomic_load_explicit(&q->epoch, memory_order_acquire);
    return fault;
}

#endif /* USB_CDC_RX_QUEUE_H */
