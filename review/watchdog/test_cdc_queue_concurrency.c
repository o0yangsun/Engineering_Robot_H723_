/* Direct pthread SPSC stress test for the production CDC queue header. */
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include "usb_cdc_rx_queue.h"

#define TEST_EVENTS 100000u

static usb_cdc_rx_queue_t queue;
static atomic_uint consumer_error;

static void encode_u32(uint32_t value, uint8_t out[4])
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    out[3] = (uint8_t)(value >> 24);
}

static uint32_t decode_u32(const uint8_t in[4])
{
    return (uint32_t)in[0] |
           ((uint32_t)in[1] << 8) |
           ((uint32_t)in[2] << 16) |
           ((uint32_t)in[3] << 24);
}

static void *producer_thread(void *unused)
{
    (void)unused;
    for (uint32_t sequence = 1u; sequence <= TEST_EVENTS; ++sequence)
    {
        uint8_t bytes[4];
        encode_u32(sequence, bytes);

        /* Wait before attempting push so this test exercises ordering, not the
         * deliberate production overflow/fault path. A single producer owns head. */
        for (;;)
        {
            const uint32_t head = atomic_load_explicit(&queue.head, memory_order_relaxed);
            const uint32_t tail = atomic_load_explicit(&queue.tail, memory_order_acquire);
            if (((head + 1u) & USB_CDC_RX_QUEUE_MASK) != tail)
                break;
            sched_yield();
        }

        if (!usb_cdc_rx_push_isr(&queue, sequence, bytes, sizeof bytes))
        {
            atomic_store_explicit(&consumer_error, 1u, memory_order_relaxed);
            return NULL;
        }
    }
    return NULL;
}

static void *consumer_thread(void *unused)
{
    (void)unused;
    for (uint32_t expected = 1u; expected <= TEST_EVENTS; ++expected)
    {
        usb_cdc_rx_event_t event;
        while (!usb_cdc_rx_pop_task(&queue, &event))
            sched_yield();

        if (event.epoch != 1u || event.tick_ms != expected ||
            event.len != 4u || decode_u32(event.data) != expected)
        {
            atomic_store_explicit(&consumer_error, expected, memory_order_relaxed);
            return NULL;
        }
    }
    return NULL;
}

int main(void)
{
    pthread_t producer, consumer;
    usb_cdc_rx_event_t event;
    uint32_t epoch = 0u;

    usb_cdc_rx_init(&queue);
    assert(pthread_create(&consumer, NULL, consumer_thread, NULL) == 0);
    assert(pthread_create(&producer, NULL, producer_thread, NULL) == 0);
    assert(pthread_join(producer, NULL) == 0);
    assert(pthread_join(consumer, NULL) == 0);
    assert(atomic_load_explicit(&consumer_error, memory_order_relaxed) == 0u);
    assert(!usb_cdc_rx_pop_task(&queue, &event));
    assert(!usb_cdc_rx_take_fault_task(&queue, &epoch));
    assert(epoch == 1u);
    puts("production CDC SPSC queue: 100000 concurrent packet snapshots ordered and intact PASS");
    return 0;
}
