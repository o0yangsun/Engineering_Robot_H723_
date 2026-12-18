#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "usb_cdc_rx_queue.h"

static usb_cdc_rx_queue_t queue;
static uint8_t dtr_known;
static uint8_t last_dtr;

static void expect_reset(uint32_t expected_epoch)
{
    uint32_t epoch = 0u;
    usb_cdc_rx_event_t event;
    assert(usb_cdc_rx_take_fault_task(&queue, &epoch));
    assert(epoch == expected_epoch);
    assert(!usb_cdc_rx_pop_task(&queue, &event));
}

int main(void)
{
    const uint8_t old_packet[] = {0xFFu, 0x05u, 0x21u};
    usb_cdc_rx_event_t event;
    uint32_t epoch = 0u;
    usb_cdc_rx_init(&queue);

    assert(usb_cdc_rx_push_isr(&queue, 10u, old_packet, sizeof old_packet));
    assert(usb_cdc_rx_note_dtr_state_isr(&queue, 0x0001u, &dtr_known, &last_dtr));
    expect_reset(2u);

    assert(!usb_cdc_rx_note_dtr_state_isr(&queue, 0x0001u, &dtr_known, &last_dtr));
    assert(!usb_cdc_rx_note_dtr_state_isr(&queue, 0x0003u, &dtr_known, &last_dtr));
    assert(!usb_cdc_rx_take_fault_task(&queue, &epoch) && epoch == 2u);

    assert(usb_cdc_rx_push_isr(&queue, 20u, old_packet, sizeof old_packet));
    assert(usb_cdc_rx_note_dtr_state_isr(&queue, 0x0000u, &dtr_known, &last_dtr));
    expect_reset(3u);

    assert(usb_cdc_rx_push_isr(&queue, 30u, old_packet, sizeof old_packet));
    assert(usb_cdc_rx_note_dtr_state_isr(&queue, 0x0001u, &dtr_known, &last_dtr));
    expect_reset(4u);

    assert(usb_cdc_rx_push_isr(&queue, 40u, old_packet, sizeof old_packet));
    assert(!usb_cdc_rx_note_dtr_state_isr(&queue, 0x0003u, &dtr_known, &last_dtr));
    assert(!usb_cdc_rx_take_fault_task(&queue, &epoch) && epoch == 4u);
    assert(usb_cdc_rx_pop_task(&queue, &event));
    assert(event.epoch == 4u && event.tick_ms == 40u);
    assert(event.len == sizeof old_packet && event.data[0] == old_packet[0]);

    puts("CDC DTR session boundary: DTR changes flush old packets and advance epoch; RTS-only changes do not PASS");
    return 0;
}
