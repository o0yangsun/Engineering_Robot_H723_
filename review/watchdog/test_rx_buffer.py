"""Host test of actual CDC callback and serialized snapshot ownership model."""
from pathlib import Path
import re
import subprocess
import tempfile

here=Path(__file__).resolve().parent
root=here.parents[1]
source=(root/"USB_DEVICE/App/usbd_cdc_if.c").read_text(encoding="utf-8")
hdr=(root/"USB_DEVICE/App/usbd_cdc_if.h").read_text(encoding="utf-8")
cap=int(re.search(r"#define\s+APP_RX_DATA_SIZE\s+(\d+)",hdr)[1])
sig="static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
i=source.index(sig+"\n{")
callback=source[i:source.index("\n}",i)+2]
preamble=r"""
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#include "rx_queue_review.h"
#define USBD_OK 0
static uint8_t USB_Received_Data[APP_RX_DATA_SIZE], UserRxBufferHS[APP_RX_DATA_SIZE];
static uint32_t USB_Received_Len;
static uint8_t USB_Data_Ready_Flag;
static int hUsbDeviceHS;
static void USBD_CDC_SetRxBuffer(int *h,uint8_t *p) { (void)h; (void)p; }
static void USBD_CDC_ReceivePacket(int *h) { (void)h; }
"""
body=r"""
int main(void) {
    uint8_t first[]={1,2,3}, second[]={4,5,6,7};
    uint32_t n=sizeof first;
    assert(CDC_Receive_HS(first,&n)==0 && USB_Data_Ready_Flag);
    n=sizeof second; assert(CDC_Receive_HS(second,&n)==0);
    /* Reproduce the single-slot overwrite without any concurrency. */
    assert(USB_Received_Len==sizeof second && USB_Received_Data[0]==4);
    n=APP_RX_DATA_SIZE+1; assert(CDC_Receive_HS(second,&n)==0);
    assert(USB_Data_Ready_Flag && USB_Received_Len==sizeof second);
    rx_queue q={0}; rx_event e={0}; rx_reset(&q,1);
    assert(rx_push(&q,1,first,sizeof first)); first[0]=99;
    assert(rx_push(&q,1,second,sizeof second)); second[0]=99;
    assert(rx_pop(&q,&e) && e.epoch==1 && e.len==3 && e.data[0]==1);
    assert(rx_pop(&q,&e) && e.len==4 && e.data[0]==4);
    assert(!rx_pop(&q,&e));
    assert(rx_push(&q,1,first,sizeof first));
    assert(rx_push(&q,1,second,sizeof second));
    assert(!rx_push(&q,1,first,sizeof first) && !q.armed && !rx_pop(&q,&e));
    rx_reset(&q,2); assert(!rx_push(&q,1,first,sizeof first));
    assert(rx_push(&q,2,first,sizeof first));
    rx_reset(&q,3); assert(!rx_pop(&q,&e));
    assert(!rx_push(&q,3,first,RX_CAPACITY+1) && !q.armed);
    puts("CDC overwrite reproduced; serialized RX snapshots, overflow and epoch reset passed");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    c=Path(d)/"test.c"; exe=Path(d)/"test"
    c.write_text(f"#define APP_RX_DATA_SIZE {cap}\n"+preamble+"\n"+callback+"\n"+body)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all","-I",str(here),str(c),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
