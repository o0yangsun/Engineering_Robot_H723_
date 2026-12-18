"""Actual CDC transmit wrapper, delayed-driver model, and isolated TX ownership."""
from pathlib import Path
import subprocess,tempfile
here=Path(__file__).resolve().parent
root=here.parents[1]
source=(root/"USB_DEVICE/App/usbd_cdc_if.c").read_text()
sig="uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len)"
i=source.index(sig+"\n{")
wrapper=source[i:source.index("\n}",i)+2]
preamble=r"""
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "tx_ownership_review.h"
#define USBD_OK 0
#define USBD_BUSY 1
typedef struct {unsigned TxState;} USBD_CDC_HandleTypeDef;
static USBD_CDC_HandleTypeDef cdc;
static struct {void *pClassData;} hUsbDeviceHS={&cdc};
static uint8_t *pending;
static uint16_t pending_len;
static void USBD_CDC_SetTxBuffer(void *d,uint8_t *p,uint16_t n) {
    (void)d;pending=p;pending_len=n;
}
static uint8_t USBD_CDC_TransmitPacket(void *d) {
    (void)d;cdc.TxState=1;return USBD_OK;
}
"""
body=r"""
int main(void) {
    uint8_t report[65],first[65],next[65];
    memset(first,0x11,sizeof first);memset(next,0x22,sizeof next);
    memcpy(report,first,sizeof report);
    assert(CDC_Transmit_HS(report,sizeof report)==USBD_OK);
    /* The report builder mutates the same buffer before its busy check.
       Delayed driver consumption sees changed bytes, even on BUSY. */
    memcpy(report,next,sizeof report);
    assert(CDC_Transmit_HS(report,sizeof report)==USBD_BUSY);
    assert(pending_len==sizeof first && memcmp(pending,first,sizeof first)!=0);
    assert(!memcmp(pending,next,sizeof next));
    puts("actual CDC wrapper: delayed-read overwrite reproduced");
    cdc.TxState=0;
    txr_slot s={0};uint32_t token,old;
    assert(txr_prepare(&s,first,sizeof first,&token));
    old=token;
    assert(CDC_Transmit_HS(s.data,(uint16_t)s.len)==USBD_OK);
    memset(first,0x33,sizeof first);
    assert(!txr_prepare(&s,next,sizeof next,&token));
    for(size_t j=0;j<sizeof s.data;j++)assert(pending[j]==0x11);
    assert(!txr_complete(&s,old+1));
    txr_uncertain(&s);
    assert(!txr_complete(&s,old));
    assert(!txr_prepare(&s,next,sizeof next,&token));
    assert(!txr_quiesced(&s,false));
    assert(!memcmp(pending,s.data,sizeof next));
    /* External driver quiescence is a test assumption. */
    cdc.TxState=0;assert(txr_quiesced(&s,true));
    assert(txr_prepare(&s,next,35,&token)&&token!=old);
    assert(!txr_complete(&s,old));
    assert(CDC_Transmit_HS(s.data,(uint16_t)s.len)==USBD_OK);
    assert(pending_len==35&&!memcmp(pending,next,35));
    cdc.TxState=0;assert(txr_complete(&s,token));
    assert(!txr_complete(&s,token));
    assert(!txr_prepare(&s,next,66,&token));
    assert(!txr_prepare(&s,next,0,&token));
    assert(!txr_prepare(&s,NULL,35,&token));
    for(unsigned i=0;i<1000;i++){
        next[0]=(uint8_t)i;
        assert(txr_prepare(&s,next,35,&token));
        assert(!txr_prepare(&s,report,65,&old));
        assert(s.data[0]==(uint8_t)i);
        assert(txr_complete(&s,token));
    }
    s.token=UINT32_MAX;assert(!txr_prepare(&s,next,35,&token));
    puts("TX ownership: 1000 busy/completion cycles + quarantine/token bounds PASS");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    c=Path(d)/"test.c";exe=Path(d)/"test"
    c.write_text(preamble+wrapper+body)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all","-I",str(here),str(c),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
