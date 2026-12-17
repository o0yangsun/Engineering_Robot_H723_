#include "pc_command_watchdog.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    wd w; wd_init(&w,200);
    assert(!wd_accept(&w,0,1,true,true));
    wd_rearm(&w,1);
    assert(!wd_accept(&w,1,1,false,true));
    assert(w.state==WD_WAIT);
    assert(wd_accept(&w,10,1,true,true));
    assert(!wd_accept(&w,100,1,false,true));
    assert(!wd_accept(&w,150,1,true,false));
    assert(w.last==10);
    wd_poll(&w,209); assert(w.state==WD_ACTIVE);
    wd_poll(&w,210); assert(w.state==WD_TIMEOUT);
    assert(!wd_accept(&w,211,1,true,true));
    wd_disconnect(&w);
    assert(!wd_accept(&w,212,1,true,true));
    wd_rearm(&w,2);
    assert(!wd_accept(&w,213,1,true,true));
    assert(!wd_accept(&w,214,2,true,false));
    assert(w.state==WD_WAIT);
    assert(wd_accept(&w,215,2,true,true));
    wd_disconnect(&w); wd_rearm(&w,3);
    assert(wd_accept(&w,UINT32_MAX-99,3,true,true));
    wd_poll(&w,99); assert(w.state==WD_ACTIVE);
    wd_poll(&w,100); assert(w.state==WD_TIMEOUT);
    wd_init(&w,0); wd_rearm(&w,4);
    assert(!wd_accept(&w,0,4,true,true));
    puts("watchdog assertions passed");
}
