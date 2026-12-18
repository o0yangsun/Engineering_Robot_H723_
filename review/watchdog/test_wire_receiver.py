"""Compile exact receiver functions from the firmware with host-only stubs."""
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
source = (here.parents[1] / "USER/Task/Transmission/transmission_task.c").read_text(encoding="utf-8")
def extract(signature):
    start = source.index(signature + "\n{")
    end = source.index("\n}", start) + 2
    return source[start:end]

preamble = r"""
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "pc_rx_review.h"
#define HEADER_SOF 0xff
#define HEAD_BUF_LEN 4
#define USB_ARM_CMD_DATA_LEN 27
enum { STEP_HEADER_SOF, STEP_ADDRESS, STEP_ID, STEP_LEN, STEP_DATA, STEP_SC };
static uint8_t Rx_data[64], USB_Received_Data[256], Data_len;
static uint32_t USB_Received_Len, sum_check, addr_check, num_count, arm_cmd_len_bad_cnt;
static struct { float joint_pos[6]; int8_t gripper_torque_cmd; uint8_t control_state; int8_t pc_ctrl_process_state; } receive_pc_cmd_arm_msg_data;
static void uppack_pc_cmd_chassis_data(void) {}
static void uppack_keyboard_data(void) {}
static void uppack_pc_cmd_voice_control(void) {}
"""
def array(b):
    return "{" + ",".join(str(x) for x in b) + "}"

body = [r"""
static void feed(const uint8_t *p, unsigned n) {
    memcpy(USB_Received_Data,p,n); USB_Received_Len=n; UnpackPCData();
}
static unsigned delivered;
static void sink(const uint8_t *p, size_t n) {
    ++delivered; feed(p,(unsigned)n);
}
static void fix_check(uint8_t *b) {
    uint8_t s=0,a=0;
    for (size_t i=0;i<31;++i) { s=(uint8_t)(s+b[i]); a=(uint8_t)(a+s); }
    b[31]=s; b[32]=a;
}
int main(void) {
"""]
for row in (here / "wire_vectors.tsv").read_text().splitlines():
    name, raw, *values = row.split("\t")
    if not name.startswith("target_"):
        continue
    frame = bytes.fromhex(raw)
    v = list(map(int, values))
    body.append("{")
    body.append(f"const uint8_t data[] = {array(frame)};")
    body.append("receive_pc_cmd_arm_msg_data.control_state=99; feed(data,sizeof data);")
    for i, x in enumerate(v[:6]):
        body.append(f"assert(receive_pc_cmd_arm_msg_data.joint_pos[{i}] == (float)({x}LL)/10000.0f);")
    body.append(f"assert(receive_pc_cmd_arm_msg_data.gripper_torque_cmd=={v[6]});")
    body.append(f"assert(receive_pc_cmd_arm_msg_data.control_state=={v[7]});")
    body.append(f"assert(receive_pc_cmd_arm_msg_data.pc_ctrl_process_state=={v[8]});")
    body.append("uint8_t bad[sizeof data]; memcpy(bad,data,sizeof data); bad[sizeof data-1]^=1;")
    body.append("receive_pc_cmd_arm_msg_data.control_state=99; feed(bad,sizeof bad); assert(receive_pc_cmd_arm_msg_data.control_state==99);")
    body.append("feed(data,sizeof data-1); assert(receive_pc_cmd_arm_msg_data.control_state==99);")
    body.append("memcpy(bad,data,sizeof data); bad[1]=6; feed(bad,sizeof bad); assert(receive_pc_cmd_arm_msg_data.control_state==99);")
    body.append("uint8_t joined[2*sizeof data]; memcpy(joined,data,sizeof data); memcpy(joined+sizeof data,data,sizeof data); feed(joined,sizeof joined); assert(receive_pc_cmd_arm_msg_data.control_state==1);")
    body.append(r"""
    /* Existing receiver loses an ordinary frame across two callbacks.
       The isolated adapter must deliver exactly once at every boundary. */
    receive_pc_cmd_arm_msg_data.control_state=99;
    feed(data,10); feed(data+10,sizeof data-10);
    assert(receive_pc_cmd_arm_msg_data.control_state==99);
    for (size_t split=0;split<=sizeof data;++split) {
        pc_rx_review rx; pc_rx_init(&rx,200); pc_rx_rearm(&rx,1);
        delivered=0; receive_pc_cmd_arm_msg_data.control_state=99;
        pc_rx_feed(&rx,10,1,true,data,split,sink);
        pc_rx_feed(&rx,11,1,true,data+split,sizeof data-split,sink);
        assert(delivered==1 && receive_pc_cmd_arm_msg_data.control_state==1);
        assert(rx.guard.state==WD_ACTIVE);
    }
    pc_rx_review rx; pc_rx_init(&rx,200); pc_rx_rearm(&rx,7);
    uint8_t held[33];
    assert(!pc_rx_held(&rx,held));
    delivered=0; pc_rx_feed(&rx,10,7,true,joined,sizeof joined,sink);
    assert(delivered==2 && rx.guard.last==10);
    assert(pc_rx_held(&rx,held) && memcmp(held,data,33)==0);
    pc_rx_feed(&rx,100,7,false,data,sizeof data,sink);
    memcpy(bad,data,sizeof data); bad[32]^=1;
    pc_rx_feed(&rx,110,7,true,bad,sizeof bad,sink);
    memcpy(bad,data,sizeof data); bad[28]=101; fix_check(bad);
    pc_rx_feed(&rx,120,7,true,bad,sizeof bad,sink);
    memcpy(bad,data,sizeof data); bad[28]=155; fix_check(bad);
    pc_rx_feed(&rx,130,7,true,bad,sizeof bad,sink);
    assert(delivered==2 && rx.guard.last==10);
    pc_rx_poll(&rx,210); assert(rx.guard.state==WD_TIMEOUT);
    assert(pc_rx_held(&rx,held) && memcmp(held,data,33)==0);
    pc_rx_rearm(&rx,7); assert(rx.guard.state==WD_TIMEOUT);
    pc_rx_feed(&rx,211,7,true,data,sizeof data,sink); assert(delivered==2);
    pc_rx_rearm(&rx,8);
    pc_rx_rearm(&rx,7); assert(rx.guard.epoch==8);
    assert(pc_rx_held(&rx,held) && memcmp(held,data,33)==0);
    pc_rx_feed(&rx,212,7,true,data,sizeof data,sink); assert(delivered==2);
    pc_rx_feed(&rx,213,8,true,data,10,sink);
    pc_rx_disconnect(&rx);
    assert(pc_rx_held(&rx,held) && memcmp(held,data,33)==0);
    pc_rx_rearm(&rx,9);
    pc_rx_feed(&rx,214,8,true,data+10,sizeof data-10,sink);
    assert(delivered==2 && rx.used==0 && rx.guard.state==WD_WAIT);
    memcpy(bad,data,sizeof data); bad[28]=40; fix_check(bad);
    pc_rx_feed(&rx,215,9,true,bad,sizeof bad,sink);
    assert(delivered==3 && rx.guard.state==WD_ACTIVE);
    assert(pc_rx_held(&rx,held) && memcmp(held,bad,33)==0);
    assert(receive_pc_cmd_arm_msg_data.gripper_torque_cmd==40);
    pc_rx_review empty; pc_rx_init(&empty,200);
    pc_rx_rearm(&empty,UINT32_MAX);
    pc_rx_feed(&empty,1,UINT32_MAX,true,data,10,sink);
    assert(empty.used==10 && !empty.has_valid);
    pc_rx_rearm(&empty,UINT32_MAX); assert(empty.used==10);
    pc_rx_rearm(&empty,0); assert(empty.guard.epoch==0 && empty.used==0);
    pc_rx_rearm(&empty,UINT32_MAX); assert(empty.guard.epoch==0);

    """)
    body.append("}")
body.append('puts("6 actual receiver vectors + stream adapter, watchdog and reconnect checks passed"); return 0; }')
with tempfile.TemporaryDirectory() as d:
    c = Path(d)/"test.c"
    exe = Path(d)/"test"
    c.write_text(preamble + "\n" + "\n".join(extract(s) for s in ("void set_data(uint8_t rx_byte)", "static int32_t arm_read_i32_le(const uint8_t *p)", "void uppack_pc_cmd_arm_data(void)", "void UnpackPCData(void)")) + "\n" + "\n".join(body))
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all","-I",str(here),str(c),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
