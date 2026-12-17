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
    body.append("}")
body.append('puts("6 actual receiver vectors + corrupt/truncated/address/concatenated checks passed"); return 0; }')
with tempfile.TemporaryDirectory() as d:
    c = Path(d)/"test.c"
    exe = Path(d)/"test"
    c.write_text(preamble + "\n" + "\n".join(extract(s) for s in ("void set_data(uint8_t rx_byte)", "static int32_t arm_read_i32_le(const uint8_t *p)", "void uppack_pc_cmd_arm_data(void)", "void UnpackPCData(void)")) + "\n" + "\n".join(body))
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all",str(c),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
