"""Read repository protocol evidence and reproduce the actual 0x12 offset mismatch.
No device, no changed parser, positive values avoid the known signed-shift UB.
"""
from pathlib import Path
import zipfile,xml.etree.ElementTree as ET
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
with zipfile.ZipFile(root/"工程车通信协议.docx") as z:
    doc=ET.fromstring(z.read("word/document.xml"))
ns={"w":"http://schemas.openxmlformats.org/wordprocessingml/2006/main"}
paras=["".join(t.text or "" for t in p.findall(".//w:t",ns)) for p in doc.findall(".//w:p",ns)]
for i,p in enumerate(paras):
    if any(s in p.lower() for s in ("0x12","0x38","导航","底盘","角速度","vw")):
        print("local protocol excerpt:", " | ".join(paras[max(0,i-2):i+10])[:900])
source=(root/"USER/Task/Transmission/transmission_task.c").read_text()
sig="void uppack_pc_cmd_chassis_data(void)"
i=source.index(sig+"\n{");fn=source[i:source.index("\n}",i)+2]
c=r"""
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t Rx_data[64];
static struct {float vx,vy,vw;} receive_pc_cmd_chassis_data;
"""+fn+r"""
int main(void) {
    /* Isolate decoder, not the whole dispatcher; zero-initialized scratch
       matches its initial buffer, with no preceding frame residue. */
    Rx_data[3]=12;
    Rx_data[4]=100;Rx_data[8]=200;Rx_data[12]=44;Rx_data[13]=1;
    uppack_pc_cmd_chassis_data();
    assert(receive_pc_cmd_chassis_data.vx==100.0f/10000.0f);
    assert(receive_pc_cmd_chassis_data.vy==200.0f/10000.0f);
    assert(receive_pc_cmd_chassis_data.vw==0);
    Rx_data[3]=24;Rx_data[24]=44;Rx_data[25]=1;
    uppack_pc_cmd_chassis_data();
    assert(receive_pc_cmd_chassis_data.vw==300.0f/10000.0f);
    puts("actual chassis decoder: 12-byte third scalar ignored; 24-byte sixth scalar read PASS");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/"t.c";e=Path(d)/"t";p.write_text(c)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all",str(p),"-o",str(e)],check=True)
    subprocess.run([str(e)],check=True)
