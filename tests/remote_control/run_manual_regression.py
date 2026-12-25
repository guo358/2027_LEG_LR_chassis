"""Exercise the actual local DR16 decoder in both projects with host GCC."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[3]
PREFIX = r'''
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
#include <math.h>
#include "remote_control.h"
struct { float vx_set,relative_angle_yaw,roll_set; int legL_mode,mode; } TwoBoardControlGimbal;
'''
TEST = r'''
static void encode(uint8_t *b, unsigned a, unsigned c, unsigned d, unsigned e,
                   unsigned left, unsigned right, unsigned reserved) {
    uint64_t raw=(uint64_t)a | ((uint64_t)c<<11) | ((uint64_t)d<<22) |
                 ((uint64_t)e<<33) | ((uint64_t)right<<44) | ((uint64_t)left<<46);
    for (int i=0;i<6;i++) b[i]=(raw>>(8*i))&255;
    b[6]=0xFE; b[7]=0xFF; b[8]=0x34; b[9]=0x12;
    b[10]=0; b[11]=0x80; b[12]=1; b[13]=0;
    b[14]=0x50; b[15]=0x81; b[16]=reserved&255; b[17]=reserved>>8;
}
int main(void) {
    uint8_t b[18]={0}; RC_ctrl_t rc={0};
    const int sw[]={1,3,2,0}, mode[]={2,1,0,0};
    for (int i=0;i<4;i++) for (int j=0;j<3;j++) {
        unsigned reserved[]={0,1024,65535};
        encode(b,364,1024,1684,364,sw[i],2,reserved[j]);
        sbus_to_rc(b,&rc);
        assert(rc.rc.ch[0]==-660 && rc.rc.ch[1]==0 && rc.rc.ch[2]==660 && rc.rc.ch[3]==-660);
        assert(rc.rc.ch[4]==0 && rc.rc.s[1]==sw[i] && rc.rc.s[0]==2);
        assert(rc.mouse.x==-2 && rc.mouse.y==0x1234 && rc.mouse.z==-32768);
        assert(rc.mouse.press_l==1 && rc.mouse.press_r==0 && rc.key==0x8150);
        assert(TwoBoardControlGimbal.mode==mode[i] && TwoBoardControlGimbal.legL_mode==1);
        assert(fabsf(TwoBoardControlGimbal.vx_set+EXPECTED_VX)<0.0001f);
        assert(fabsf(TwoBoardControlGimbal.relative_angle_yaw-3.0f)<0.0001f);
        assert(fabsf(TwoBoardControlGimbal.roll_set-0.3f)<0.0001f);
    }
#ifdef LR_TEST
    assert(RC_DEADBAND == 30);
    for (int x=-660; x<=660; ++x) {
        unsigned raw = 1024+x;
        encode(b,raw,raw,raw,raw,3,1,0);
        sbus_to_rc(b,&rc);
        for (int i=0; i<4; ++i) assert(rc.rc.ch[i] == x);
        float cmd = x>30 ? (x-30)/630.f : x<-30 ? (x+30)/630.f : 0.f;
        assert(fabsf(TwoBoardControlGimbal.vx_set-4.15f*cmd)<1e-6f);
        assert(fabsf(TwoBoardControlGimbal.relative_angle_yaw+3.f*cmd)<1e-6f);
        assert(fabsf(TwoBoardControlGimbal.roll_set-0.3f*cmd)<1e-6f);
    }
#endif
    return 0;
}
'''

for name in ("LEG_chassis_LR", "LEG_chassis_VMC"):
    path = ROOT / name / "application"
    source = (path / "remote_control.c").read_bytes().decode("latin1").replace("\r\n", "\n")
    header = (path / "remote_control.h").read_bytes().decode("latin1")
    for key, bit in {"W": 0, "S": 1, "A": 2, "D": 3,
                     "Q": 4, "E": 5, "SHIFT": 6, "CTRL": 7}.items():
        assert f"#define KEY_PRESSED_OFFSET_{key} ((uint16_t)1 << {bit})" in header
    helpers = ""
    if name == "LEG_chassis_VMC":
        macro_start = source.index("#define rc_deadband_limit")
        helpers = source[macro_start:source.index("\n\n", macro_start)]
    function_start = source.rindex("static void sbus_to_rc(")
    function = source[function_start:]
    with tempfile.TemporaryDirectory() as td:
        (Path(td)/"bsp_rc.h").touch()
        (Path(td)/"main.h").touch()
        test_c = Path(td) / "test.c"
        exe = Path(td) / "test.exe"
        prefix = PREFIX + (f"\n#define EXPECTED_VX {'4.15f' if name == 'LEG_chassis_LR' else '2.0f'}\n")
        prefix += ("\n#define LR_TEST 1\n#define local_dr16_input TwoBoardControlGimbal\n" if name == "LEG_chassis_LR" else "")
        test_c.write_text(prefix + helpers + "\n" + function + TEST,
                          encoding="latin1")
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Werror", "-I", td, "-I", str(path), str(test_c), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
    print(f"{name}: DR16 decoder and key definitions passed")
