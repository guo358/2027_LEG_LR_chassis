"""Exercise the complete firmware CAN callback with synthetic frames."""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[2]
app = root / "application"
can = (app / "CAN_receive.c").read_text(encoding="utf8")
callback = can[can.index("void HAL_FDCAN_RxFifo0Callback("):]
callback = callback[:callback.index("\n}") + 2]
decode = can[can.index("static float DM_J8009_uint_to_float(", can.index("case 0x081:")):]
decode = decode[:decode.index("\n}") + 2]
angle = can[can.index("void Calc_Motor_Angle", can.index("case 0x202:")):]
angle = angle[:angle.index("\n}") + 2]
harness = r"""
#include <stdint.h>
#include <assert.h>
#include <math.h>
#include "CAN_receive.h"
#include "wheel_drive.h"
static motor_measure_t motor_chassis[2];
enum { FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, CHASSIS_MOTOR1_TOE, CHASSIS_MOTOR2_TOE,
       CHASSIS_MOTOR3_TOE, CHASSIS_MOTOR4_TOE, CHASSIS_MOTOR5_TOE, CHASSIS_MOTOR6_TOE,
       FDCAN_DLC_BYTES_8=8, FDCAN_RX_FIFO0=0, HAL_OK=0 };
#include <string.h>
typedef int FDCAN_HandleTypeDef;
typedef struct { int IdType, RxFrameType, DataLength, Identifier; } FDCAN_RxHeaderTypeDef;
static FDCAN_RxHeaderTypeDef header;
static uint8_t payload[8];
static int hfdcan1,hfdcan2,hfdcan3,frames[6],control,aux;
static Joint_Motor_t Joint_motor[4];
static TwoBoardControlGimbal_t gimbal_can_input;
SuperCap_t SuperCap;
static void chassis_input_can_received(void) { ++control; }
static void chassis_input_aux_received(void) { ++aux; }
static void detect_hook(int toe) { frames[toe-CHASSIS_MOTOR1_TOE]++; }
static int HAL_FDCAN_GetRxMessage(int *bus,int fifo,FDCAN_RxHeaderTypeDef *out,uint8_t *data) {
    *out=header;
    memcpy(data,payload,8);
    return HAL_OK;
}
ANGLE_FUNCTION
DECODE_FUNCTION
RX_CALLBACK
static void inject(int *hfdcan, int id, int ecd, int rpm, int current, int dlc) {
    header=(FDCAN_RxHeaderTypeDef){FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,dlc,id};
    uint8_t rx_data[8]={ecd>>8,ecd,rpm>>8,rpm,current>>8,current,42,0};
    memcpy(payload,rx_data,8);
    HAL_FDCAN_RxFifo0Callback(hfdcan,0);
}
int main(void) {
    int *buses[]={&hfdcan1,&hfdcan2,&hfdcan3};
    for(int i=0;i<4;++i) {
        int *bus=i<2 ? &hfdcan2 : &hfdcan1;
        int id=0x011+i, word=(0x11+i)<<8;
        for(int b=0;b<3;++b) {
            inject(buses[b],i+1,word,0,0,8);
            if(buses[b]!=bus) inject(buses[b],id,word,0,0,8);
        }
        inject(bus,id,word^0x100,0,0,8);
        inject(bus,id,word,0,0,7);
        header.DataLength=8;
        header.IdType=99;
        HAL_FDCAN_RxFifo0Callback(bus,0);
        header.IdType=FDCAN_STANDARD_ID;
        header.RxFrameType=99;
        HAL_FDCAN_RxFifo0Callback(bus,0);
        assert(!frames[i+2] && !Joint_motor[i].Status);
        inject(bus,id,word,0,0,8);
        assert(frames[i+2]==1 && Joint_motor[i].Status==1);
        assert(Joint_motor[i].Position==DM_J8009_PMIN);
    }
    for(int b=0;b<3;++b) {
        inject(buses[b],0x081,0,0,0,8);
        inject(buses[b],0x082,0,0,0,8);
        inject(buses[b],0x051,0x700,0,0,8);
        assert(control==(b==2) && aux==(b==2) && SuperCap.errorCode==(b==2?7:0));
    }
    const int signs[]={LR_WHEEL_LEFT_POLARITY, LR_WHEEL_RIGHT_POLARITY};
    for(int i=0;i<2;++i) {
        int *bus=i ? &hfdcan2 : &hfdcan1;
        int id=0x201+i;
        inject(i ? &hfdcan1 : &hfdcan2,id,0,100,0,8);
        inject(bus,id,0,100,0,7);
        assert(!frames[i]);
        int dir=(i ? 1 : -1)*signs[i];
        inject(bus,id,4095,dir*1576,dir*8192,8);
        const motor_measure_t *m=motor_chassis+i;
        assert(frames[i]==1 && m->speed_rpm==dir*1576);
        float forward=(i ? 1 : -1)*m->speed_rads;
        assert(fabsf(forward - 10.4719755f)<1e-5f);
        float expected=10.0f*.30f*15.76f*187.0f/3591.0f;
        assert(fabsf(m->Torque-(i?expected:-expected))<1e-5f);
        assert(fabsf(m->Torque*LR_WHEEL_CURRENT_PER_NM*signs[i]-m->given_current)<.01f);
        inject(bus,id,8190,0,0,8);
        float prev=m->angle;
        inject(bus,id,1,0,0,8);
        assert(fabsf((m->angle-prev)*signs[i] - 3*6.2831853f/(8192*15.76f))<1e-7f);
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    d = Path(tmp)
    (d / "main.h").write_text("#include <stdint.h>\n")
    src = d / "check.c"
    src.write_text(harness.replace("ANGLE_FUNCTION", angle).replace("DECODE_FUNCTION", decode).replace("RX_CALLBACK", callback), encoding="utf8")
    exe = d / "check.exe"
    for left, right in [(1,1),(-1,1),(1,-1),(-1,-1)]:
        subprocess.run(["gcc","-std=c11","-I",d,"-I",app,"-I",app/"chassis_control",
                        f"-DLR_WHEEL_LEFT_POLARITY={left}", f"-DLR_WHEEL_RIGHT_POLARITY={right}",
                        src,"-lm","-o",exe],check=True)
        subprocess.run([exe],check=True)
    print("PASS: DM feedback IDs, bus routing, gimbal, capacitor, C620 CAN buses, DLC, 15.76 ratio, rpm, torque, encoder wrap and four polarities")
