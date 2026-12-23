from pathlib import Path
import re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'application/chassis_control/chassis_output_gate.c').read_text(encoding='utf-8')
source=re.sub(r'^#include[^\n]*\n','',source,flags=re.M)
shim=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define CHASSIS_OUTPUT_MAX_AGE_TICKS 10U
#define CHASSIS_ZERO_FORCE 0
#define CHASSIS_FOLLOW_GIMBAL 1
#define CHASSIS_SELF_SAVING 3
#define CHASSIS_FOOT_HOLD 5
#define CHASSIS_HEIGHT_TEST 6
#define CHASSIS_OWNER_BALANCE 3
#define CHASSIS_INPUT_HOLD 2
typedef enum {CHASSIS_OUTPUT_OK,CHASSIS_OUTPUT_UNAVAILABLE,CHASSIS_OUTPUT_STALE,CHASSIS_OUTPUT_OFFLINE,CHASSIS_OUTPUT_DISABLED,CHASSIS_OUTPUT_NONFINITE} chassis_output_status_t;
typedef struct {uint32_t sequence,tick; int owner,mode; int16_t wheel_left,wheel_right; float joint[4]; int source;} chassis_output_snapshot_t;
'''
main=r'''
#define REQUIRE(x) do {if (!(x)) {fprintf(stderr,"FAIL at line %d\n",__LINE__);return 1;}}while(0)
int main(void){
 chassis_output_snapshot_t a={42,100,0,CHASSIS_FOLLOW_GIMBAL,123,-456,{1.1f,-2.2f,3.3f,-4.4f}}, b;
 /* Representative already-computed command packets for stand, recovery and stairs.
    This checks output mapping, not the position-control calculations. */
 for(int state=0;state<4;state++){a.joint[0]+=(float)state;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK);REQUIRE(b.wheel_left==a.wheel_left&&b.wheel_right==a.wheel_right);for(int j=0;j<4;j++)REQUIRE(b.joint[j]==a.joint[j]);}
 REQUIRE(chassis_output_gate(&a,111,0,0,&b)==CHASSIS_OUTPUT_STALE);REQUIRE(b.wheel_left==0&&b.joint[0]==0);
 REQUIRE(chassis_output_gate(&a,105,1,0,&b)==CHASSIS_OUTPUT_OFFLINE);REQUIRE(b.wheel_right==0&&b.joint[3]==0);
 REQUIRE(chassis_output_gate(&a,105,0,1,&b)==CHASSIS_OUTPUT_OFFLINE);
 a.mode=CHASSIS_ZERO_FORCE;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_DISABLED);
 a.mode=CHASSIS_SELF_SAVING;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK);REQUIRE(!b.wheel_left&&!b.wheel_right&&b.joint[0]==a.joint[0]);
 a.mode=CHASSIS_FOOT_HOLD;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK);
 REQUIRE(!b.wheel_left&&!b.wheel_right&&b.joint[3]==a.joint[3]);
 a.owner=CHASSIS_OWNER_BALANCE;
 REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK && !b.wheel_left && !b.wheel_right);
 a.source=CHASSIS_INPUT_HOLD;
 REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK && b.wheel_left==123 && b.wheel_right==-456);
 REQUIRE(chassis_output_gate(&a,105,1,0,&b)==CHASSIS_OUTPUT_OFFLINE && !b.wheel_left && !b.joint[0]);
 REQUIRE(chassis_output_gate(&a,111,0,0,&b)==CHASSIS_OUTPUT_STALE && !b.wheel_right && !b.joint[1]);
 a.mode=CHASSIS_HEIGHT_TEST;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_OK);
 REQUIRE(!b.wheel_left&&!b.wheel_right&&b.joint[0]==a.joint[0]);
 a.joint[2]=NAN;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_NONFINITE);REQUIRE(b.joint[0]==0);
 a.sequence=0;REQUIRE(chassis_output_gate(&a,105,0,0,&b)==CHASSIS_OUTPUT_UNAVAILABLE);
 puts("PASS: output mapping, self-saving, foot hold, stale/offline/disabled/non-finite gates");return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='chassis_gate_') as td:
 p=Path(td)/'gate.c'; exe=Path(td)/'gate.exe';p.write_text(shim+source+main,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-O0',str(p),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
