"""Exercise the firmware's real boot routine with simulated register IO."""
import os
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
src = (root / "MPU6060/mpu6050.c").read_bytes().decode("latin1")
init = src[src.index("#define MPU6050_WHO_AM_I"):src.index("\n}", src.index("uint8_t MPU_Init(void)")) + 2]
mock = r'''
#include <stdint.h>
#include <assert.h>
#include "mpu6050.h"
static unsigned id=0x70, addr=0x68, nacks, badcfg, writes, no_write, readerr;
void HAL_Delay(unsigned ms) { (void)ms; }
void IIC_GPIO_Init(void) {}
uint8_t MPU_Read_Len(uint8_t a,uint8_t r,uint8_t n,uint8_t *p) {
    assert(a==addr);
    if(r==0x75 && n==1) { if(nacks) { nacks--; return 1; } *p=(uint8_t)id; return 0; }
    assert(r==0x19 && n==3);
    p[0]=9; p[1]=5; p[2]=8;
    if(badcfg) p[badcfg-1]^=1;
    return (uint8_t)readerr;
}
uint8_t MPU_Write_Byte(uint8_t r,uint8_t v) { (void)r;(void)v;return ++writes==no_write; }
uint8_t MPU_Set_Gyro_Fsr(uint8_t v) { assert(v==1); return 0; }
uint8_t MPU_Set_Accel_Fsr(uint8_t v) { assert(v==0); return 0; }
uint8_t MPU_Set_Rate(uint16_t v) { assert(v==100); return 0; }
uint8_t MPU_Set_LPF(uint16_t v) { assert(v==10); return 0; }
'''
checks = r'''
int main(void) {
    assert(MPU_Init()==0 && mpu_who_am_i==0x70);
    nacks=2; id=0x68; assert(MPU_Init()==0 && mpu_who_am_i==0x68);
    writes=0; id=0x71; assert(MPU_Init()!=0 && !writes);
    id=0x70; nacks=10; assert(MPU_Init()!=0 && !writes);
    no_write=3; assert(MPU_Init()!=0); no_write=0;
    for (badcfg=1; badcfg<=3; badcfg++) assert(MPU_Init()!=0);
    badcfg=0; readerr=1; assert(MPU_Init()!=0);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
    out = Path(d)
    for h in ("mpu6050.h", "IIC.h"):
        # Only the ASCII declarations are needed by MSVC.
        header = (root / "MPU6060" / h).read_bytes().decode("latin1")
        (out / h).write_bytes(header.encode("ascii", errors="replace"))
    (out / "check.c").write_text(mock + init + checks, encoding="ascii")
    vc = Path(os.environ["ProgramFiles"]) / "Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat"
    (out / "build.cmd").write_text('@echo off\ncall "' + str(vc) + '" >nul\ncl /nologo /W3 /WX check.c && check.exe\n', encoding="ascii")
    subprocess.run(["cmd", "/d", "/c", "build.cmd"], cwd=out, check=True)
    print("PASS: 6050/6500, late ACK, unknown ID, absent sensor, configuration errors")
