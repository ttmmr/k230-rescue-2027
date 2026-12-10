"""Compile the same calibration/integration routines used on the STM32."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
checks = r'''
#include "gyro_cal.h"
#include <assert.h>
int main(void) {
    GyroCal s = {0}; short bias = 543; uint16_t e[4] = {65535,1,2,3};
    int i, got = 0; int32_t rem = 0, sum = 0;
    GyroCal_Reset(&s);
    for(i=0;i<305;i++) assert(!GyroCal_Add(&s,35,e,&bias));
    e[0]=12;
    assert(!GyroCal_Add(&s,35,e,&bias) && !s.n && bias==543);
    for(i=0;i<900;i++) assert(!GyroCal_Add(&s,35+((i%2)?22:-22),e,&bias));
    for(i=0;i<400;i++) assert(!GyroCal_Add(&s,3000,e,&bias));
    GyroCal_Reset(&s);
    for(i=0;i<200;i++) assert(!GyroCal_Add(&s,-36,e,&bias));
    GyroCal_Reset(&s); /* I2C failure or sample gap */
    for(i=0;i<330;i++) {
        e[0]=(uint16_t)(65535+(i%2));
        got=GyroCal_Add(&s,(short)(-36+(i%2)),e,&bias);
        assert(got == (i==329));
    }
    assert(bias==-36);
    for(i=0;i<300;i++) sum+=GyroStep(0,1,9,&rem);
    assert(sum==1350 && rem==0);
    for(i=0;i<300;i++) sum+=GyroStep(0,-1,9,&rem);
    assert(sum==0 && rem==0);
    assert(GyroCorrect(-32768,600)==-32768 && GyroCorrect(32767,-600)==32767);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as folder:
    out = Path(folder)
    (out/"gyro_cal.h").write_bytes((root/"Core/Inc/gyro_cal.h").read_bytes())
    (out/"check.c").write_text(checks, encoding="ascii")
    vc = Path(os.environ["ProgramFiles"])/"Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat"
    (out/"build.cmd").write_text('@echo off\ncall "'+str(vc)+'" >nul\ncl /nologo /W3 /WX check.c && check.exe\n',encoding="ascii")
    subprocess.run(["cmd","/d","/c","build.cmd"],cwd=out,check=True)
    print("PASS: C gyro calibration, motion, vibration, interruptions, rounding and integration.")
