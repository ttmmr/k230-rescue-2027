"""Compile and execute the actual STM32 command/control functions with mocked IO."""
from pathlib import Path
import subprocess
import shutil
import tempfile

ROOT=Path(__file__).resolve().parents[1]
work=tempfile.TemporaryDirectory()
out=Path(work.name)
source=(ROOT/'Core/Src/main.c').read_bytes().decode('latin1')
source=source[source.index('#include "rescue_protocol.h"'):source.index('/* USER CODE END PV */')]
shutil.copyfile(ROOT/'fun/rescue_protocol.h',out/'rescue_protocol.h')
stubs=r'''
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#include <string.h>
typedef struct { int Instance; } UART_HandleTypeDef;
#define USART1 1
#define TIM_CHANNEL_1 1
#define TIM_CHANNEL_2 2
static uint32_t tick;
static struct {uint32_t KR;} fake_iwdg;
#define IWDG (&fake_iwdg)
static uint8_t physical='4', redata;
volatile uint8_t imu_health=1,gyro_cal_done=1;
volatile uint32_t imu_good_tick;
static int rearmed;
static uint32_t HAL_GetTick(void) { return tick; }
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t x) { (void)x; }
#define __HAL_TIM_SetCompare(timer,channel,value) ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
static void HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,int n) { (void)h;(void)p;(void)n;rearmed++; }
static void car_go(void) { physical='1'; }
static void Turn_left(void) { physical='2'; }
static void Turn_right(void) { physical='3'; }
static void back(void) { physical='5'; }
static void car_go_slow(void) { physical='8'; }
static void Turn_left_slow(void) { physical='9'; }
static void Turn_right_slow(void) { physical='0'; }
static void stop(void) { physical='4'; }
'''
checks=r'''
static UART_HandleTypeDef uart={1};
static void send_packet(uint8_t seq,uint8_t motion,uint16_t ttl,int corrupt) {
    uint8_t b[12]={0xAA,0x55,2,12,0,0,0,0,'6','c',0,0};
    uint16_t crc;
    int i;
    b[4]=seq;b[5]=motion;b[6]=(uint8_t)ttl;b[7]=(uint8_t)(ttl>>8);
    crc=Rescue_CRC(b,10);b[10]=(uint8_t)crc;b[11]=(uint8_t)(crc>>8);
    if(corrupt)b[10]^=1;
    for(i=0;i<12;i++){redata=b[i];HAL_UART_RxCpltCallback(&uart);}
}
int main(void) {
    int i;
    assert(Rescue_CRC((const uint8_t*)"123456789",9)==0x29b1);
    tick=100;imu_good_tick=100;Control_Poll();assert(physical=='4');
    /* 257-character lines and old ASCII commands never activate an actuator. */
    for(i=0;i<1024;i++){redata=(i%9)?'c':'\n';HAL_UART_RxCpltCallback(&uart);}
    Control_Poll();assert(physical=='4' && !control_seen);
    send_packet(1,'1',300,1);Control_Poll();assert(physical=='4');
    send_packet(2,'1',300,0);Control_Poll();assert(physical=='1');
    assert(control_ack==2 && control_claw=='6' && control_camera=='c');
    tick=399;imu_good_tick=tick;Control_Poll();assert(physical=='1');
    /* Duplicate packet cannot renew the lease. */
    send_packet(2,'1',300,0);tick=400;imu_good_tick=tick;Control_Poll();assert(physical=='4');
    send_packet(3,'9',30,0);Control_Poll();assert(physical=='9');
    tick=430;imu_good_tick=tick;Control_Poll();assert(physical=='4');
    send_packet(4,'1',300,0);Control_Poll();assert(physical=='1');
    imu_health=0;Control_Poll();assert(physical=='4');imu_health=1;
    send_packet(5,'1',300,0);imu_good_tick=tick-101;Control_Poll();assert(physical=='4');
    imu_good_tick=tick;send_packet(6,'1',300,0);Control_Poll();assert(physical=='1');
    HAL_UART_ErrorCallback(&uart);Control_Poll();assert(physical=='4' && rearmed>0);
    send_packet(7,'8',300,0);Control_Poll();assert(physical=='8');
    send_packet(8,'1',501,0);assert(control_ack==7);
    tick+=300;imu_good_tick=tick;Control_Poll();assert(physical=='4');
    /* Lease arithmetic remains valid across the HAL tick wrap. */
    tick=0xfffffff0u;imu_good_tick=tick;send_packet(9,'1',30,0);Control_Poll();assert(physical=='1');
    tick=14;imu_good_tick=tick;Control_Poll();assert(physical=='4');
    puts("STM32 actual-source host tests: PASS (CRC/noise/lease/duplicate/pulse/IMU/error/wrap)");
    return 0;
}
'''
(out/'test.c').write_text(stubs+source+checks,encoding='ascii')
vcvars=Path('C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat')
(out/'build.cmd').write_text('@echo off\ncall "'+str(vcvars)+'" >nul\ncl /nologo /W3 /WX /TC test.c /Fe:test.exe /Fo:test.obj\nif errorlevel 1 exit /b 1\ntest.exe\n',encoding='ascii')
r=subprocess.run(['cmd.exe','/d','/c',str(out/'build.cmd')],cwd=out,capture_output=True)
print(r.stdout.decode('utf-8',errors='replace'))
print(r.stderr.decode('utf-8',errors='replace'))
work.cleanup()
raise SystemExit(r.returncode)
