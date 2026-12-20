"""電源FWの実装からCAN送信と出力停止処理を取り出し、模擬レジスターで試験する。"""

import os
import shlex
import subprocess
import tempfile
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "Core" / "Src"


def section(filename, start, end):
    text = (SRC / filename).read_text(encoding="utf-8")
    first = text.index(start)
    return text[first:text.index(end, first)]


MOCK = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum { CAN_TSR_ABRQ0=1, CAN_TSR_ABRQ1=2, CAN_TSR_ABRQ2=4, CAN_ESR_BOFF=4,
       CAN_MSR_ERRI=4, CAN_RX_FIFO0=0, TIM_CHANNEL_1=1, TIM_CHANNEL_2=2,
       TIM_CHANNEL_4=4, POWER_NONE=0, CAN_RTR_DATA=0, CAN_ID_STD=0, DISABLE=0, HAL_OK=0 };
static struct { unsigned TSR, ESR, MSR; } regs;
#define CAN (&regs)
typedef struct { unsigned StdId, DLC, IDE, RTR, TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef int CAN_HandleTypeDef;
static CAN_HandleTypeDef hcan;
static unsigned free_count, pending, sent, last_id, irq_mask;
#define HAL_CAN_GetTxMailboxesFreeLevel(h) free_count
#define HAL_CAN_GetRxFifoFillLevel(h,f) pending
static int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *header,
                                const uint8_t *data, uint32_t *box) {
  assert(irq_mask && free_count);
  last_id = header->StdId;
  sent++;
  --free_count;
  return HAL_OK;
}
typedef struct { unsigned ccr[5]; } TIM_HandleTypeDef;
static TIM_HandleTypeDef htim2, htim3;
static bool enabled;
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->ccr[c]=(v))
#define powerOutputEnable() (enabled=true)
#define powerOutputDisable() (enabled=false)
#define __get_PRIMASK() irq_mask
#define __disable_irq() (irq_mask=1)
#define __set_PRIMASK(m) (irq_mask=(m))
#define __DMB() ((void)0)
"""

CHECK = r"""
static void stopped(void) {
  assert(!enabled && !htim2.ccr[4] && !htim3.ccr[1] && !htim3.ccr[2]);
  assert(!stat.kick_cnt && !stat.boost_cnt && !stat.power_enabled);
  assert(!power_cmd.charge_enabled && !power_cmd.sw_enable_cnt && !power_cmd.target_voltage);
  assert(wait_power_on && !irq_mask);
}

int main(void) {
  uint8_t data[8]={0};
  free_count=3;
  for (int i=0;i<35;i++) assert(can_tx_enqueue(0x215,4,data));
  assert(!can_tx_enqueue(0x216,4,data) && sent==3);
  for (int i=0;i<2;i++) {
    enabled=stat.power_enabled=power_cmd.charge_enabled=true;
    power_cmd.target_voltage=100;
    power_cmd.sw_enable_cnt=200;
    stat.kick_cnt=stat.boost_cnt=1;
    htim2.ccr[4]=htim3.ccr[1]=htim3.ccr[2]=100;
    // 自動復帰が先に済んだ場合と、HAL側でERRIが消えた場合も停止する。
    regs.MSR=i ? 0 : CAN_MSR_ERRI;
    regs.ESR=i ? CAN_ESR_BOFF : 0;
    CAN_SCE_IRQHandler();
    stopped();
    assert(can_suspended() && regs.TSR==7 && can_tx_head==can_tx_tail);
    regs.TSR=0;
    guarded_pwm(&htim2,4,50);
    guarded_pwm(&htim3,1,50);
    guarded_power_enable();
    receive_power_on(8);
    stopped();
    regs.ESR=CAN_ESR_BOFF;
    stat.kick_cnt=99; // 割込み前に開始した処理の書戻し
    free_count=3;
    service_can_recovery();
    stopped();
    assert(can_suspended() && !can_tx_enqueue(0x215,4,data));
    regs.ESR=0;
    free_count=2;
    service_can_recovery();
    assert(can_suspended());
    free_count=3;
    pending=1;
    service_can_recovery();
    assert(can_suspended());
    pending=0;
    service_can_recovery();
    assert(!can_suspended());
    HAL_CAN_TxMailbox0CompleteCallback(&hcan);
    assert(sent==3+i);
    assert(can_tx_enqueue(0x244,8,data) && last_id==0x244 && sent==4+i);
    receive_power_on(2);
    stat.error=1;
    receive_power_on(8);
    guarded_power_enable();
    stopped();
    stat.error=0;
    receive_power_on(8);
    guarded_power_enable();
    assert(enabled && !wait_power_on && power_cmd.sw_enable_cnt==200);
  }
  return 0;
}
"""


def test_bus_off():
    source = "".join([
        MOCK,
        section("can.c", "#define CAN_TX_FIFO_CAPACITY", "void sendCanTemp"),
        section("main.c", "volatile struct", "void setTargetVoltage"),
        section("main.c", "volatile struct\n{\n  uint32_t print_loop_cnt", "void startKick"),
        section("main.c", "static void power_update_safe_stop", "static void enter_firmware_update"),
        section("stm32f3xx_it.c", "void CAN_SCE_IRQHandler", "/* USER CODE BEGIN 1 */"),
        CHECK,
    ])
    with tempfile.TemporaryDirectory() as folder:
        Path(folder, "test.c").write_text(source, encoding="utf-8")
        cc = shlex.split(os.environ.get("CC", "cl" if os.name == "nt" else "cc"))
        flags = ["/std:c11", "/utf-8", "/nologo"] if cc[0] == "cl" else ["-std=c11", "-o", "test.exe"]
        subprocess.run([*cc, *flags, "test.c"], cwd=folder, check=True)
        subprocess.run([str(Path(folder, "test.exe"))], cwd=folder, check=True)


if __name__ == "__main__":
    test_bus_off()
