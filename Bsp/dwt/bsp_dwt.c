#include "bsp_dwt.h"
#include "stm32f4xx_hal.h"

/*对CPU主频进行保存，单位是赫兹*/
static uint32_t CPU_Hz;

bool bsp_dwt_init(void)
{
    CPU_Hz = HAL_RCC_GetHCLKFreq();    //当前为180000000Hz，后续主频修改这里不用改

    if (CPU_Hz == 0) return false;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;    //使能内核跟踪与调试功能

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;    //使能DWT周期计数器

    __DSB();    //数据同步屏障：保证在它前面的内存访问与寄存器操作完成后再继续
    __ISB();    //指令同步屏障：让CPU丢弃已经预取的旧指令

    uint32_t before = DWT->CYCCNT;

    __NOP();
    __NOP();

    return DWT->CYCCNT != before;
}

uint32_t bsp_dwt_now(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_dwt_deltaT1(uint32_t start, uint32_t end)
{
    uint32_t cycle = end - start;

    if (CPU_Hz == 0) return 0;

    return (uint32_t)(((uint64_t)cycle * 1000000ULL)/CPU_Hz);
}

float bsp_dwt_deltaT2(uint32_t *last)
{
    if (last == NULL || CPU_Hz == 0) return 0;

    uint32_t now = bsp_dwt_now();

    uint32_t cycle = now - *last;

    *last = now;

    return (float)cycle/(float)CPU_Hz;
}

static uint32_t cyccnt_last = 0;
static uint64_t cyccnt64 = 0;

uint64_t bsp_dwt_get_us(void)
{
    if (CPU_Hz == 0) {
        return 0;
    }

    uint32_t key = __get_PRIMASK();

    __disable_irq();

    uint32_t now = DWT->CYCCNT;

    cyccnt64 += (uint32_t)(now - cyccnt_last);

    cyccnt_last = now;

    uint64_t total_cycle = cyccnt64;

    __set_PRIMASK(key);

    return (total_cycle * 1000000ULL) / CPU_Hz;
}

void bsp_dwt_delay_us(uint32_t us) {
    if (CPU_Hz == 0) return;

    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (uint32_t)(((uint64_t)us * CPU_Hz) / 1000000ULL);

    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {}
}
