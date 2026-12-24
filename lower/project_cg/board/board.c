/*
 * Copyright (c) 2006-2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-12-19     RT-Thread    stm32f429igt6 minimal BSP
 */

#include "board.h"

/* ============================================================================
 * 硬件晶振 / 目标主频配置
 *
 * BSP_HSE_MHZ = 25，已由原理图确认：Y1 标注 "25MHZ 4脚 无源"，
 * C76/C77 = 18pF 负载电容，接 PH0-OSC_IN / PH1-OSC_OUT；
 * 亦与已验证可烧录、可正常运行的参考工程 Stm32F29（25MHz 晶振）一致。
 *
 * 之前按 8MHz 配 PLLM=4/PLLN=168 时，实际 SYSCLK = 25/4*168/2 = 525MHz
 * 严重超频 → 切到 PLL 后内核崩溃 → "烧一次就锁死、DAP 可连但 CPU attach 失败"。
 *
 * 兼容性：公式按 VCO in = 1MHz 计算，改 BSP_HSE_MHZ 即可适配其它晶振
 * （如 8MHz → PLLM=8，仍得 168MHz）；此时须同步全局宏 HSE_VALUE、
 * system_stm32f4xx.c 与 stm32f4xx_hal_conf.h，否则 g_hse_mismatch 会报警告。
 *
 * PLL 计算：
 *   VCO in  = HSE / PLLM      = 1 MHz
 *   VCO out = VCO in * PLLN   = 336 MHz
 *   SYSCLK  = VCO out / PLLP  = 336 / 2 = 168 MHz
 *   PLLQ    = 8  -> 42 MHz (USB/SDIO 需要 <=48MHz)
 *   HCLK=168MHz, PCLK1=42MHz, PCLK2=84MHz, VOS=Scale1, FLASH 5WS
 * ==========================================================================*/
#ifndef BSP_HSE_MHZ
#define BSP_HSE_MHZ   25
#endif

#define BSP_VCO_IN_MHZ  1
#define BSP_PLLM        (BSP_HSE_MHZ / BSP_VCO_IN_MHZ)
#define BSP_PLLN        336
#define BSP_PLLQ        8
#define BSP_PLLP_ENC    RCC_PLLP_DIV2

/* 固定次数轮询上限，不依赖 SysTick / HAL_GetTick（早期 tick 未就绪时 HAL 的
 * 超时循环可能永远不退出，这就是之前"卡死不退出 / 烧一次就锁死"的机制）。
 * 以 HSI 16MHz 计，2000000 次循环约数百 ms，足够 HSE 起振与 PLL 锁定。 */
#define CLK_POLL_MAX    2000000UL

/* 时钟配置诊断（调试器里直接看，main() 也会打印到串口）
 * g_clk_fail_stage: 0=成功, 1=HSE 起振超时, 2=PLL 关闭超时, 3=PLL 锁定超时,
 *                   4=SYSCLK 切换超时, 5=FLASH latency 设置失败, 9=其它失败
 * g_clk_status    : HAL 返回值 (1=HAL_ERROR, 2=HAL_BUSY, 3=HAL_TIMEOUT)
 * g_hse_mismatch  : 1 表示 HSE_VALUE 与 BSP_HSE_MHZ 不一致 */
volatile rt_uint32_t g_clk_fail_stage = 0;
volatile rt_uint32_t g_clk_status = 0;
volatile rt_uint32_t g_hse_mismatch = 0;

/* 启动映射诊断：记录复位瞬间 SYSCFG_MEMRMP 的 MEM_MODE[2:0] 与 VTOR。
 * MEM_MODE=0 -> 主 Flash(0x08000000) 映射到 0x00000000，正常启动；
 * MEM_MODE=1 -> 系统存储器(ST bootloader, 0x1FFF0000) 映射到 0x00000000，
 *               此时复位后 PC 落在 0x1FFFxxxx，用户程序不运行、串口无输出，
 *               表现就是"连接串口后卡死且没输出"。
 * 触发原因：BOOT0 被拉高，或执行过 jump2bl 后重映射位残留。
 * 注意：AIRCR.SYSRESETREQ 软件复位会重新采样 BOOT 引脚，
 *       所以 BOOT0 若被硬件拉高，只有断电并把 BOOT0 拉低才能彻底恢复。 */
volatile rt_uint32_t g_boot_memrmp = 0;
volatile rt_uint32_t g_boot_vtor = 0;

#define CLK_WAIT_OR(reg, mask, val, st)                       \
    do {                                                      \
        volatile rt_uint32_t _n = CLK_POLL_MAX;               \
        while ((((reg) & (mask)) != (val)) && (--_n != 0u))  \
        {                                                     \
        }                                                     \
        if (_n == 0u)                                         \
        {                                                     \
            g_clk_fail_stage = (st);                          \
            g_clk_status = (rt_uint32_t)HAL_TIMEOUT;           \
            return HAL_TIMEOUT;                               \
        }                                                     \
    } while (0)

/* 纯寄存器级时钟配置：不使用 HAL_RCC_OscConfig / HAL_RCC_ClockConfig /
 * HAL_PWREx_EnableOverDrive —— 这三个函数内部都有依赖 HAL_GetTick() 的超时
 * while 循环，在板级初始化早期 tick 尚未稳定时会变成死循环。
 * 168MHz 属于 VOS1 常规范围，不需要 Over-Drive（>168MHz 才需要）。
 */
static HAL_StatusTypeDef SystemClock_Config_Reg(void)
{
    /* 1) 电源：使能 PWR 时钟并设为电压等级 Scale1 */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 2) 切到高频之前先增加 FLASH 等待周期（168MHz @VOS1 需要 5WS） */
    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_5);
    if (__HAL_FLASH_GET_LATENCY() != FLASH_LATENCY_5)
    {
        g_clk_fail_stage = 5;
        g_clk_status = (rt_uint32_t)HAL_ERROR;
        return HAL_ERROR;
    }

    /* 3) APB 分频先拉到最大，保证切换瞬间不出现超规格的总线频率 */
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE1, RCC_HCLK_DIV16);
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE2, (RCC_HCLK_DIV16 << 3));
    MODIFY_REG(RCC->CFGR, RCC_CFGR_HPRE, RCC_SYSCLK_DIV1);

    /* 4) 开启 HSE 并等待就绪 */
    SET_BIT(RCC->CR, RCC_CR_HSEON);
    CLK_WAIT_OR(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 1);

    /* 5) 确认 PLL 已关闭（PLLCFGR 只能在 PLLOFF 时改写） */
    CLEAR_BIT(RCC->CR, RCC_CR_PLLON);
    CLK_WAIT_OR(RCC->CR, RCC_CR_PLLRDY, 0u, 2);

    /* 6) 写 PLLCFGR：PLLSRC=HSE, PLLM, PLLN, PLLP, PLLQ
     *    PLLP 寄存器位 = ((HAL 编码值 >> 1) - 1) << RCC_PLLCFGR_PLLP_Pos */
    WRITE_REG(RCC->PLLCFGR,
              RCC_PLLCFGR_PLLSRC_HSE |
              ((rt_uint32_t)BSP_PLLM) |
              ((rt_uint32_t)BSP_PLLN << RCC_PLLCFGR_PLLN_Pos) |
              ((((rt_uint32_t)BSP_PLLP_ENC >> 1U) - 1U) << RCC_PLLCFGR_PLLP_Pos) |
              ((rt_uint32_t)BSP_PLLQ << RCC_PLLCFGR_PLLQ_Pos));

    /* 7) 开启 PLL 并等待锁定 */
    SET_BIT(RCC->CR, RCC_CR_PLLON);
    CLK_WAIT_OR(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 3);

    /* 8) 切换 SYSCLK 到 PLLCLK 并等待 SWS 确认 */
    MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_PLL);
    CLK_WAIT_OR(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, 4);

    /* 9) 设置目标总线分频：PCLK1 = HCLK/4, PCLK2 = HCLK/2 */
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE1, RCC_HCLK_DIV4);
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE2, (RCC_HCLK_DIV2 << 3));

    return HAL_OK;
}

/* 任何一步失败都退回内部 HSI 16MHz：系统仍能启动、串口仍能打印诊断，
 * 不会停在死循环里让调试器彻底连不上。 */
static void SystemClock_FallbackHSI(void)
{
    volatile rt_uint32_t n = CLK_POLL_MAX;

    MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_HSI);
    while (((RCC->CFGR & RCC_CFGR_SWS) != 0u) && (--n != 0u))
    {
    }
    (void)n;

    CLEAR_BIT(RCC->CR, RCC_CR_PLLON | RCC_CR_HSEON);
    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_0);
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE1, RCC_HCLK_DIV1);
    MODIFY_REG(RCC->CFGR, RCC_CFGR_PPRE2, (RCC_HCLK_DIV1 << 3));
    MODIFY_REG(RCC->CFGR, RCC_CFGR_HPRE, RCC_SYSCLK_DIV1);

    /* 按 HSI 频率重配 SysTick（内部会调用 SystemCoreClockUpdate） */
    HAL_InitTick(TICK_INT_PRIORITY);
    SystemCoreClockUpdate();
}

/* 尽早把存储器映射纠正回主 Flash：
 * 若上一步是 "jump2bl / BOOT0=1" 且只做了软件复位，SYSCFG_MEMRMP 可能仍把
 * 系统存储器映射到 0x00000000，导致中断向量表指向 bootloader、SysTick/
 * USART1 中断跳进 bootloader 代码，系统表现为卡死。
 * 用户程序一旦能执行到这里，就把映射与 VTOR 都恢复成主 Flash。 */
static void SystemBoot_ForceFlashMap(void)
{
    /* 必须先记录再修改，供 main() 打印诊断 */
    g_boot_memrmp = SYSCFG->MEMRMP & 0x07u;
    g_boot_vtor   = SCB->VTOR;

    __HAL_RCC_SYSCFG_CLK_ENABLE();
    CLEAR_BIT(SYSCFG->MEMRMP, SYSCFG_MEMRMP_MEM_MODE);
    SCB->VTOR = STM32_FLASH_START_ADRESS;
}

void SystemClock_Config(void)
{
    HAL_StatusTypeDef ret;

    SystemBoot_ForceFlashMap();

    /* 调试口保护：Sleep/Stop/Standby 下保持 SWD 有效（DBGMCU_CR = 0xE0042004） */
    {
        volatile rt_uint32_t *dbgmcu_cr = (volatile rt_uint32_t *)0xE0042004u;
        *dbgmcu_cr |= 0x00000007u;   /* DBG_SLEEP | DBG_STOP | DBG_STANDBY */
    }

    /* HSE_VALUE 与晶振一致性自检：SystemCoreClockUpdate() 用 HSE_VALUE 计算
     * SystemCoreClock，不一致会导致 SysTick、波特率、延时全部错乱。 */
#ifdef HSE_VALUE
    if ((rt_uint32_t)HSE_VALUE != (rt_uint32_t)(BSP_HSE_MHZ * 1000000UL))
    {
        g_hse_mismatch = 1u;
    }
#endif

    ret = SystemClock_Config_Reg();
    if (ret != HAL_OK)
    {
        if (g_clk_fail_stage == 0u)
        {
            g_clk_fail_stage = 9u;
        }
        SystemClock_FallbackHSI();
        return;
    }

    g_clk_fail_stage = 0u;
    g_clk_status = 0u;

    /* 按新的 168MHz 重配 SysTick 时基并刷新 SystemCoreClock */
    HAL_InitTick(TICK_INT_PRIORITY);
    SystemCoreClockUpdate();
}
