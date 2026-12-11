/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include <math.h>
#include "arm_math.h"
#include "oc_fetch_stress.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- overclock target ----------------------------------------------------
 * SYSCLK = 5 MHz x OC_PLL_N      (PLLM = 5, PLLP = 1, VCO wide range <= 960)
 *
 * WHERE THE OVERCLOCK LIVES
 *   Only in this USER CODE section and in OC_ClockApply(), which is called
 *   from the USER CODE SysInit block of main(). SystemClock_Config() is the
 *   untouched CubeMX 480 MHz version, so re-generating code from the .ioc
 *   produces no diff and the overclock survives any number of regenerations.
 *   The only CubeMX setting this depends on is HSE = 25 MHz (HSE_VALUE in
 *   stm32h7xx_hal_conf.h); PLLM = 5 assumes that.
 *
 *   120 -> 600 MHz   128 -> 640   132 -> 660   136 -> 680   140 -> 700
 *   141 -> 705       142 -> 710   143 -> 715   144 -> 720   145 -> 725
 *   146 -> 730       147 -> 735   148 -> 740   149 -> 745   150 -> 750
 *   151 -> 755       152 -> 760   153 -> 765   154 -> 770   155 -> 775
 *   156 -> 780       157 -> 785   158 -> 790   159 -> 795   160 -> 800
 *
 * MEASUREMENTS - complete record, same firmware and checksums throughout
 *
 *  CPU   HPRE  AXI     FLASH  I$  D$   cyc/it  Mit/s   MB/s   verdict
 *  750   /4    187.5   5      -   -    6.00    124.9    235   stable, max clock
 *  755   /4    188.75  15     -   -    -       -        -     marginal: dies
 *                                                             after 1..5 reports
 *  755   /2    377.5   15     -   -    -       -        -     marginal (earlier
 *                                                             run, before /4)
 *  750   /2    375.0   8/15   -   -    -       -        -     dies on switch
 *  800   /2    400.0   8/15   -   -    -       -        -     dies on switch
 *  800   /4    200.0   15     -   -    -       -        -     dies on switch
 *  740   /2    370.0   7      -   -    6.00    123.3    422   stable
 *  730   /2    365.0   7      on  -    -       -        -     stable
 *  720   /2    360.0   7      on  -    -       -        -     stable
 *  730   /2    365.0   7      on  on   -       -        -     HardFault, seconds
 *  720   /2    360.0   7      on  on   -       -        -     HardFault, seconds
 *  710   /2    355.0   7      on  on   6.00    118.3    986   DIED after 1036
 *                                                             reports (~17 min)
 *
 * What the table says
 *
 * 1. 750/2 and 755/2 fail while 750/4 works at the same CPU clock -> the wall
 *    there is the AXI bus (375..385 MHz), not the core.
 * 2. 755/4 and 800 fail at any divider -> the core itself tops out at 750 MHz
 *    at VOS0 (1.35 V, already the highest regulator setting).
 * 3. Adding the I-cache costs ~10..20 MHz; adding the D-cache costs another
 *    ~15..20 MHz. The D-cache load path (tag lookup -> compare -> data RAM ->
 *    way mux -> align -> result) is the longest combinational path in the
 *    core, so it is the first thing that stops closing when the clock rises.
 * 4. 710 MHz with both caches is NOT usable: it survived 800+ reports once and
 *    then died at report 1036. That is the worst failure mode - a rare-event
 *    timing marginality that passes every short test. Treat 710 as a ceiling
 *    that must be backed off from, not as a working point.
 * 5. The "hangs after a few minutes" that 700 MHz showed were NOT the clock.
 *    They were HAL_UART_Transmit() leaving gState stuck at BUSY_TX after one
 *    timeout, which silently swallows every later message while the CPU keeps
 *    running - indistinguishable from a dead core from the outside. With that
 *    fixed, 700 MHz with I-cache + D-cache ran for over an hour of continuous
 *    ADC/FFT/UART load without a fault.
 *
 * FINAL STATE: 700 MHz, HPRE /2, FLASH_LATENCY_4, I-cache + D-cache + MPU,
 * ADC3 on the internal temperature sensor, 2048-point CMSIS-DSP FFT per block.
 * Verified 1 h+. For a delivered product still back off to 660..680 and soak
 * for hours: AXI at 350 MHz runs 46 % over the 240 MHz spec and that is the
 * part with no measurement backing its long-term reliability.
 *
 * FLASH LATENCY, measured with the fetch stress test (see OC_FetchStressTest):
 *
 *     FLASH_WS   line delay   cyc/pass   result
 *     2          8.6 ns       --         HardFault
 *     3         11.4 ns       36,734     checksum OK
 *     4         14.3 ns       40,367     checksum OK
 *     7         22.9 ns       49,893     checksum OK
 *
 *   The three passing points fit T = 23,575 + 1,645 x (line delay in CPU
 *   cycles) to within 0.9 %, which says the fetch time is dominated purely by
 *   the configured wait states. Failing at 2 WS and passing at 3 WS brackets
 *   the real array access time between 8.6 and 11.4 ns, i.e. the family
 *   datasheet number behind CubeMX's 4 WS at 240 MHz (20.8 ns) is at least 2x
 *   conservative for this die. 4 WS therefore leaves 25..67 % margin, 3 WS
 *   leaves 0..33 % - do not ship 3.
 *
 *   The 19 % that 4 WS buys over 7 WS is a fetch-only figure: this test runs
 *   48.5 KB of code straight through with zero reuse, which no real program
 *   does. The same change is worth 2.7 % on the FFT, because real code loops
 *   and the I-cache hides the latency. Judge FLASH_LATENCY with the checksum,
 *   not with cyc/pass.
 *
 * Caches are worth more than the clock for DSP work (measured on this board):
 *   750/4 no cache : 235 MB/s
 *   740/2 no cache : 422 MB/s
 *   710/2 I+D      : 986 MB/s   (2.3x the uncached bus, for -4 % CPU)
 *
 * Anything that streams samples (FFT, FIR, averaging, audio chains) gains far
 * more from the D-cache than from the last 30 MHz of core clock.
 *
 * DSP THROUGHPUT, measured at 700 MHz with I-cache + D-cache enabled
 * (TIM15 gives 1 MHz on the DAC and ADC, PA4 looped to PA5):
 *
 *   2048-point real FFT, CMSIS-DSP arm_rfft_fast_f32, hardware float
 *       101772 cycles = 145 us      min 100957 / max 105026 over a long run
 *       49.7 cycles per point       -> about 6900 FFT/s
 *
 *   Filling 2048 samples at 1 MSPS takes 2048 us, so one FFT costs 7.1 % of
 *   the CPU on a continuous stream and the rest of the chain (FIR, demod,
 *   output) has plenty of room.
 *
 * HOW IT SCALES WITH THE CORE CLOCK, measured on a scope against the PE2
 * marker (pulse width = duration of arm_rfft_fast_f32):
 *
 *     core      measured        implied cycles     vs 700 MHz
 *     600 MHz   171..173 us     103,200            0.996
 *     660 MHz   156..157 us     103,290            0.997
 *     700 MHz   147..149 us     103,600            1.000
 *
 *   The implied cycle count is flat within 0.4 %, so this FFT is purely compute
 *   bound: there is no memory bottleneck to absorb the gain and every MHz of
 *   core clock turns straight into FFT throughput. Extrapolating, the stock
 *   480 MHz build would need about 216 us - the overclock is worth 1.46x on
 *   real DSP work.
 *
 *   Note the diminishing return: 600 -> 660 MHz buys 9.9 %, 660 -> 700 MHz
 *   only 5.7 %. Given that 710 MHz died after 1036 reports, 660..680 is the
 *   sane working range if long-term reliability matters more than 6 %.
 *
 * No software lever is left above 750 MHz: VOS0 is the highest regulator
 * setting and the flash latency is already tuned. Only cooling could move it.
 * ------------------------------------------------------------------------ */
#define OC_PLL_N         140U //140

/* FLASH wait states are counted in HCLK cycles, not in CPU cycles, so the
 * value depends on the HPRE divider below rather than on the CPU frequency:
 *   HPRE = /2, 700 MHz -> HCLK 350 MHz -> 7 WS is the datasheet-safe value,
 *                        4 WS is what this die was measured to take (see the
 *                        FLASH LATENCY table at the top of this file - the
 *                        fetch stress test fails at 2 WS and passes from 3)
 *   HPRE = /4, 750 MHz -> HCLK 187.5 MHz -> 3..4 WS                       */
#define OC_FLASH_WS      FLASH_LATENCY_7

/* HCLK divider: /2 gives AXI = SYSCLK/2 (over the 240 MHz spec above 480 MHz),
 * /4 gives AXI = SYSCLK/4 (always within spec). /2 is the working choice: with
 * the D-cache on it is worth 986 vs 235 MB/s. /4 is only needed to reach
 * 750 MHz.                                                               */
#define OC_AHB_DIV       RCC_HCLK_DIV2

/* Overclock test harness tuning */
#define OC_BLOCK_ITER     1000000UL   /* deterministic work block (checksum) */
#define OC_STRESS_MS      800UL       /* ~80 % CPU load -> thermal stress    */
#define OC_LOOP_DELAY_MS  200UL       /* idle part of one report period      */
#define OC_DAC_SETTLE_MS  20UL        /* DAC/ADC settling between points     */

/* ---- triangle + DMA capture ---------------------------------------------
 * TIM15 TRGO drives both converters. The trigger is set to OC_TRIG_HZ at run
 * time, so 100 DAC points per period give exactly 10 kHz.
 * Both buffers are 32-byte aligned because the D-cache is enabled and DMA
 * buffers need cache maintenance.
 * ------------------------------------------------------------------------ */
#define OC_TRIG_HZ        1000000UL   /* reference trigger rate (see below) */
#define OC_DAC_POINTS     100U        /* 1 MHz / 100 = 10 kHz triangle      */
#define OC_ADC_POINTS     2048U       /* one capture                        */

/* 0 = leave TIM15 exactly as CubeMX configured it, so Period in the .ioc is
 * authoritative and the real trigger rate is read back from ARR. Set it to a
 * frequency only when the trigger must be forced from code. */
#define OC_TRIG_OVERRIDE_HZ   0U

/* ---- FFT -----------------------------------------------------------------
 * One 2048-point real FFT per capture via CMSIS-DSP arm_rfft_fast_f32, timed
 * with DWT->CYCCNT. The statistics line is printed after every block; raise
 * OC_FFT_REPORT_EVERY to thin it out, or set it to 0 for a completely silent
 * stream (the '#' prefix keeps it out of the index,adc,fft rows either way).
 * ------------------------------------------------------------------------ */
#define OC_FFT_N              2048U
#define OC_FFT_REPORT_EVERY   1U

/* ---- temperature and fundamental -----------------------------------------
 * A 16-bit conversion costs sampling + 8.5 ADC clocks. With the CubeMX
 * sampling time of 8.5 cycles that is 17 clocks, used only for the initial
 * estimate of the sample rate - the real rate is measured per capture.
 *
 * OC_F0_SKIP_BINS ignores DC and the low bins it smears over. A bin count
 * rather than a frequency, so it keeps working when CubeMX changes the TIM15
 * Period and the sample rate moves: with a rectangular window the DC term
 * leaks into the first two or three bins and would otherwise win the peak
 * search every single time.
 * ------------------------------------------------------------------------ */
#define OC_ADC_CONV_CLKS      17U
#define OC_F0_SKIP_BINS       5U
#define OC_F0_MIN_MAG         100.0f

/* DS temperature sensor calibration: TS_CAL1 at 30 C, TS_CAL2 at 110 C on
 * revision Y and 130 C on revision V, both 16-bit codes taken at VDDA 3.3 V -
 * which is what a 16-bit ADC3 gives here. */
#define OC_TS_CAL1   (*(volatile uint16_t *)0x1FF1E820UL)
#define OC_TS_CAL2   (*(volatile uint16_t *)0x1FF1E840UL)
#define OC_TS_CAL1_C      30
#define OC_TS_CAL2_C      ((((DBGMCU->IDCODE) >> 16) <= 0x1003U) ? 110 : 130)

#if (OC_ADC_POINTS != OC_FFT_N)
#error "the FFT length must match the capture length"
#endif

/* ---- scope marker on PE2 -------------------------------------------------
 * Plain push-pull output at very-high speed. BSRR is a single 32-bit store:
 * no read-modify-write, so it cannot disturb the other pins of port E, and it
 * needs no library call. The low half sets, the high half clears, so the two
 * macros are one cycle each and the pin edge lands within a couple of cycles
 * of the instruction that follows.
 *
 * Width of the pulse therefore equals the FFT duration, the same span that
 * DWT->CYCCNT measures - the two numbers should agree on the scope.
 * ------------------------------------------------------------------------ */
#define OC_MARK_HIGH()   (GPIO_FLAG_GPIO_Port->BSRR = (uint32_t)GPIO_FLAG_Pin)
#define OC_MARK_LOW()    (GPIO_FLAG_GPIO_Port->BSRR = \
                          ((uint32_t)GPIO_FLAG_Pin << 16U))

/* ---- memory path test ----------------------------------------------------
 * Everything else in this harness runs out of registers and the stack, and the
 * stack lives in DTCM (0x20000000) which is NOT on the AXI bus. So the CPU
 * benchmark is blind to AXI/APB problems. This buffer sits in AXI SRAM (D1)
 * and is walked with volatile accesses, which exercises the real bus.
 *
 * Note: with the D-cache enabled this reports cache+bus behaviour (burst line
 * fills), not the raw single-beat bus: 422 MB/s without cache vs 986 MB/s with
 * it, on the same buffer. Both numbers are useful, so record which one you are
 * looking at.
 *
 * 0x24040000 is 256 KB into AXI SRAM; the linker only uses the first ~2 KB
 * (execution region RW_IRAM2, size 0x7D8), so this range is free.
 * ------------------------------------------------------------------------ */
#define OC_MEM_BASE       0x24040000UL        /* AXI SRAM, free area        */
#define OC_MEM_WORDS      16384UL             /* 64 KB                      */
/* sum of (3*i + 1) for i = 0..16383, the value the buffer must hold after
 * the transform below. Verifies that the bus returned every word correctly. */
#define OC_MEM_SUM        402644992UL

/* Mathematically exact result of one OC_BLOCK_ITER block with the seed set in
 * OC_TestInit(). Verified independently (0x25C6F7E7). It is clock independent,
 * so it must be reproduced at ANY CPU frequency: a mismatch means the core is
 * computing wrong, i.e. the overclock is not stable. Re-measure this constant
 * if OC_BLOCK_ITER is ever changed. */
#define OC_CHK_EXPECT     0x25C6F7E7UL

/* A pure function called with compile-time constants is constant folded away
 * by armclang -O2: the whole 1e6-iteration loop disappears and the benchmark
 * would measure nothing but loop overhead. Keep the body opaque. */
#if defined(__GNUC__)
#define OC_NOINLINE       __attribute__((noinline))
#else
#define OC_NOINLINE
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static char s_oc_line[192];              /* UART formatting buffer            */
static volatile uint32_t s_oc_seed;      /* benchmark seed, read at run time  */
static volatile uint32_t s_oc_sink;      /* benchmark side effect (anti-LICM) */
static volatile uint32_t s_oc_rd_cyc;    /* cycles of the last read sweep pass */

static uint16_t s_dac_buf[OC_DAC_POINTS] __attribute__((aligned(32)));
static uint16_t s_adc_buf[OC_ADC_POINTS] __attribute__((aligned(32)));

static float32_t s_fft_in[OC_FFT_N]  __attribute__((aligned(32)));
static float32_t s_fft_out[OC_FFT_N] __attribute__((aligned(32)));
static float32_t s_fft_mag[OC_FFT_N] __attribute__((aligned(32)));
static arm_rfft_fast_instance_f32 s_fft_inst;
static uint32_t s_fft_cyc_min;
static uint32_t s_fft_cyc_max;
static uint32_t s_blk_count;
static uint32_t s_adc_fs_hz;
static uint32_t s_trig_hz;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void OC_UartPrintf(const char *fmt, ...);
static void OC_TestInit(void);
static void OC_ReportClock(void);
static uint32_t OC_SelfTest(void);
static OC_NOINLINE uint32_t OC_LcgBlock(uint32_t iters, uint32_t seed);
static void OC_StressTest(void);
static void OC_MemTest(void);
static void OC_MemReadSweep(void);
static void OC_ClockApply(void);
static uint32_t OC_AdcOnce(void);
static void OC_DacAdcLoopback(void);
static void OC_TriangleStart(void);
static void OC_SysTickCheck(void);
static void OC_FetchStressTest(void);
static void OC_FftInit(void);
static uint32_t OC_AdcSampleRate(void);
static uint32_t OC_ReadTempRaw(void);
static int32_t  OC_RawToTemp_x10(uint32_t raw);
static uint32_t OC_FindF0_x10(uint32_t fs_hz);
static void OC_AdcCapturePrint(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===========================================================================
 *  Overclock test harness (currently 700 MHz, was 480 MHz)
 *
 *  OC_ReportClock() : prints the clock tree that is really programmed, read
 *                     back from the RCC registers (not from the .ioc).
 *  OC_SelfTest()    : analytic self checks. The expected results come from
 *                     mathematics, not from the compiler, so a PASS proves
 *                     that core / FPU / flash still execute correctly at the
 *                     new frequency.
 *  OC_StressTest()  : runs a fixed integer workload (LCG) flat out for
 *                     OC_STRESS_MS and reports cycles per iteration plus a
 *                     block checksum. That checksum is frequency independent,
 *                     so it must be identical to the value obtained with the
 *                     original 480 MHz build.
 *
 *  Note: the absolute frequency cannot be proven from firmware alone, because
 *  UART baud rate, SysTick and the DWT all derive from the same PLL. If the
 *  real 600 MHz has to be confirmed, put a scope on an MCO pin.
 * ========================================================================= */

static void OC_UartPrintf(const char *fmt, ...)
{
  va_list ap;
  int len;

  va_start(ap, fmt);
  len = vsnprintf(s_oc_line, sizeof(s_oc_line), fmt, ap);
  va_end(ap);

  if (len > 0)
  {
    if (len > (int)(sizeof(s_oc_line) - 1U))
    {
      len = (int)(sizeof(s_oc_line) - 1U);
    }
    if (HAL_UART_Transmit(&huart1, (uint8_t *)s_oc_line, (uint16_t)len, 100U) != HAL_OK)
    {
      /* A transmit that timed out once leaves gState stuck at BUSY_TX, and
       * every later HAL_UART_Transmit() then returns HAL_BUSY immediately -
       * so one glitch silences the whole session and looks exactly like a
       * CPU hang. Force the state back so the next call gets a chance. */
      huart1.gState = HAL_UART_STATE_READY;
      huart1.RxState = HAL_UART_STATE_READY;
    }
  }
}

static void OC_TestInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* Volatile store: the compiler must not know the seed, otherwise the whole
   * benchmark loop is evaluated at compile time (measured: it was).        */
  s_oc_seed = 0x12345678UL;
}

static void OC_ReportClock(void)
{
  uint32_t divr;
  uint32_t m, n, p, q, r;
  uint32_t vco;
  uint32_t ws;

  divr = RCC->PLL1DIVR;
  n = (divr & RCC_PLL1DIVR_N1) + 1U;
  p = ((divr & RCC_PLL1DIVR_P1) >> RCC_PLL1DIVR_P1_Pos) + 1U;
  q = ((divr & RCC_PLL1DIVR_Q1) >> RCC_PLL1DIVR_Q1_Pos) + 1U;
  r = ((divr & RCC_PLL1DIVR_R1) >> RCC_PLL1DIVR_R1_Pos) + 1U;
  m = (RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM1) >> RCC_PLLCKSELR_DIVM1_Pos;
  vco = (uint32_t)((HSE_VALUE / m) * n);
  ws = FLASH->ACR & FLASH_ACR_LATENCY;

  OC_UartPrintf("\r\n");
  OC_UartPrintf("===== STM32H743VIT6 - %u MHz overclock test =====\r\n",
                (unsigned int)(SystemCoreClock / 1000000U));
  OC_UartPrintf(" SYSCLK (CPU)  : %u Hz\r\n", (unsigned int)SystemCoreClock);
  OC_UartPrintf(" HCLK   (AXI)  : %u Hz\r\n", (unsigned int)HAL_RCC_GetHCLKFreq());
  OC_UartPrintf(" PCLK1  (APB1) : %u Hz\r\n", (unsigned int)HAL_RCC_GetPCLK1Freq());
  OC_UartPrintf(" PCLK2  (APB2) : %u Hz\r\n", (unsigned int)HAL_RCC_GetPCLK2Freq());
  OC_UartPrintf(" PLL1          : M=%u N=%u P=%u Q=%u R=%u\r\n",
                (unsigned int)m, (unsigned int)n, (unsigned int)p,
                (unsigned int)q, (unsigned int)r);
  OC_UartPrintf(" PLL1 VCO      : %u Hz\r\n", (unsigned int)vco);
  OC_UartPrintf(" FLASH latency : %u wait state(s)\r\n", (unsigned int)ws);
  OC_UartPrintf("==================================================\r\n");
}

static uint32_t OC_SelfTest(void)
{
  uint64_t sum64 = 0U;
  uint32_t i;
  float acc;

  /* (1) 64-bit accumulate over 1e6 steps: sum(1..1e6) = 500000500000 */
  for (i = 1U; i <= 1000000U; i++)
  {
    sum64 += (uint64_t)i;
  }
  if (sum64 != 500000500000ULL)
  {
    return 1U;
  }

  /* (2) 64-bit division and modulo */
  if ((123456789ULL / 7U) != 17636684ULL)
  {
    return 2U;
  }
  if ((123456789ULL % 7U) != 1ULL)
  {
    return 3U;
  }

  /* (3) FPU accumulate: 1000 x 0.1f = 100.0f, allowing float rounding */
  acc = 0.0f;
  for (i = 0U; i < 1000U; i++)
  {
    acc += 0.1f;
  }
  if ((acc < 99.99f) || (acc > 100.01f))
  {
    return 4U;
  }

  /* (4) FPU divide / multiply round trip */
  acc = 1.0f / 3.0f;
  acc = acc * 3.0f;
  if ((acc < 0.999999f) || (acc > 1.000001f))
  {
    return 5U;
  }

  return 0U;
}

/* One deterministic work block. The checksum depends only on the algorithm and
 * the seed, never on the CPU clock, so every build must return OC_CHK_EXPECT.
 *
 * Two optimiser traps have to be blocked here, both were hit for real:
 *  - the seed is passed in at run time (volatile load), otherwise armclang
 *    evaluates the whole 1e6-iteration loop at compile time;
 *  - the volatile sink makes this function impure, otherwise LLVM hoists the
 *    loop-invariant call out of the caller's do-while and the benchmark
 *    measures nothing but the loop overhead. */
static OC_NOINLINE uint32_t OC_LcgBlock(uint32_t iters, uint32_t seed)
{
  uint32_t i;
  uint32_t x = seed;
  uint32_t sum = 0U;

  for (i = 0U; i < iters; i++)
  {
    x = (x * 1664525UL) + 1013904223UL;      /* classic LCG recurrence */
    sum += (x >> 13) ^ (x * 3UL);
  }

  s_oc_sink = x ^ sum;
  return s_oc_sink;
}

static void OC_StressTest(void)
{
  static uint32_t run = 0U;
  uint32_t blocks = 0U;
  uint32_t bad = 0U;
  uint32_t chk = 0U;
  uint32_t seed = s_oc_seed;
  uint32_t cyc0, cyc;
  uint32_t t0;
  uint32_t cpi100;
  uint32_t mit10;
  uint64_t iters = 0U;

  cyc0 = DWT->CYCCNT;
  t0 = HAL_GetTick();

  do
  {
    chk = OC_LcgBlock(OC_BLOCK_ITER, seed);  /* must always be OC_CHK_EXPECT */
    if (chk != OC_CHK_EXPECT)
    {
      bad++;                                 /* silent corruption -> unstable */
    }
    iters += (uint64_t)OC_BLOCK_ITER;
    blocks++;
  } while ((HAL_GetTick() - t0) < OC_STRESS_MS);

  cyc = DWT->CYCCNT - cyc0;                  /* fits in 32 bit: ~0.8 s   */
  if (cyc == 0U)
  {
    cyc = 1U;
  }

  cpi100 = (uint32_t)(((uint64_t)cyc * 100ULL) / iters);            /* cycles/iter x100 */
  mit10  = (uint32_t)((iters * (uint64_t)(SystemCoreClock / 1000000U) * 10ULL)
                      / (uint64_t)cyc);                             /* M it/s x10       */

  run++;

  /* The LCG body cannot execute in less than ~2 cycles per iteration. A lower
   * figure means the compiler removed the work again and the numbers below are
   * meaningless - report that instead of printing garbage. */
  if (cpi100 < 200U)
  {
    OC_UartPrintf("[%3u] BENCHMARK INVALID (%u blocks) - work loop optimised away\r\n",
                  (unsigned int)run, (unsigned int)blocks);
    return;
  }

  OC_UartPrintf("[%3u] %5u blk | %9u cyc | %u.%02u cyc/it | %u.%01u Mit/s | chk 0x%08X %s\r\n",
                (unsigned int)run, (unsigned int)blocks, (unsigned int)cyc,
                (unsigned int)(cpi100 / 100U), (unsigned int)(cpi100 % 100U),
                (unsigned int)(mit10 / 10U), (unsigned int)(mit10 % 10U),
                (unsigned int)chk,
                (bad == 0U) ? "OK" : "MISMATCH");
}

/* Memory path test: walks a 64 KB buffer in AXI SRAM. Reports the bandwidth
 * and checks the data, which is the only way this harness can see an unstable
 * AXI/APB bus (the CPU benchmark never leaves the core). */
static void OC_MemTest(void)
{
  static uint32_t run = 0U;
  volatile uint32_t *p = (volatile uint32_t *)OC_MEM_BASE;
  uint32_t i;
  uint32_t sum = 0U;
  uint32_t cyc0, cyc;
  uint32_t mbs;

  for (i = 0U; i < OC_MEM_WORDS; i++)
  {
    p[i] = i;
  }

  cyc0 = DWT->CYCCNT;
  for (i = 0U; i < OC_MEM_WORDS; i++)
  {
    p[i] = (p[i] * 3U) + 1U;                 /* read-modify-write: 8 B/word */
  }
  cyc = DWT->CYCCNT - cyc0;
  if (cyc == 0U)
  {
    cyc = 1U;
  }

  for (i = 0U; i < OC_MEM_WORDS; i++)
  {
    sum += p[i];
  }

  run++;
  if ((run % 5U) != 1U)
  {
    return;                                  /* one line every 5 loops     */
  }

  /* MB/s = (words x 8 bytes) x f_cpu / cyc / 1e6 */
  mbs = (uint32_t)((OC_MEM_WORDS * 8ULL * (uint64_t)(SystemCoreClock / 1000000U))
                   / (uint64_t)cyc);

  OC_UartPrintf(" mem   : %u KB rw | %u cyc | %u MB/s | sum 0x%08X %s\r\n",
                (unsigned int)((OC_MEM_WORDS * 4UL) / 1024UL),
                (unsigned int)cyc, (unsigned int)mbs, (unsigned int)sum,
                (sum == OC_MEM_SUM) ? "OK" : "MISMATCH");
}

/* ===========================================================================
 *  Read bandwidth against buffer size - the experiment that separates a bus
 *  limit from a core limit.
 *
 *  Four earlier versions of this measurement all landed between 1115 and 1329
 *  MB/s no matter what the loop looked like: a scalar accumulator, an 8x
 *  unroll, an LDM block loader, and an LDM block loader after cleaning the
 *  cache. Two rounds of "fix" went by without moving the number, which is the
 *  signal that the variable under test was never the one being changed.
 *
 *  The absolute value is also suspicious in a specific way: 1115..1329 is
 *  80..95 % of HCLK x 4 = 1400 MB/s (a 32-bit port) and 40..47 % of
 *  HCLK x 8 = 2800 MB/s (a 64-bit port). So the width of the AXI SRAM port is
 *  the open question, not the loop.
 *
 *  Instead of guessing again, this sweep reads four sizes twice each: once to
 *  pull them into the D-cache, then timed with the lines still resident.
 *
 *      8 K, 16 K   fit in the 16 KB D-cache  -> served from cache
 *     32 K, 64 K   do not fit               -> every line misses
 *
 *  Read the break, not the absolute numbers:
 *
 *    - 8 K much faster than 64 K  -> the core and cache are fine, 64 K is the
 *                                    port, and the port is what it is
 *    - every size in the same place -> the limit is the load path itself, and
 *                                    the 2.8 GB/s figure is not reachable from
 *                                    this core at all
 * ========================================================================= */
static uint32_t OC_MemReadWords(uint32_t words, uint32_t do_clean)
{
  const uint32_t *p = (const uint32_t *)OC_MEM_BASE;
  uint32_t n = words / 8U;
  uint32_t acc = 0U;
  uint32_t cyc0;
  uint32_t cyc;

  s_oc_rd_cyc = 0U;

  if ((words == 0U) || ((words % 8U) != 0U))
  {
    return 0U;
  }

  /* Dropping the lines matters when whatever ran last left the buffer dirty:
   * every miss would then evict a dirty line and the port would carry 32 bytes
   * of writeback per 32 bytes of fill. */
  if (do_clean != 0U)
  {
    SCB_CleanInvalidateDCache_by_Addr((void *)OC_MEM_BASE,
                                      (int32_t)(words * 4U));
  }

  cyc0 = DWT->CYCCNT;
  __asm volatile (
    "1:                        \n\t"
    "ldmia %[p]!, {r4-r11}     \n\t"
    "eor   %[a], %[a], r4      \n\t"
    "subs  %[n], %[n], #1      \n\t"
    "bne   1b                  \n\t"
    : [p] "+r" (p), [n] "+r" (n), [a] "+r" (acc)
    :
    : "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "cc", "memory");
  cyc = DWT->CYCCNT - cyc0;

  s_oc_sink = acc;                         /* keep the loop from vanishing */
  s_oc_rd_cyc = cyc;                       /* diagnostic: raw cycle count */

  if (cyc == 0U)
  {
    cyc = 1U;
  }

  return (uint32_t)(((uint64_t)words * 4ULL *
                     (uint64_t)(SystemCoreClock / 1000000U)) / (uint64_t)cyc);
}

/* ===========================================================================
 *  The same read through 64-bit loads.
 *
 *  Cortex-M7 is a 32-bit core but its load/store unit does take LDRD, which
 *  moves two words per instruction from an 8-byte aligned address. That is the
 *  difference the whole bandwidth question turns on: "without wait state" means
 *  one access completes per clock, so a 32-bit access carries 4 bytes per AXI
 *  clock and a 64-bit one carries 8.
 *
 *  Four LDRDs and the loop overhead come to six instructions per eight words,
 *  comfortably under the eight cycles those eight words need at the port's full
 *  width, so the port - not the core - decides the result.
 * ========================================================================= */
static uint32_t OC_MemRead64(uint32_t words, uint32_t do_clean)
{
  const uint32_t *p = (const uint32_t *)OC_MEM_BASE;
  uint32_t n = words / 8U;                 /* four LDRD = eight words */
  uint32_t cyc0;
  uint32_t cyc;

  s_oc_rd_cyc = 0U;

  if ((words == 0U) || ((words % 8U) != 0U) ||
      (((uint32_t)(uintptr_t)p & 7U) != 0U))
  {
    return 0U;                            /* LDRD needs 8-byte alignment */
  }

  if (do_clean != 0U)
  {
    SCB_CleanInvalidateDCache_by_Addr((void *)OC_MEM_BASE,
                                      (int32_t)(words * 4U));
  }

  cyc0 = DWT->CYCCNT;
  __asm volatile (
    "1:                          \n\t"
    "ldrd  r4,  r5,  [%[p]], #8  \n\t"
    "ldrd  r6,  r7,  [%[p]], #8  \n\t"
    "ldrd  r8,  r9,  [%[p]], #8  \n\t"
    "ldrd  r10, r11, [%[p]], #8  \n\t"
    "subs  %[n], %[n], #1        \n\t"
    "bne   1b                    \n\t"
    : [p] "+r" (p), [n] "+r" (n)
    :
    : "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "cc", "memory");
  cyc = DWT->CYCCNT - cyc0;

  s_oc_rd_cyc = cyc;                       /* diagnostic: raw cycle count */

  if (cyc == 0U)
  {
    cyc = 1U;
  }

  return (uint32_t)(((uint64_t)words * 4ULL *
                     (uint64_t)(SystemCoreClock / 1000000U)) / (uint64_t)cyc);
}

static void OC_MemReadSweep(void)
{
  static const uint32_t kw[4] = { 8U, 16U, 32U, 64U };
  uint32_t theory = (HAL_RCC_GetHCLKFreq() / 1000000U) * 8U;
  uint32_t on[4];
  uint32_t on_cyc[4];
  uint32_t off[4];
  uint32_t off_cyc[4];
  uint32_t i;

  /* Cache on, lines resident where they fit. */
  for (i = 0U; i < 4U; i++)
  {
    (void)OC_MemReadWords(kw[i] * 256U, 1U);     /* fill the cache */
    on[i] = OC_MemReadWords(kw[i] * 256U, 0U);   /* timed */
    on_cyc[i] = (uint32_t)s_oc_rd_cyc;
  }

  /* Cache off. For a streaming read with no reuse the D-cache earns nothing:
   * every access still has to look up a tag it is going to miss, so the
   * comparison is worth making rather than assuming. SCB_DisableDCache cleans
   * and invalidates first, so nothing is lost. */
  SCB_DisableDCache();
  for (i = 0U; i < 4U; i++)
  {
    off[i] = OC_MemReadWords(kw[i] * 256U, 0U);
    off_cyc[i] = (uint32_t)s_oc_rd_cyc;
  }
  SCB_EnableDCache();

  for (i = 0U; i < 4U; i++)
  {
    uint64_t bytes = (uint64_t)kw[i] * 1024ULL;

    /* Computed here from the raw cycle counts rather than trusting the
     * helper's return value: the 64 KB row printed 0 MB/s for two builds
     * while its cycle count was plainly fine, so the bytes/s figure is now
     * derived from what is actually being displayed. */
    on[i] = (uint32_t)((bytes * (uint64_t)(SystemCoreClock / 1000000U)) /
                       ((on_cyc[i] != 0U) ? (uint64_t)on_cyc[i] : 1ULL));
    off[i] = (uint32_t)((bytes * (uint64_t)(SystemCoreClock / 1000000U)) /
                        ((off_cyc[i] != 0U) ? (uint64_t)off_cyc[i] : 1ULL));

    OC_UartPrintf(" rd %2u KB: %5u MB/s (%3u%%) %6u cyc | no cache: %5u MB/s (%3u%%) %6u cyc\r\n",
                  (unsigned)kw[i], (unsigned)on[i],
                  (unsigned)((theory != 0U) ? ((on[i] * 100U) / theory) : 0U),
                  (unsigned)on_cyc[i], (unsigned)off[i],
                  (unsigned)((theory != 0U) ? ((off[i] * 100U) / theory) : 0U),
                  (unsigned)off_cyc[i]);
  }

  /* Same 64 KB, this time through 64-bit loads. If the access width is what
   * limits the figure above, this row should come out roughly twice as fast;
   * if it does not, the width theory is wrong. */
  {
    uint32_t mb;
    uint32_t mc;
    uint32_t nmb;
    uint32_t nmc;

    (void)OC_MemRead64(OC_MEM_WORDS, 1U);          /* fill */
    mb = OC_MemRead64(OC_MEM_WORDS, 0U);           /* timed */
    mc = (uint32_t)s_oc_rd_cyc;

    SCB_DisableDCache();
    (void)OC_MemRead64(OC_MEM_WORDS, 1U);
    nmb = OC_MemRead64(OC_MEM_WORDS, 0U);
    nmc = (uint32_t)s_oc_rd_cyc;
    SCB_EnableDCache();

    /* Recompute both figures from the cycle counts being printed, exactly as
     * the 32-bit rows do: the previous build printed 10563 MB/s next to a
     * 28,742 cycle count, and those two cannot both be true. */
    mb = (uint32_t)(((uint64_t)OC_MEM_WORDS * 4ULL *
                     (uint64_t)(SystemCoreClock / 1000000U)) /
                    ((mc != 0U) ? (uint64_t)mc : 1ULL));
    nmb = (uint32_t)(((uint64_t)OC_MEM_WORDS * 4ULL *
                      (uint64_t)(SystemCoreClock / 1000000U)) /
                     ((nmc != 0U) ? (uint64_t)nmc : 1ULL));

    OC_UartPrintf(" rd 64 KB LDRD(64-bit): %5u MB/s (%3u%%) %6u cyc | no cache: %5u MB/s (%3u%%) %6u cyc\r\n",
                  (unsigned)mb,
                  (unsigned)((theory != 0U) ? ((mb * 100U) / theory) : 0U),
                  (unsigned)mc, (unsigned)nmb,
                  (unsigned)((theory != 0U) ? ((nmb * 100U) / theory) : 0U),
                  (unsigned)nmc);
  }
}

/* ===========================================================================
 *  OC_ClockApply() - the overclock proper
 *
 *  Called from the USER CODE SysInit section, i.e. after CubeMX's stock
 *  SystemClock_Config() (480 MHz) and before the peripheral initialisation,
 *  so re-generating code from the .ioc never touches it.
 *
 *  TWO RULES THAT MUST BE KEPT:
 *
 *  1. SYSCLK has to leave the PLL before the PLL can be re-programmed.
 *     HAL_RCC_OscConfig() only writes the PLL registers when the PLL is NOT
 *     the current SYSCLK source; when it is, the function just compares the
 *     existing values with the requested ones and returns HAL_ERROR on any
 *     mismatch. So step 1 switches SYSCLK to HSI first. Skipping it is the
 *     classic way to get a silent Error_Handler() hang here.
 *
 *  2. It must run BEFORE MX_xxx_Init(). The UART baud rate is derived from
 *     PCLK2 inside MX_USART1_UART_Init(), so the clock tree has to be final
 *     by then - otherwise the console runs at the wrong baud rate.
 * ========================================================================= */
static void OC_ClockApply(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  /* --- 1) SYSCLK: PLL -> HSI, so the PLL becomes re-programmable --------- */
  clk.ClockType    = RCC_CLOCKTYPE_SYSCLK;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  if (HAL_RCC_ClockConfig(&clk, OC_FLASH_WS) != HAL_OK)
  {
    Error_Handler();
  }

  /* --- 2) highest core voltage, 1.35 V (no-op if CubeMX already did it) -- */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  /* --- 3) PLL1: 5 MHz x OC_PLL_N, divided by 1 -> SYSCLK ------------------ */
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_ON;
  osc.PLL.PLLState   = RCC_PLL_ON;
  osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM       = 5;              /* 25 MHz / 5  = 5 MHz reference    */
  osc.PLL.PLLN       = OC_PLL_N;       /* 5 MHz * N   = N*5 MHz VCO        */
  osc.PLL.PLLP       = 1;              /* VCO / 1     = SYSCLK             */
  osc.PLL.PLLQ       = 2;
  osc.PLL.PLLR       = 2;
  osc.PLL.PLLRGE     = RCC_PLL1VCIRANGE_2;
  osc.PLL.PLLVCOSEL  = RCC_PLL1VCOWIDE;
  osc.PLL.PLLFRACN   = 0;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    Error_Handler();
  }

  /* --- 4) CPU / AHB / APB tree ------------------------------------------ */
  clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                     | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.SYSCLKDivider  = RCC_SYSCLK_DIV1;
  clk.AHBCLKDivider  = OC_AHB_DIV;
  clk.APB3CLKDivider = RCC_APB3_DIV2;
  clk.APB1CLKDivider = RCC_APB1_DIV2;
  clk.APB2CLKDivider = RCC_APB2_DIV2;
  clk.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&clk, OC_FLASH_WS) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ===========================================================================
 *  DAC1 -> ADC1 loopback bring-up      PA4 ---- jumper ---- PA5
 *
 *  CubeMX configured both converters on TIM15 TRGO, so nothing is
 *  reconfigured here: start TIM15 (PSC = 0, ARR = 349 -> ~1 MHz update rate),
 *  write a DAC code, wait for the next update event to latch DHR into DOR,
 *  then arm the ADC so that the following trigger converts exactly once.
 *
 *  Scaling check: a 12-bit DAC code C must come back as a 16-bit ADC code
 *  C * 16, so 'diff' below has to stay near zero if the wiring, the DAC and
 *  the ADC all work. A constant offset is the calibration / VREF error, a
 *  growing or random error is noise or a bad sampling time.
 *
 *  Note the ADC clock: ADC_CLOCK_SYNC_PCLK_DIV4 selects HCLK/4 (CKMODE = 3).
 *  With HCLK = 355 MHz that is 88.7 MHz, above the 50 MHz the H743 ADC is
 *  specified for, so treat the absolute accuracy with suspicion and the
 *  linearity as the real pass/fail criterion. Move the ADC to an async
 *  kernel clock (PLL2P / PLL3R) if accurate readings are required.
 * ========================================================================= */
/* One polling conversion, started on the next TIM15 trigger. Returns
 * 0xFFFFFFFF on any HAL error so the caller prints an obvious out-of-range
 * value instead of a plausible looking number. */
static uint32_t OC_AdcOnce(void)
{
  uint32_t v = 0xFFFFFFFFUL;

  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc1, 20U) == HAL_OK)
    {
      v = HAL_ADC_GetValue(&hadc1);
    }
    (void)HAL_ADC_Stop(&hadc1);
  }
  return v;
}

static void OC_DacAdcLoopback(void)
{
  static const uint16_t codes[] =
  {
    0U, 256U, 512U, 1024U, 2048U, 3072U, 3840U, 4095U
  };
  uint32_t i;
  uint32_t raw_now;
  uint32_t raw_set;
  uint32_t expect;
  uint32_t vadc_mv;
  uint32_t adc_hz;
  int32_t  diff;

  adc_hz = HAL_RCC_GetHCLKFreq() / 4U;      /* ADC_CLOCK_SYNC_PCLK_DIV4 */

  OC_UartPrintf("\r\n=== DAC1(PA4) -> ADC1(PA5) loopback ===\r\n");
  OC_UartPrintf(" VDDA 3300 mV | DAC 12 bit, output buffer ON | ADC 16 bit\r\n");
  OC_UartPrintf(" Buffer ON limits the swing: code 0 -> ~0.2 V, 4095 -> ~3.1 V,\r\n");
  OC_UartPrintf(" so the two end points are expected to be off, that is normal.\r\n");
  OC_UartPrintf(" ADC clock    : %u.%u MHz (HCLK/4)%s\r\n",
                (unsigned)(adc_hz / 1000000U),
                (unsigned)((adc_hz / 100000U) % 10U),
                (adc_hz > 50000000U) ? "   <-- above the 50 MHz ADC limit" : "");

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
  {
    OC_UartPrintf(" ADC calibration FAILED\r\n");
  }

  if (HAL_TIM_Base_Start(&htim15) != HAL_OK)
  {
    OC_UartPrintf(" TIM15 start FAILED\r\n");
    return;
  }

  /* The channel output stays disabled - pin high-Z - until the channel is
   * started; HAL_DAC_SetValue only writes the holding register. This is what
   * made the first run read floating noise on PA4. */
  if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK)
  {
    OC_UartPrintf(" DAC start FAILED\r\n");
    (void)HAL_TIM_Base_Stop(&htim15);
    return;
  }

  OC_UartPrintf(" code   raw(t0)  raw(%u ms)  expect  diff  Vadc(mV)\r\n",
                (unsigned)OC_DAC_SETTLE_MS);

  for (i = 0U; i < (sizeof(codes) / sizeof(codes[0])); i++)
  {
    uint16_t code = codes[i];

    (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, code);
    raw_now = OC_AdcOnce();          /* the moment the code is written   */
    HAL_Delay(OC_DAC_SETTLE_MS);
    raw_set = OC_AdcOnce();          /* everything settled               */

    if ((raw_now > 65535U) || (raw_set > 65535U))
    {
      OC_UartPrintf(" %4u  ADC read error (t0 0x%08X, settled 0x%08X)\r\n",
                    (unsigned)code, (unsigned)raw_now, (unsigned)raw_set);
      continue;
    }

    expect  = (uint32_t)code * 16U;
    diff    = (int32_t)raw_set - (int32_t)expect;
    vadc_mv = (raw_set * 3300U) / 65535U;

    OC_UartPrintf(" %4u  %8u  %9u  %6u  %5d  %6u\r\n",
                  (unsigned)code, (unsigned)raw_now, (unsigned)raw_set,
                  (unsigned)expect, (int)diff, (unsigned)vadc_mv);
  }

  (void)HAL_DAC_Stop(&hdac1, DAC_CHANNEL_1);
  (void)HAL_TIM_Base_Stop(&htim15);
  OC_UartPrintf("===========================\r\n");
}

/* ===========================================================================
 *  10 kHz triangle on PA4 (DAC + circular DMA), sampled by ADC1 into 2048
 *  points (DMA one shot) once per loop iteration.
 *
 *  TIM15 TRGO drives the DAC. The reload is recomputed at run time so the
 *  trigger is exactly OC_TRIG_HZ whatever the PLL is set to; 100 triangle
 *  points per period therefore give exactly 10 kHz.
 *
 *  OC_TriangleStart()      runs once: builds the pattern, sets the reload,
 *                          starts TIM15 and the DAC DMA. It keeps running.
 *  OC_AdcCapturePrint()    runs every loop: one capture, then exactly 2048
 *                          "index,value" lines and nothing else, so the host
 *                          tool sees back-to-back blocks.
 *
 *  Three things have to be right, each of which fails silently otherwise:
 *
 *  1. ADC regular conversions must be routed to DMA. In DR mode the ADC
 *     generates no DMA request at all and HAL_ADC_Start_DMA() does not warn,
 *     so the capture just never completes. Checked, not patched.
 *  2. The D-cache is enabled: the DAC pattern must be cleaned before the DMA
 *     reads it, and the ADC buffer must be invalidated after the DMA wrote it,
 *     or the CPU reads stale lines.
 *  3. Both buffers are 32-byte aligned so the cache maintenance cannot touch
 *     neighbouring data.
 * ========================================================================= */
static void OC_TriangleStart(void)
{
  uint32_t i;
  uint32_t half;
  uint32_t pclk2;
  uint32_t timclk;
  uint32_t arr;

  /* ---- 1. triangle pattern: 0..4095 then 4095..0 ---------------------- */
  half = OC_DAC_POINTS / 2U;
  for (i = 0U; i < half; i++)
  {
    uint16_t v = (uint16_t)((i * 4095U) / (half - 1U));
    s_dac_buf[i]        = v;
    s_dac_buf[half + i] = (uint16_t)(4095U - v);
  }

  /* ---- 2. TIM15 reload -------------------------------------------------
   * By default the reload is left exactly as CubeMX programmed it, so Period
   * in the .ioc stays authoritative. Set OC_TRIG_OVERRIDE_HZ to something else
   * only when the trigger has to be forced from code. */
  pclk2  = HAL_RCC_GetPCLK2Freq();
  timclk = (pclk2 == HAL_RCC_GetHCLKFreq()) ? pclk2 : (pclk2 * 2U);

  if (OC_TRIG_OVERRIDE_HZ != 0U)
  {
    arr = (timclk + (OC_TRIG_OVERRIDE_HZ / 2U)) / OC_TRIG_OVERRIDE_HZ;
    if (arr < 2U)
    {
      arr = 2U;
    }
    __HAL_TIM_SET_AUTORELOAD(&htim15, arr - 1U);
  }

  /* whatever ended up in ARR is the truth, including the PR value */
  s_trig_hz = timclk / ((uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim15) + 1U);
  if (s_trig_hz == 0U)
  {
    s_trig_hz = 1U;
  }

  OC_UartPrintf(" DAC triangle : %u pts @ %u Hz trigger = %u Hz on PA4\r\n",
                (unsigned)OC_DAC_POINTS, (unsigned)s_trig_hz,
                (unsigned)(s_trig_hz / OC_DAC_POINTS));
  OC_UartPrintf(" ADC capture  : %u pts per block, DMA one shot\r\n",
                (unsigned)OC_ADC_POINTS);

  /* Regular conversions must be routed to DMA. In DR mode the ADC generates
   * no DMA request at all and a capture would silently never complete, so
   * check what CubeMX generated instead of patching it behind its back. */
  if (hadc1.Init.ConversionDataManagement == ADC_CONVERSIONDATA_DR)
  {
    OC_UartPrintf(" WARNING: ADC ConversionDataManagement = DR, capture will not run\r\n");
  }
  if (hadc1.DMA_Handle == NULL)
  {
    OC_UartPrintf(" WARNING: ADC DMA handle not linked\r\n");
  }

  if (HAL_TIM_Base_Start(&htim15) != HAL_OK)
  {
    OC_UartPrintf(" TIM15 start FAILED\r\n");
    return;
  }

  /* CubeMX trap: with ContinuousConvMode enabled the external trigger only
   * starts the FIRST conversion - the ADC then free-runs at its own clock and
   * the TIM15 rate has no effect at all, which silently destroys the frequency
   * axis of everything downstream. Clear CONT here so each trigger converts
   * exactly once, and say so loudly if CubeMX still has it enabled.
   * CFGR is only writable while the ADC is disabled, which is the state
   * HAL_ADC_Init leaves it in, so this is safe at this point. */
  if ((hadc1.Instance->CFGR & ADC_CFGR_CONT) != 0U)
  {
    CLEAR_BIT(hadc1.Instance->CFGR, ADC_CFGR_CONT);
    hadc1.Init.ContinuousConvMode = DISABLE;
    OC_UartPrintf(" WARNING: ADC ContinuousConvMode was ENABLED, i.e. the ADC\r\n"
                  "          was free-running and ignoring TIM15. CONT cleared;\r\n"
                  "          set it to Disabled in CubeMX to keep it that way.\r\n");
  }

  SCB_CleanDCache_by_Addr((uint32_t *)s_dac_buf, (int32_t)(OC_DAC_POINTS * 2U));
  if (HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (uint32_t *)s_dac_buf,
                        OC_DAC_POINTS, DAC_ALIGN_12B_R) != HAL_OK)
  {
    OC_UartPrintf(" DAC DMA start FAILED\r\n");
    (void)HAL_TIM_Base_Stop(&htim15);
    return;
  }
  HAL_Delay(2U);                       /* let a couple of periods go by   */
}

/* One capture, then exactly OC_ADC_POINTS "index,value" lines and nothing
 * else, so the host tool sees back-to-back clean blocks. Any failure stays
 * silent on purpose: printing a diagnostic mid-stream would corrupt it. */
/* ===========================================================================
 *  Instruction-fetch stress.
 *
 *  OC_FetchStress() runs OC_FS_FUNCS generated functions laid out over several
 *  times the 16 KB I-cache, so after the first pass nearly every instruction
 *  byte has to be fetched from flash again. The arithmetic is plain uint32 with
 *  no undefined behaviour, so the generator predicts the exact checksum.
 *
 *  That makes this the only test here that can see a too-low FLASH_ACR.LATENCY.
 *  OC_StressTest's loop body is 28 bytes and lives entirely in the cache, so it
 *  reports the same number whatever the latency is. If LATENCY is below what
 *  HCLK requires, the fetched instruction is not yet stable, the result
 *  diverges, and the checksum moves - without any fault being raised.
 *
 *  A mismatch means the flash latency is too low, NOT that the CPU is broken.
 * ========================================================================= */
static void OC_FetchStressTest(void)
{
  uint32_t cyc0;
  uint32_t cyc;
  uint32_t chk;
  uint32_t per_pass;

  cyc0 = DWT->CYCCNT;
  chk  = OC_FetchStress(OC_FS_PASSES);
  cyc  = DWT->CYCCNT - cyc0;

  per_pass = cyc / (uint32_t)OC_FS_PASSES;

  OC_UartPrintf(" FETCH-TEST    : chk 0x%08X %s\r\n",
                (unsigned)chk,
                (chk == (uint32_t)OC_FS_EXPECT)
                  ? "OK" : "MISMATCH -> FLASH latency too low");
  OC_UartPrintf("                 %u funcs x %u passes | %u cyc | %u cyc/pass\r\n",
                (unsigned)OC_FS_FUNCS, (unsigned)OC_FS_PASSES,
                (unsigned)cyc, (unsigned)per_pass);
}

/* ===========================================================================
 *  Is SysTick really ticking at 1 ms after the overclock?
 *
 *  HAL_Init() loads SysTick from SystemCoreClock, which at that moment is the
 *  64 MHz HSI. Every HAL_RCC_ClockConfig() call re-runs HAL_InitTick() after
 *  recomputing SystemCoreClock from the RCC registers, and OC_ClockApply()
 *  ends with exactly such a call, so the reload should end up at 700000-1.
 *
 *  Measure instead of trusting: DWT counts real CPU cycles, so cycles per tick
 *  must equal SystemCoreClock / 1000. If SysTick had been left loaded for a
 *  lower frequency, the ratio would come out short by exactly that factor and
 *  every HAL_Delay() would run fast.
 * ========================================================================= */
static void OC_SysTickCheck(void)
{
  uint32_t tick0;
  uint32_t tick1;
  uint32_t cyc0;
  uint32_t cyc1;
  uint32_t ticks;
  uint32_t cyc;
  uint32_t cyc_per_tick;
  uint32_t assumed_mhz;
  uint32_t core_mhz;

  tick0 = HAL_GetTick();
  cyc0  = DWT->CYCCNT;
  HAL_Delay(100U);
  cyc1  = DWT->CYCCNT;
  tick1 = HAL_GetTick();

  ticks = tick1 - tick0;
  cyc   = cyc1 - cyc0;
  if (ticks == 0U)
  {
    ticks = 1U;
  }

  cyc_per_tick = cyc / ticks;
  assumed_mhz  = cyc_per_tick / 1000U;          /* what SysTick believes */
  core_mhz     = SystemCoreClock / 1000000U;    /* what the RCC really does */

  OC_UartPrintf(" SysTick      : HAL_Delay(100) = %u ticks, %u cycles\r\n",
                (unsigned)ticks, (unsigned)cyc);
  OC_UartPrintf("                %u cyc/tick -> SysTick assumes %u MHz, "
                "SystemCoreClock %u MHz  %s\r\n",
                (unsigned)cyc_per_tick, (unsigned)assumed_mhz,
                (unsigned)core_mhz,
                ((assumed_mhz + 2U >= core_mhz) &&
                 (assumed_mhz <= core_mhz + 2U)) ? "OK" : "MISMATCH");
}

/* One-time CMSIS-DSP setup. arm_rfft_fast_init_f32() only fills the instance
 * struct (twiddle tables live in the library), so this costs RAM only. */
static void OC_FftInit(void)
{
  s_fft_cyc_min = 0xFFFFFFFFU;
  s_fft_cyc_max = 0U;
  s_blk_count   = 0U;
  s_adc_fs_hz   = OC_AdcSampleRate();        /* seed, replaced by measurement */

  OC_UartPrintf(" ADC clock tree suggests %u Hz (trigger is %u Hz);\r\n"
                " the real rate is measured per capture and shown as fs\r\n",
                (unsigned)s_adc_fs_hz, (unsigned)s_trig_hz);

  if (arm_rfft_fast_init_f32(&s_fft_inst, (uint16_t)OC_FFT_N) != ARM_MATH_SUCCESS)
  {
    OC_UartPrintf(" FFT init FAILED for %u points\r\n", (unsigned)OC_FFT_N);
  }
}

/* ===========================================================================
 *  What does the ADC really sample at?
 *
 *  TIM15 asks for OC_TRIG_HZ, but one 16-bit conversion needs OC_ADC_CONV_CLKS
 *  ADC clocks and a trigger that arrives while the ADC is still converting is
 *  silently dropped. So the real rate is the lower of the trigger rate and the
 *  conversion rate - and the ADC clock depends on the CubeMX clock tree, which
 *  is decoded here from ADC_CCR (CKMODE + PRESC) instead of being hard coded.
 *
 *  This matters: with the ADC kernel clock at PLL2P/64 = 1.5625 MHz a 16-bit
 *  conversion takes 16 us, so the real rate is 62.5 kSPS and not 1 MSPS. The
 *  frequency axis of the FFT - and therefore f0 - would be off by 16x if the
 *  trigger rate were assumed.
 * ========================================================================= */
static uint32_t OC_AdcSampleRate(void)
{
  static const uint32_t presc_div[12] =
  {
    1U, 2U, 4U, 6U, 8U, 10U, 12U, 16U, 32U, 64U, 128U, 256U
  };
  uint32_t ccr    = ADC12_COMMON->CCR;
  uint32_t ckmode = (ccr & ADC_CCR_CKMODE_Msk) >> ADC_CCR_CKMODE_Pos;
  uint32_t presc  = (ccr & ADC_CCR_PRESC_Msk)  >> ADC_CCR_PRESC_Pos;
  uint32_t f_adc;
  uint32_t f_conv;

  if (ckmode != 0U)
  {
    /* synchronous: CKMODE 1/2/3 selects HCLK divider 1/2/4 */
    f_adc = HAL_RCC_GetHCLKFreq() / ((ckmode == 1U) ? 1U :
                                     (ckmode == 2U) ? 2U : 4U);
  }
  else
  {
    uint32_t ker = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC);
    f_adc = (presc < 12U) ? (ker / presc_div[presc]) : 0U;
  }

  if (f_adc == 0U)
  {
    return s_trig_hz;
  }

  f_conv = f_adc / OC_ADC_CONV_CLKS;
  if (f_conv == 0U)
  {
    f_conv = 1U;
  }

  return (f_conv < s_trig_hz) ? f_conv : s_trig_hz;
}

/* One polling conversion on ADC3, which is the only ADC wired to the internal
 * temperature sensor. Returns 0xFFFFFFFF on any HAL error. */
static uint32_t OC_ReadTempRaw(void)
{
  uint32_t raw = 0xFFFFFFFFUL;

  if (HAL_ADC_Start(&hadc3) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc3, 20U) == HAL_OK)
    {
      raw = HAL_ADC_GetValue(&hadc3);
    }
    (void)HAL_ADC_Stop(&hadc3);
  }
  return raw;
}

/* Linear interpolation between the two factory calibration points.
 * Returns temperature in 0.1 C. */
static int32_t OC_RawToTemp_x10(uint32_t raw)
{
  int32_t cal1;
  int32_t cal2;
  int32_t span;

  cal1 = (int32_t)OC_TS_CAL1;
  cal2 = (int32_t)OC_TS_CAL2;
  span = cal2 - cal1;
  if (span == 0)
  {
    return 0;
  }

  return ((int32_t)OC_TS_CAL1_C * 10) +
         (((int32_t)raw - cal1) * (int32_t)((OC_TS_CAL2_C - OC_TS_CAL1_C) * 10)) /
         span;
}

/* Fundamental from the magnitude spectrum: skip the first OC_F0_SKIP_BINS
 * (DC plus its leakage), take the largest remaining bin and refine it with a
 * three-point parabolic fit so the answer is not stuck on the bin grid.
 * Returns frequency in 0.1 Hz, or 0 when nothing stands out. */
static uint32_t OC_FindF0_x10(uint32_t fs_hz)
{
  uint32_t k;
  uint32_t kmin;
  uint32_t kmax;
  float32_t a;
  float32_t b;
  float32_t c;
  float32_t den;
  float32_t off;
  float32_t f;

  kmin = OC_F0_SKIP_BINS;                        /* first usable bin */
  if (kmin < 1U)
  {
    kmin = 1U;
  }
  if (kmin > ((OC_FFT_N / 2U) - 2U))
  {
    return 0U;
  }

  kmax = kmin;
  for (k = kmin; k < (OC_FFT_N / 2U); k++)
  {
    if (s_fft_mag[k] > s_fft_mag[kmax])
    {
      kmax = k;
    }
  }

  if (s_fft_mag[kmax] < OC_F0_MIN_MAG)
  {
    return 0U;                                   /* no signal above the floor */
  }

  a   = s_fft_mag[kmax - 1U];
  b   = s_fft_mag[kmax];
  c   = s_fft_mag[kmax + 1U];
  den = a - (2.0f * b) + c;
  off = 0.0f;
  if (den < 0.0f)                                /* true peak => den < 0 */
  {
    off = (0.5f * (a - c)) / den;
    if (off > 0.5f)
    {
      off = 0.5f;
    }
    if (off < -0.5f)
    {
      off = -0.5f;
    }
  }

  f = ((float32_t)kmax + off) * ((float32_t)fs_hz / (float32_t)OC_FFT_N);
  return (uint32_t)((f * 10.0f) + 0.5f);
}

/* One capture, one 2048-point real FFT, then exactly OC_FFT_N lines of
 * "index,adc,fft" and nothing else, so the host tool sees back-to-back clean
 * blocks. Any failure stays silent on purpose: a diagnostic printed mid-stream
 * would corrupt it.
 *
 * arm_rfft_fast_f32 packs the spectrum as [0]=DC real, [1]=Nyquist real and
 * then interleaved (re,im) for bins 1..N/2-1. Only 1024 bins are unique for a
 * real input, so bins 1..1023 are mirrored into 1025..2047 to fill all 2048
 * columns. Magnitudes are divided by N/2 so a full-scale component reads back
 * in ADC counts.
 *
 * PE2 goes high for the duration of the FFT call and low again right after it,
 * so the width of that pulse is the number DWT->CYCCNT reports. */
static void OC_AdcCapturePrint(void)
{
  uint32_t i;
  uint32_t t0;
  uint32_t done = 0U;
  uint32_t cyc0;
  uint32_t fft_cyc;
  uint32_t cap_cyc;
  float32_t scale;

  SCB_CleanInvalidateDCache_by_Addr((uint32_t *)s_adc_buf,
                                    (int32_t)(OC_ADC_POINTS * 2U));
  cyc0 = DWT->CYCCNT;
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, OC_ADC_POINTS) != HAL_OK)
  {
    return;
  }

  t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < 50U)
  {
    if (__HAL_DMA_GET_COUNTER(hadc1.DMA_Handle) == 0U)
    {
      done = 1U;
      break;
    }
  }
  (void)HAL_ADC_Stop_DMA(&hadc1);
  cap_cyc = DWT->CYCCNT - cyc0;
  SCB_InvalidateDCache_by_Addr((uint32_t *)s_adc_buf,
                               (int32_t)(OC_ADC_POINTS * 2U));

  if (done == 0U)
  {
    /* Say why: a silent return here looks exactly like a CPU hang from the
     * outside, and the LED keeps blinking in both cases. */
    OC_UartPrintf("#warn ADC capture timeout, DMA NDTR still %u\r\n",
                  (unsigned)__HAL_DMA_GET_COUNTER(hadc1.DMA_Handle));
    return;
  }

  /* The capture duration is measured rather than derived from the ADC clock
   * tree: it is the only way to know how many triggers actually turned into
   * conversions. DMA start/stop overhead is a few us against 2..4 ms, so the
   * rate comes out within a fraction of a percent. */
  if (cap_cyc != 0U)
  {
    s_adc_fs_hz = (uint32_t)(((uint64_t)OC_ADC_POINTS *
                              (uint64_t)SystemCoreClock) / (uint64_t)cap_cyc);
  }
	OC_UartPrintf("adc done\n");

  /* ---- FFT, timed with the DWT cycle counter -------------------------- */
  for (i = 0U; i < OC_FFT_N; i++)
  {
    s_fft_in[i] = (float32_t)s_adc_buf[i];
  }

  cyc0 = DWT->CYCCNT;
  OC_MARK_HIGH();                          /* PE2 rising  -> scope trigger */
  arm_rfft_fast_f32(&s_fft_inst, s_fft_in, s_fft_out, 0U);
  OC_MARK_LOW();                           /* PE2 falling -> pulse width   */
  fft_cyc = DWT->CYCCNT - cyc0;

  if (fft_cyc < s_fft_cyc_min)
  {
    s_fft_cyc_min = fft_cyc;
  }
  if (fft_cyc > s_fft_cyc_max)
  {
    s_fft_cyc_max = fft_cyc;
  }

  /* ---- magnitudes, normalised and mirrored into 2048 columns ---------- */
  s_fft_mag[0] = fabsf(s_fft_out[0]);
  arm_cmplx_mag_f32(&s_fft_out[2], &s_fft_mag[1], OC_FFT_N / 2U - 1U);
  s_fft_mag[OC_FFT_N / 2U] = fabsf(s_fft_out[1]);
  for (i = 1U; i < (OC_FFT_N / 2U); i++)
  {
    s_fft_mag[OC_FFT_N - i] = s_fft_mag[i];
  }

  scale = 1.0f / (float32_t)(OC_FFT_N / 2U);
  for (i = 0U; i < OC_FFT_N; i++)
  {
    s_fft_mag[i] *= scale;
  }

  /* ---- one clean block ------------------------------------------------ */
  for (i = 0U; i < OC_FFT_N; i++)
  {
    OC_UartPrintf("%u,%u,%u\r\n", (unsigned)i,
                  (unsigned)s_adc_buf[i],
                  (unsigned)(s_fft_mag[i] + 0.5f));
  }

  s_blk_count++;
  if ((OC_FFT_REPORT_EVERY != 0U) &&
      ((s_blk_count == 1U) || ((s_blk_count % OC_FFT_REPORT_EVERY) == 0U)))
  {
    uint32_t traw = OC_ReadTempRaw();
    int32_t  t10  = (traw > 65535U) ? 0 : OC_RawToTemp_x10(traw);
    uint32_t f0   = OC_FindF0_x10(s_adc_fs_hz);
    uint32_t tf   = (uint32_t)((t10 < 0) ? -t10 : t10) % 10U;

    OC_UartPrintf("#fft %u pt blk %u: %u cyc = %u us | min %u max %u"
                  " | T %d.%u C | f0 %u.%u Hz | fs %u Hz\r\n",
                  (unsigned)OC_FFT_N, (unsigned)s_blk_count,
                  (unsigned)fft_cyc,
                  (unsigned)(fft_cyc / (SystemCoreClock / 1000000U)),
                  (unsigned)s_fft_cyc_min, (unsigned)s_fft_cyc_max,
                  (int)(t10 / 10), (unsigned)tf,
                  (unsigned)(f0 / 10U), (unsigned)(f0 % 10U),
                  (unsigned)s_adc_fs_hz);
  }
}

/* ===========================================================================
 *  What killed us? Dump the fault status registers before freezing.
 *
 *  This exists because the failures that matter happen minutes into a soak,
 *  with nobody attached to a debugger. CFSR bit meanings follow ARMv7-M:
 *    MMFSR[7:0]  IACCVIOL DACCVIOL MUNSTKERR MSTKERR MLSPERR MMARVALID
 *    BFSR[15:8]  IBUSERR PRECISERR IMPRECISERR UNSTKERR STKERR LSPERR BFARVALID
 *    UFSR[31:16] UNDEFINSTR INVSTATE INVPC NOCP UNALIGNED DIVBYZERO
 *
 *  For an overclock the interesting ones are IMPRECISERR (a bus transfer that
 *  never completed - typical marginal AXI), PRECISERR (bad address), and
 *  UNDEFINSTR / INVSTATE / NOCP (the core decoded garbage - typical marginal
 *  core timing).
 * ========================================================================= */
void OC_FaultReport(void)
{
  uint32_t cfsr  = SCB->CFSR;
  uint32_t hfsr  = SCB->HFSR;
  uint32_t mmfar = SCB->MMFAR;
  uint32_t bfar  = SCB->BFAR;

  OC_UartPrintf("\r\n*** HARDFAULT ***\r\n");
  OC_UartPrintf(" CFSR 0x%08X | HFSR 0x%08X | MMFAR 0x%08X | BFAR 0x%08X\r\n",
                (unsigned)cfsr, (unsigned)hfsr,
                (unsigned)mmfar, (unsigned)bfar);

  if ((cfsr & 0x00000001UL) != 0U) { OC_UartPrintf("  IACCVIOL   : instruction fetch from an XN region\r\n"); }
  if ((cfsr & 0x00000002UL) != 0U) { OC_UartPrintf("  DACCVIOL   : data access denied by MPU\r\n"); }
  if ((cfsr & 0x00000008UL) != 0U) { OC_UartPrintf("  MUNSTKERR  : unstacking failed\r\n"); }
  if ((cfsr & 0x00000010UL) != 0U) { OC_UartPrintf("  MSTKERR    : stacking failed (check MSP/PSP limits)\r\n"); }
  if ((cfsr & 0x00000080UL) != 0U) { OC_UartPrintf("  MMARVALID  : MMFAR holds the faulting address\r\n"); }

  if ((cfsr & 0x00000100UL) != 0U) { OC_UartPrintf("  IBUSERR    : instruction bus error\r\n"); }
  if ((cfsr & 0x00000200UL) != 0U) { OC_UartPrintf("  PRECISERR  : precise data bus error at BFAR\r\n"); }
  if ((cfsr & 0x00000400UL) != 0U) { OC_UartPrintf("  IMPRECISERR: imprecise bus error (write buffer / marginal AXI)\r\n"); }
  if ((cfsr & 0x00000800UL) != 0U) { OC_UartPrintf("  UNSTKERR   : unstacking failed on exception return\r\n"); }
  if ((cfsr & 0x00001000UL) != 0U) { OC_UartPrintf("  STKERR     : stacking failed on exception entry\r\n"); }
  if ((cfsr & 0x00008000UL) != 0U) { OC_UartPrintf("  BFARVALID  : BFAR holds the faulting address\r\n"); }

  if ((cfsr & 0x00010000UL) != 0U) { OC_UartPrintf("  UNDEFINSTR : undefined instruction\r\n"); }
  if ((cfsr & 0x00020000UL) != 0U) { OC_UartPrintf("  INVSTATE   : invalid EPSR.T / ARM state\r\n"); }
  if ((cfsr & 0x00040000UL) != 0U) { OC_UartPrintf("  INVPC      : invalid EXC_RETURN\r\n"); }
  if ((cfsr & 0x00080000UL) != 0U) { OC_UartPrintf("  NOCP       : coprocessor access (FPU disabled?)\r\n"); }
  if ((cfsr & 0x01000000UL) != 0U) { OC_UartPrintf("  UNALIGNED  : unaligned access trapped\r\n"); }
  if ((cfsr & 0x02000000UL) != 0U) { OC_UartPrintf("  DIVBYZERO  : divide by zero trapped\r\n"); }

  if ((hfsr & 0x40000000UL) != 0U) { OC_UartPrintf("  HFSR FORCED: escalated from a configurable fault\r\n"); }
  if ((hfsr & 0x00000002UL) != 0U) { OC_UartPrintf("  HFSR VECTTBL: failed to read the vector table\r\n"); }

  OC_UartPrintf(" (frozen in HardFault_Handler)\r\n");
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* Apply the overclock here: after CubeMX's stock 480 MHz SystemClock_Config()
   * and before the peripherals are initialised. CubeMX preserves this section,
   * so the overclock survives any number of code regenerations.             */
  OC_ClockApply();

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_DAC1_Init();
  MX_TIM15_Init();
  MX_ADC3_Init();
  /* USER CODE BEGIN 2 */

  /* --- overclock bring-up / verification -------------------------------- */
	HAL_Delay(1);
  OC_TestInit();                /* DWT cycle counter + benchmark seed       */
  OC_ReportClock();             /* clock tree read back from the RCC regs   */
  OC_SysTickCheck();            /* is the 1 ms time base still 1 ms?        */

  {
    uint32_t st = OC_SelfTest();
    if (st == 0U)
    {
      OC_UartPrintf(" SELF-TEST     : PASS\r\n");
    }
    else
    {
      OC_UartPrintf(" SELF-TEST     : FAIL (check %u) - CPU unreliable\r\n",
                    (unsigned int)st);
    }
  }

  /* --- does the flash reliably deliver instructions at this HCLK? ------- */
  OC_FetchStressTest();
  /* --- one-shot performance snapshot (was per-loop, now boot only) ------ */
  OC_StressTest();
	HAL_Delay(1);
	OC_MemTest();

  /* --- read bandwidth vs buffer size: bus limit or core limit? ---------- */
  OC_MemReadSweep();
  /* --- DAC / ADC bring-up: one conversion per code, no DMA -------------- */
  //OC_DacAdcLoopback();

  /* --- 10 kHz triangle on PA4: start once, keep running ----------------- */
  OC_TriangleStart();

  /* --- CMSIS-DSP FFT instance ------------------------------------------ */
  OC_FftInit();
	HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		/* The LED heartbeat lives in SysTick_Handler now - toggling it here
		 * would blink at ~100 Hz and be useless as a liveness indicator.    */
		OC_AdcCapturePrint();                        /* one report per block  */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 16;
  PeriphClkInitStruct.PLL2.PLL2N = 128;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_0;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{

  /* Disables the MPU */
  HAL_MPU_Disable();

  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* A HAL call rejected a parameter or timed out. Freezing silently here is
   * indistinguishable from a CPU hang, so say it out loud first. */
  OC_UartPrintf("\r\n*** Error_Handler *** a HAL call failed and froze here\r\n");
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
