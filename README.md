# STM32H743 超频实验：480 → 700 MHz

把一个 CubeMX 默认的 STM32H743VIT6 工程从 480 MHz 推到 **700 MHz**，并用真实 DSP 负载量化收益 ——
不是"能跑就算成功"，而是每一项都带测量、边界和负对照。

| 项目 | 原厂 | 本实验 | 变化 |
|---|---|---|---|
| SYSCLK（CPU）| 480 MHz | **700 MHz** | **+45.8%** |
| HCLK（AXI 总线）| 240 MHz | **350 MHz** | +45.8%（**超规格**）|
| ADC 时钟 | 30 MHz | 50 MHz | PLL2P ÷ 2 |
| FLASH 等待周期 | 4 WS | 4 WS | 实测，余量 25~67% |
| Cache | 全关 | **I-Cache + D-Cache + MPU** | |
| 内存吞吐（64 KB）| — | **983 MB/s**（volatile 逐字 RMW）<br>**1,240 MB/s**（无缓存顺序读）| 无 cache 时 RMW 只有 422 MB/s |
| 2048 点实数 FFT | ~216 µs | **147~149 µs** | **1.46×** |
| 连续运行验证 | — | **> 1 小时** | ADC + FFT + 串口持续负载 |

> 完整的推导、踩坑和实测数据在 **[docs/STM32H743超频实验记录.md](docs/STM32H743超频实验记录.md)**（15 章）。

---

## 三个核心结论

**① 有两个墙，不是一个**

同样 750 MHz 的 CPU 频率：

| HPRE | AXI | 结果 |
|---|---|---|
| `/2` | 375 MHz | **死**在 `SystemClock_Config` 里 |
| `/4` | 187.5 MHz | **稳定** |

→ 750/2 的死不是内核撑不住，是 **AXI 总线**撑不住。这把"CPU 频率"和"总线频率"两个变量彻底分离了。

**内核墙 ≈ 750 MHz**（VOS0 1.35 V）· **AXI 墙 ≈ 375 MHz**（规格 240 MHz）

**② Cache 比频率值钱得多**

```
740 MHz 无 cache : 带宽 422 MB/s   (volatile RMW)
700 MHz 双 cache : 带宽 983 MB/s   (-4% 主频，+133% 带宽)
```

D-Cache 的 2.3 倍**不是来自缓存命中，而是来自突发传输** —— 测试缓冲区 64 KB、D-Cache 只有 16 KB、零复用，收益全部来自 cache line 用 4~8 拍突发代替单拍逐字。

> ⚠️ **983 MB/s 不是"AXI 总线带宽"**，这是 **volatile 逐字 读-改-写** 的吞吐 —— 每个字一条依赖事务、完整暴露访存延迟，属于最坏情况。
>
> 工程里分别测三种情况（8/16/32/64 KB 四档 × 缓存开/关）：
>
> | 访问模式 | 实测 |
> |---|---|
> | volatile 逐字 RMW | 983 MB/s |
> | **无缓存顺序读（最稳定）** | **1,240 MB/s = 3.55 字节/AXI 时钟** |
> | 缓存命中 | 1,400 ~ 3,100 MB/s（严重依赖命中率，不宜作基准）|
>
> 无缓存顺序读在 240 MHz 和 350 MHz 的 HCLK 下都是 **3.55 字节/AXI 时钟**，效率 44%，与超频无关。
>
> RM0433 §2.4 明确写 AXI SRAM "can be addressed at maximum system clock frequency **without wait state**" —— 所以 **44% 是吞吐效率问题，不是等待周期问题**。具体成因没有查清（指令数、脏行回写、循环形状、超频都已被排除），因此只能说"我们测到 ≥1,240 MB/s"，**不能说 AXI SRAM 只有 1,240 MB/s** —— 测量仪器的量程本身就在这个量级。

**③ `FLASH_LATENCY` 是可以测出来的**

`OC_StressTest` 的循环体只有 28 字节、全在 I-Cache 里，**根本测不出 flash 时序**。为此生成了一个 48.5 KB 的取指压力测试（3 倍于 I-Cache）：

| `FLASH_WS` | 允许访问时间 | 结果 |
|---|---|---|
| 2 | 8.6 ns | **HardFault** |
| 3 | 11.4 ns | 校验和 OK |
| 4 | 14.3 ns | 校验和 OK（选用）|
| 7 | 22.9 ns | 校验和 OK |

三点拟合 `T = 23,575 + 1,645 × line延迟`，误差 ≤0.9%。反推出这颗 die 的真实 flash 访问时间在 **8.6 ~ 11.4 ns**，即 ST 规格表在 VOS0 下至少保守了 2 倍。

---

## 仓库内容

```
Core/Src/main.c              超频主体 + 全部测试脚手架（只在 USER CODE 区）
Core/Src/oc_fetch_stress.c   取指压力测试（256 个函数，生成产物）
tools/gen_fetch_stress.py    上面那个文件的生成器，同时算出期望校验和
docs/STM32H743超频实验记录.md  完整实验记录（15 章）
MDK-ARM/                     Keil 工程（AC6 / armclang V6.16）
```

### 为什么超频代码只放在 USER CODE 区

`SystemClock_Config()` **保持 CubeMX 生成的 480 MHz 原版不动**，超频发生在 `OC_ClockApply()`，从 `USER CODE BEGIN SysInit` 调用。

好处：改 `.ioc`、重新生成代码，超频逻辑安然无恙。唯一依赖的 CubeMX 设置是 **HSE = 25 MHz**。

---

## 启动日志应该看到

```
===== STM32H743VIT6 - 700 MHz overclock test =====
 SYSCLK (CPU)  : 700000000 Hz
 HCLK   (AXI)  : 350000000 Hz
 FLASH latency : 4 wait state(s)
 SysTick      : 699297 cyc/tick -> SysTick assumes 699 MHz, SystemCoreClock 700 MHz  OK
 SELF-TEST     : PASS
 FETCH-TEST    : chk 0x7F8A6CDD OK
                 256 funcs x 20 passes | 807349 cyc | 40367 cyc/pass
[  1]   234 blk | ... | chk 0x25C6F7E7 OK
 mem   : 64 KB rw | 93325 cyc | 983 MB/s | sum 0x17FFE000 OK
 DAC triangle : 100 pts @ 1000000 Hz trigger = 10000 Hz on PA4
```

`FETCH-TEST` 校验和不是 `0x7F8A6CDD` = **flash 等待周期给少了**（不是 CPU 坏了）。

---

## 编译

Keil MDK，AC6（armclang V6.16），`-O2 -std=gnu99`，无 MicroLib。

```powershell
# 命令行编译（可选）
UV4.exe -b MDK-ARM\Overclocking_STM32H7.uvprojx -j0 -o build.log
```

或直接打开 `MDK-ARM\Overclocking_STM32H7.uvprojx` 按 F7。

---

## 调频注意

**改 `OC_PLL_N` 之后必须重算 `OC_FLASH_WS`，然后重跑一次 `FETCH-TEST` 验证。**

FLASH 等待周期是按 **HCLK** 算的，不是按 CPU 频率：

| 目标 | `OC_PLL_N` | HCLK（/2）| `FLASH_WS` |
|---|---|---|---|
| 480（原厂）| 96 | 240 | 4 |
| 600 | 120 | 300 | 6 |
| 660 | 132 | 330 | 6 |
| 700 | 140 | 350 | **4（实测）** |
| 740 | 148 | 370 | 8 |

**CubeMX 重新生成会丢两处工程设置**（都是硬失败，编译时报错，不会静默）：

- `MDK-ARM/*.uvprojx` 里的 **CMSIS-DSP 库**（`ARM_MATH_CM7` 宏 + include 路径 + `.lib` 链接）
- `Application/User/Core` 组里的 **`oc_fetch_stress.c`**

补回去即可，或参考 `docs/` 里第 12 章的 CubeMX 配置清单。

---

## 免责声明

所有结论来自 **单颗芯片、74 ℃、HCLK 350 MHz（超规格 46%）**。AXI 超规格那部分**没有任何长期可靠性数据支撑**，交付产品建议退到 660~680 MHz 并熬 8~24 小时。

`FLASH_LATENCY = 4` 有取指压力测试的硬证据支撑，但同样是单颗芯片的结论 —— **换批次或换温度要重跑 `FETCH-TEST`**。

---

## English summary

Overclocked an STM32H743VIT6 from the stock 480 MHz to **700 MHz** (+45.8%) with
I-cache, D-cache and MPU enabled, and measured the payoff with a real DSP
load rather than with "it boots": a 2048-point CMSIS-DSP real FFT drops from
~216 µs to **147 µs (1.46×)**, and the 64 KB memory benchmark goes from
422 MB/s to **983 MB/s**.

Two separate walls were isolated: the core tops out at **750 MHz** at VOS0,
while the AXI bus tops out near **375 MHz** — proven by 750 MHz working with
HPRE `/4` and dying with `/2`. A generated 48.5 KB instruction-fetch stress
test brackets the real flash access time at **8.6–11.4 ns**, so CubeMX's
wait-state table is at least 2× conservative for this die.

Full write-up (Chinese, 15 chapters): **[docs/STM32H743超频实验记录.md](docs/STM32H743超频实验记录.md)**
