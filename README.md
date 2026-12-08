# 四路按键消抖 + 有序事件队列输入模块 `key_input_4ch`

用 Verilog-2001 风格（Icarus `-g2012` / Yosys 均可综合）实现的 4 通道按键输入模块：

- 每路电平**连续稳定 N 拍**才确认，短于 N 拍的抖动被拒绝；
- 确认时输出 **通道号 `evt_ch`、新电平 `evt_level`、确认拍戳 `evt_cycle`**；
- 同一拍确认的事件**按通道号从小到大**交付；
- 输出口为标准 valid/ready 握手，**数据口停住时队首条目保持不变**；
- 队列**最多存 4 条**；本拍确认事件超过剩余容量时，**只保留通道号较小的事件**，
  并通过 `drop_cnt / drop_num / drop_evt` **明确计入丢弃数**；
- 通道确认电平在确认当拍即更新（无论事件是否入队），因此**被丢掉的变化不会在下一拍重报**；
- 仿真覆盖 N=1、少一拍抖动、四路同拍变化、满载同拍出入及恢复后每拍一条；
- Yosys 综合**无锁存器**，并通过了综合后门级仿真。

## 1. 运行验证

依赖：`iverilog`/`vvp`（本环境为 Icarus 11.0）、`yosys`（0.23，用于综合与门级联仿；
门级联仿还需要 `/usr/share/yosys/simcells.v`，Yosys 自带）。不需要 `make`。

```bash
./run.sh            # 等价于 ./sim/run.sh：编译 + N=1/2/3 自检 + 综合锁存检查 + 门级仿真
```

产物：

- 日志：`sim/logs/run_all.log`（总览）、`sim/logs/sim_n{1,2,3}.log`（各 N 完整波形文本/断言）、
  `sim/logs/synth.log`（综合统计与锁存检查）、`sim/logs/sim_gate_n3.log`（门级仿真）；
- 波形：`sim/build/wave_n{1,2,3}.vcd`（仅转储 DUT 层级，可用 GTKWave 打开）；
- 编译产物与综合网表：`sim/build/`。

单独跑某个 N（例如 N=5、加长随机压力）：

```bash
iverilog -g2012 -Wall -o /tmp/tb.vvp \
  rtl/key_input_4ch.v tb/ref_key_model.v tb/tb_key_input.v \
  -s tb_key_input -P tb_key_input.N=5
vvp /tmp/tb.vvp +seed=7 +randcycles=20000 +vcd=$PWD/sim/build/wave_n5.vcd
# 末尾出现 "==== RESULT N=5: PASSED ..." 即通过
```

测试平台内置一个**独立的黄金参考模型** `tb/ref_key_model.v`（环形队列结构，与 DUT 的
移位队列实现不同），每个时钟沿在 negedge 逐周期比对 DUT 与参考的
valid/ch/level/cycle/drop 计数，并在 posedge 记录双方握手交付日志做全量比对；
另有停顿时队首不变的专用检查器。定向场景的期望序列（含确认拍戳）由测试平台按驱动时序
手工计算后逐条比对。

## 2. 接口

```verilog
module key_input_4ch #(
  parameter integer N         = 3,    // 需要连续稳定的采样拍数（>=1）
  parameter integer CYC_W     = 16,  // 确认拍戳位宽
  parameter integer DROP_W    = 16,  // 累计丢弃计数位宽
  parameter [3:0]   RST_LEVEL = 4'h0 // 复位后假定的空闲电平
)(
  input  wire             clk,
  input  wire             rst_n,       // 异步低有效复位
  input  wire [3:0]      key_in,      // 原始电平；key_in[c] 对应通道 c

  output wire             evt_valid,   // 队首事件有效
  output wire [1:0]       evt_ch,      // 通道号 0..3
  output wire             evt_level,   // 确认的新电平
  output wire [CYC_W-1:0]  evt_cycle,  // 确认拍戳
  input  wire             evt_ready,   // 下游就绪；0 = 数据口停住

  output wire [CYC_W-1:0]  cycle_cnt,  // 全局拍计数（与戳记同一时基，便于观测）

  output reg  [DROP_W-1:0] drop_cnt,   // 累计丢弃事件数
  output wire             drop_evt,    // 本拍有丢弃时为高
  output wire [3:0]       drop_num    // 本拍丢弃数 0..4
);
```

握手约定：`evt_valid && evt_ready` 时在该时钟沿交付队首并弹出一条；`evt_ready=0`
期间 `evt_valid/evt_ch/evt_level/evt_cycle` 保持不变。上游可在任意时刻给 `ready`，
本设计对 ready 无额外约束（同步设计，ready 与 clk 同域）。

## 3. 关键语义与实现

### 3.1 N 拍消抖

每通道维护 `confirmed_lvl[c]`（最近一次已确认电平）和 `db_cnt[c]`（候选新电平连续
出现的拍数）：

- 当前采样 `key_in[c] == confirmed_lvl[c]` → 计数器清零（稳定性计时重新开始）；
- 不一致且 `db_cnt[c] == N-1`（即第 N 个连续不同采样）→ 本拍产生确认事件，
  `confirmed_lvl[c] <= key_in[c]`，计数器清零；
- 否则计数器加一。

因此新电平在第 1..N 个采样拍持续出现后，于第 N 拍的时钟沿确认；只持续 N-1 拍就
回弹的抖动不会确认（测试 P3 精确验证）。`N=1` 时第一个不同采样拍即确认（测试
P3N1 / N=1 全套验证）。

> 时序约定（测试平台据此核对戳记）：激励在 negedge 改变，下一个 posedge 首次采样。
> 若在 negedge `N_j`（其后第一个 posedge 为 `E_{j+1}`）驱动新电平，则第 N 个采样沿
> 为 `E_{j+N}`，事件戳记为该沿更新前的 `cycle_cnt` 值，等于驱动 negedge 时读到的
> `cycle_cnt + N - 1`。同一拍确认的多个通道戳记必然相同。

### 3.2 同拍批次排序与 4 项队列

队列用 4 组寄存器 `q_ch/q_lvl/q_cyc[0..3]` + `q_cnt` 实现，`q[0]` 即队首并直接驱动
输出（**队首寄存器就是输出保持寄存器，不额外占用第 5 个存储项**，全模块最多 4 条）。

每个时钟沿的更新顺序（在组合 next-state 中统一计算，寄存器一次赋值）：

1. 若本拍握手 `pop = q_cnt!=0 && evt_ready`，队首弹出，其余项向低位移动；
2. 计算本拍确认批次 `ch_conf[3:0]`（通道 0→3 自然升序）；
3. 剩余容量 `free = 4 - q_cnt + pop`（**同拍弹出腾出的槽位计入容量**，支持满载同拍出入）；
4. `admit = min(本拍确认数, free)`；按通道号 0→3 取前 `admit` 个确认事件追加到队尾，
   其余 `drop_n = 确认数 - admit` 计入 `drop_cnt` 并驱动 `drop_num/drop_evt`。

典型 P5 场景（N=3，实测波形）：队列已满 `[ch0↑@63, ch1↑@63, ch2↑@63, ch3↑@63]`，
在新一批四路 `1→0` 确认的同一拍置 `ready=1`：

```
t=765ns  DEL ch0 lvl=1 stamp=63   DROP this_cycle=3   # 同拍弹出旧 ch0；新批 4 条只剩 1 槽
t=775ns  DEL ch1 lvl=1 stamp=63
t=785ns  DEL ch2 lvl=1 stamp=63
t=795ns  DEL ch3 lvl=1 stamp=63
t=805ns  DEL ch0 lvl=0 stamp=73                        # 仅保留小号 ch0；ch1/2/3 被丢弃
```

随后测试再驱动 ch1 拉高并稳定 N 拍，成功收到 `ch1 lvl=1` 新事件——证明被丢弃的
`ch1→0` 已经更新了该通道的确认电平，丢弃变化没有被重报。P6 另测 `free=2` 时
4 事件批次只保留 ch0/ch1、丢弃 ch2/ch3。

### 3.3 停顿不影响已确认电平

停顿只阻止队列弹出（`pop=0` 时队列 next-state 默认保持，追加只写 `q_cnt` 之后的空槽），
消抖/确认逻辑与 `confirmed_lvl` 更新始终按 `key_in` 正常运行；测试在停顿时连续 5 拍
比对输出三元组不变，并由独立 stall 检查器全程监视。

### 3.4 无锁存器综合

所有组合逻辑块（`always @(*)` 的 next-state / admission）对全部变量和数组元素都有
默认赋值，时序逻辑均在 `posedge clk` 或异步 `negedge rst_n` 下赋值。Yosys 0.23
` synth -top key_input_4ch; check; stat ` 结果：

```
PROC_DLATCH: No latch inferred for signal ...   (全部信号)
Number of cells: 1219
  $_DFF_PN0_   119
  $_DFFE_PN0P_   4      # 合计 123 个触发器，与位宽推算一致：
                        # cyc16 + drop_cnt16 + confirmed_lvl4
                        # + db_cnt 4×CNT_W(N=3→2)=8
                        # + 队列 4×(2+1+16)=76 + q_cnt3 = 123
（无任何 $_DLATCH_* 单元）
```

并且把 Yosys 写出的门级网表与 `/usr/share/yosys/simcells.v` 一起用 Icarus 编译，
跑同一自检 TB（`-DGATE_SIM`，N=3，4000 随机拍）结果 `RESULT N=3: PASSED`。

## 4. 测试覆盖与结果

`tb/tb_key_input.v` 是参数化自检平台（`-P tb_key_input.N=<n>`），`sim/run.sh` 固定
跑 N=1/2/3；另有 N=5/8 手工参数回归与 30000 拍长压力。所有运行均以
`==== RESULT N=<n>: PASSED ====` 结束，日志中无任何 `[FAIL]/[CMP-FAIL]/[STALL-FAIL]`：

| 场景 | 平台阶段 | 覆盖点 | 结果 |
|---|---|---|---|
| 复位空闲 | P1 | 无伪事件、丢弃计数为 0 | N=1/2/3/5/8 全过 |
| 单通道精确 N 拍 | P2 | 上升/下降确认时机与戳记公式逐字段比对 | 全过 |
| 少一拍抖动 | P3 | N≥2：新电平仅持续 N-1 采样即回弹 → 无事件；随后稳定 N 拍确认 | N=2/3/5/8 过 |
| N=1 即时确认 | P3N1 | 首个不同采样拍即确认，戳记=`drive 时 cyc` | N=1 过 |
| 四路同拍变化 | P4 | 四通道同戳、按 ch0→3 交付、每拍一条、零丢弃 | 全 N 过 |
| 停顿保持 | P5 | ready=0 连续 5 拍队首三元组不变；独立检查器全程监视 | 全 N 过 |
| 满载同拍出入 | P5 | 满队列 + 同拍 4 确认 + 1 弹出 → free=1，留 ch0 丢 3；恢复后 5 条按序每拍一条；drop_cnt=3；丢弃事件不重现；基线吸收探针 | 全 N 过 |
| 无弹出溢出 | P6 | 占用 2、free=2 时 4 批次只留最小 2 通道，drop=2，释放后顺序正确 | 全 N 过 |
| 随机压力 | P7 | 2500 拍随机游走 + 单拍毛刺 + 随机长短停顿；逐周期 DUT↔参考比对、交付日志全量比对 | N=1/2/3 全过 |
| 长压力 | 手工 | N=3、seed=999、30000 拍：7739 交付 / 1600 丢弃，零不一致 | PASSED |
| 门级联仿 | run.sh 第 4 步 | Yosys 网表 + simcells，N=3、4000 拍：1021 交付 / 224 丢弃 | PASSED |
| 综合 | run.sh 第 3 步 | 无锁存器，123 FF | 通过 |

标准脚本（seed=20260101+N，randcycles=2500）的确定性计数：

| N | 交付条数 | 累计丢弃 |
|---|---:|---:|
| 1 | 898 | 495 |
| 2 | 747 | 230 |
| 3 | 668 | 145 |

## 5. 文件清单

```
rtl/key_input_4ch.v      # 交付的 RTL 模块（4 通道，参数 N/CYC_W/DROP_W/RST_LEVEL）
tb/ref_key_model.v       # 独立黄金参考模型（环形队列，仅用于仿真）
tb/tb_key_input.v        # 自检 testbench（定向场景 + 参考比对 + 随机压力 + 波形）
sim/run.sh               # 一键：编译/仿真 N=1,2,3 + 综合锁存检查 + 门级仿真
run.sh                   # 根目录便捷入口，转发到 sim/run.sh
README.md                # 本文件
sim/logs/                # 历次运行日志
sim/build/               # vvp、VCD、综合网表等构建产物
```

## 6. 集成说明

- 模块只依赖 `clk` 同域采样；若 `key_in` 来自真正异步的按键引脚，建议在例化本模块前
  加两级同步器（同步器后的电平再送入 `key_in`），N 拍稳定计数与队列/交付语义不变。
- 按键极性由 `RST_LEVEL` 与 `key_in` 电平约定：例如低有效按键空闲为 1 时，可把
  `RST_LEVEL` 设为 `4'hf` 并在复位期间/之后保持空闲电平，避免上电产生一次初始变化事件。
- 下游按 standard valid/ready 接收即可；若下游只能每拍处理一条，保持 `evt_ready`
  按其吞吐给出，模块内部 4 项缓冲 + 丢弃计数会吸收突发，且任何丢弃都可通过
  `drop_cnt` 观测。
