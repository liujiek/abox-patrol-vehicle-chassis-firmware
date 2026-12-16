# 当前项目状态

本文件是 `patrol_vehicle_chassis` 的唯一当前状态入口。正式状态由 `dist/v1/release.manifest.json`、`dist/v2/release.manifest.json` 与实际固件哈希确定；源码版本不代表已发布。

同事接手所需仓库、环境、构建测试、运动许可排查和现场待办见[项目交接与接手指南](operations/项目交接与接手指南.md)。

## 2026-12-16 三板型烧录包 1.0.0

[patrol-chassis-1.0.0](../firmware/patrol-chassis-1.0.0/) 按版本集中保存三份完整烧录镜像。每份 `.bin` 与同名子目录的 Full 逐字节一致，配套的 Boot、App 和清单放在该子目录。具体命令见[选择板型和烧录包](operations/项目交接与接手指南.md#选择板型和烧录包)。

| 整包文件 | 用途 | 清单 |
| --- | --- | --- |
| `patrol-chassis-1.0.0-V1.bin` | V1 正式包，GD32 UFS | [V1](../firmware/patrol-chassis-1.0.0/patrol-chassis-1.0.0-V1/release.manifest.json) |
| `patrol-chassis-1.0.0-V2.bin` | V2 正式包，STM32 UFS | [V2](../firmware/patrol-chassis-1.0.0/patrol-chassis-1.0.0-V2/release.manifest.json) |
| `patrol-chassis-1.0.0-V3.bin` | V3 台架候选，GD32 NOR，默认编译时允许动力和运动输出 | [V3](../firmware/patrol-chassis-1.0.0/patrol-chassis-1.0.0-V3/release.manifest.json) |

三板型默认打包时，V3 与 V1、V2 使用相同的输出许可，三版均保持 `startup_motion_permit=false`。单独运行 `build_release.ps1 -Board v3` 仍默认关闭动力和运动输出。早期同版本的 V3 镜像也关闭了输出，烧录前须核对配套清单中的 `actuation_enabled`、`power_output_enabled` 和 Full 的 SHA-256。

本次重建使用源码 `02aa1619951fde2997936be3dc2434dfee20ce95`。V3 Full 为 224,576 字节，SHA-256 为 `bbe85683b5f3279322b53e539d4024829225d89e1239ffae7c2a6fd5a0188e48`。该镜像与显式启用输出的 V3 单板候选逐字节一致。V1、V2 的固件字节未变。三版 ARM 构建、分区、栈预算、清单校验和 J-Link 离线预检均通过，六种错板组合均被拒绝。干净副本中 100 项主机测试及产品 C 测试通过，协议测试使用本仓库迁出前的 V4 文本。未执行本次镜像的烧录、实车运动验收或 OTA。

首批 1.0.0 构建使用固件源码提交 `1d18113cf5846497d2c023fa8269145acfea6641`，平台子模块 `8e27364b7e45f8d981213e4214d1dcd10199335c`。三版均通过 ARM 构建、分区、栈预算、固件标记和哈希校验。33 项相关主机测试通过，J-Link 离线预检拒绝了六种错板组合。该次构建未执行实板烧录、实车测试或 OTA。

## 2026-12-16 V1、V2 正式包与 V3 候选 0.2.115

源码提交 `56e713107839887f13fb8c4907e7371c7afc26f8`，平台子模块 `8e27364b7e45f8d981213e4214d1dcd10199335c`。正式制品见 [V1 清单](../dist/v1/release.manifest.json) 和 [V2 清单](../dist/v2/release.manifest.json)。V3 未进入正式发布目录。

在 `app/` 中可选择 `Release-v1`、`Release-v2`、`Release-v3` 预设。单板完整候选使用 [接手指南的构建步骤](operations/项目交接与接手指南.md#选择板型和烧录包)。V3 只在 `out/candidates/v3/` 生成配套 Boot、App、Full 和清单，默认禁用动力与运动输出。启用执行器编译仍保留启动禁止、标定、反馈和故障门禁。

V3 与 V1 虽然都使用 GD32F105，防撞输入、RS485 方向控制和升级介质不同。V3 必须配套 [V3 NOR Boot](../platform/targets/gd32f105_abox_boot/dist/manifest-v3-nor.json)，只接受 `-v3` 版本。接线和板级映射见[源码模块与依赖](implementation/源码模块与依赖.md)。本次未接入跟随模块。

93 项产品 Python 测试、产品 C 夹具与 183 项平台 CTest 通过。主机模型覆盖双 CAN、RS485 读写与超时恢复、动力端口、升级板型隔离和 NOR 初始化失败。历史文件按 Git 原始字节在临时目录测试，避免 Windows 换行转换影响哈希。线上协议仓访问受限，协议字段回归使用本仓迁出前提交 `038a60c` 的副本，未核对外部标签。

三版均通过 ARM 构建、静态栈检查、Flash 布局和制品哈希复核。三份 Full 通过 J-Link 离线预检，六种错配均被拒绝。V3 尚未实车验收，接车前须复核 48 V 下的防撞输入电路、动力继电器线圈规格及总线终端。实板输入方向、收发时序、供电、运动、入网和 OTA 回滚均待台架验证。

## 2026-12-14 双板型 0.2.114 正式包

`tools/build_release.ps1` 从源码提交 `7f2b853e9857fa4047aa9090b625fb52556d20a3` 和默认 `platform/` 子模块 `8e27364b7e45f8d981213e4214d1dcd10199335c` 构建。两套制品在暂存目录校验后由 `tools/artifact_store.py` 整体替换到 `dist/`。

| 板型 | 正式 App 版本 | 制品清单 |
| --- | --- | --- |
| V1/GD32F105 | `patrol-chassis-0.2.114-v1` | [V1 清单](../dist/v1/release.manifest.json) |
| V2/STM32F105 | `patrol-chassis-0.2.114-v2` | [V2 清单](../dist/v2/release.manifest.json) |

编码器在发送完成并清除换向残留后启动接收。入网与 OTA 分别使用专用地址和根证书。旧 Config V5 的托管 OTA 地址在运行时映射到 `fw.abox.ntiov.com:20443`，不改写配置页。自定义 OTA 地址保持原值，服务端证书须由设备 OTA 根信任。

独立平台 181 项 CTest 通过。巡防默认子模块路径下的 80 项 Python 用例、183 项 CTest、产品 C 夹具和 UART1 循环 DMA 检查通过。双板型 Release 均通过 Flash 布局、编码器及服务栈静态预算和制品校验。两份清单内的 App、Boot 与 Full 长度、CRC32 和 SHA-256 已复算，Full 镜像已核对为对应冻结 Boot 与 App 的拼接。实机 RS485 换向、入网、MQTT 和 OTA 待台架验收。

## 2026-11-16 公共平台与 App 时钟

当时源码构建标识为 `patrol-chassis-0.2.113`，公共平台以 `11042dcfc9c55602d9627c73a4c4858cce069902` 为更新基线，并在 `fb848d09e5e7e71b99b823f2b2072d962aba07ae` 补充 GD 冻结 Boot 与双板型发布入口。切换前平台工作区的已跟踪及未跟踪改动保存在平台 Git stash `9055df776fb29fe7d24e8676fb2b688b97584fef`，可通过 `git -C platform stash list` 查找。

App 在 V1/GD32F105 使用 8 MHz 晶振、PLL 27 倍频及输入二分频，HCLK/APB1/APB2 分别为 108/54/108 MHz；V2/STM32F105 使用 8 MHz 晶振、9 倍频，分别为 72/36/72 MHz。两路 CAN 仍配置 500 kbit/s、18 个时间量子，V1 和 V2 分频分别为 6 和 4；EC800 和编码器 UART 仍为 115200 和 19200 baud。两种芯片的 Boot 启动阶段均为 36 MHz，App 入口重配为上述时钟。

按用户决定冻结两套 Boot：V1 使用 [GD32 Boot 清单](../platform/targets/gd32f105_abox_boot/dist/manifest.json)，版本 `abox-boot-2.3.0-gd`，SHA-256 `3eb4df8bda5c8a99c338dfe93a289acd43a4b94bf432b5785ec10ea90340f237`；V2 使用 [STM32 Boot 清单](../platform/targets/stm32f105_abox_boot/dist/manifest.json)，版本 `abox-boot-2.3.0`，SHA-256 `981409ef107d5f5c56a1a80fce107c0292e2c1165668c0279ba6158f24a61c63`。冻结表示固定制品，不改变原有实机证据；不得将两种 Boot/App 混合。正式打包同时校验并整体发布 V1/V2 两套产物。

产品主机回归 76 项、产品 C 夹具、双 MCU OTA 初始化失败注入及公共平台 169 项 CTest 通过；产品时钟、GD 双 CAN、双 MCU UART 和双板型发布保护的专门主机模型也通过。V1/V2 启用动力输出的 ARM Release 链接、CAN2/执行器/编码器/服务栈静态预算、Flash 布局及冻结 Boot 哈希检查通过。静态预算不等于实测栈高水位；本次没有刷写或验收实板时钟、总线、电源、运动、OTA 和回滚。正式发布脚本要求干净的产品及平台工作区；各板型的实际正式版本以对应清单和哈希为准。

## 2026-11-14 公共平台与 V1/V2 适配

当时未提交源码标识为 `patrol-chassis-0.2.113`，公共平台子模块指针仍为 `30a2e2f`，实际编译使用子模块工作区中的硬件接口修改。V1 选择 GD32F105，V2 选择 STM32F105；模组使用物理 UART1，编码器使用物理 UART5 和 19200 8N1 的公共 UART 事务。两路 CAN 明确提供本车的 500 kbit/s、自动重发和 Bus-Off 恢复配置。产品直接使用公共 CAN 事件接口；启动显式提供 MCU 时钟配置，Flash 回调使用公共 Flash 接口。统一硬件接口的支持范围与未实现模式见[硬件接口](../platform/hardware/README.md)。

当时产品 69 项 Python 测试、产品 C 夹具、UART/注册与双 MCU 编译条件下的 OTA 初始化失败注入及公共平台 153 项 CTest 通过；两种 MCU 的 ARM Release 构建、CAN2、执行器、编码器任务和 UART 中断及服务栈静态预算和 Flash 布局检查通过。公共平台补充 CRC 计算器、备份寄存器、电压检测、引脚复用及 GPIO 配置锁定，并将 GD CAN 的 ABox 引脚及收发器动作移到板级；这些新增外设接口按需使用，USB 尚未在本产品启用。新外设模式经主机模型和真实厂商库交叉链接检查，不等于实板验收；静态预算也不等于实测栈高水位。当时 GD Boot 仍为候选；该轮没有现场刷写或验收电源、运动、编码器、总线、OTA 和回滚。

此前 `0.2.112` 基于 `30a2e2f`，GD32 CAN 使用兼容桥；更早的 `ABOX_BOARD_VERSION=v1` 只切换 STM32 输入映射，不能证明 GD32 App 支持。V1 App 版本加 `-gd` 并嵌入 GD MCU 标识；V2 嵌入 STM MCU 标识。OTA 请求按板型检查版本后缀；配套服务端源码 `11f47c5` 校验镜像标识与 Boot 类型，已做主机测试，未部署。

## 2026-11-12 公共控制入口校验

源码构建标识为 `patrol-chassis-0.2.111`。普通控制和 `sync_state` 共用公共 V4 信封校验：限制请求标识、数字原始词法、重复字段及报文长度，只有有效标识才进入响应；转角保留 Number 精度和等价表达。有效停止与下电继续优先撤销目标，不以请求重放或冲突阻挡。此项收紧对不符合公共协议报文的接受行为，不修改正式协议。

产品 66 项 Python 测试、公共 74 项 CTest、产品 C 夹具及新增控制入口回归通过；V1/V2 启用动力输出的 ARM Release 链接、CAN2/Bench/服务栈静态检查通过。公共控制 JSON 最大嵌套路径按编译器栈帧纳入预算；静态预算不等于设备实测栈高水位。本轮未连接平台或车辆验证实际控制、停止、下电和实车动作，正式包以 `dist` 清单和哈希为准。

## 2026-11-11 公共平台基线更新

当时源码构建标识为 `patrol-chassis-0.2.110`，公共平台固定到 `cd4e4c458ac24e02b674a04e2416a315a39ed054`。该基线包含 OTA 已校验候选提交路径的公共重构及可选 RTT 组件；巡防正式固件未链接 RTT。产品 66 项主机测试、74 项公共 CTest、两套 STM32 输入映射的 ARM Release 及 CAN2/Bench/服务栈检查通过。源码、主机与构建证据和现场验收分开解释。

## 2026-11-11 离线标定与防撞集成

源码版本 `patrol-chassis-0.2.109` 将同事 `liujiek/ljk` 相对 `192fe580` 的离线标定与防撞逻辑移植到当前工作区，保留公共平台和电源持久账本。标定维护期间的账本上电提交再次检查维护门禁；停止、下电及中断账本的既有路径保留。平台标定入口不变，CAN2 备用工具位于 [tools/can2_center_calibration](../tools/can2_center_calibration/README.md)。防撞端子统一为前 B8、后 B9，高电平受压，按 V1/V2 构建选择对应输入；该方案尚未实车核对。

产品 66 项主机测试、73 项公共 CTest、启用动力输出的 V1/V2 ARM Release、CAN2/Bench/服务栈静态检查和冻结 Boot、Flash 页边界检查通过；端子方案确定后的受影响测试及两板型构建已复验。正式构建默认 V2；V1 需要明确选择板型。未刷写固件、未验证实际电源、真实运动或现场接线，正式状态仍以 `dist` 清单为准。

## 2026-11-11 电源请求持久账本

本轮首次在源码版本 `patrol-chassis-0.2.107` 中将 `power_on` 接入公共 UFS journal：先验证双副本预留，后提交输出，再保存并验证结果；跨复位的不确定记录不会重新执行。同一设备身份下的重复请求重放首次结果，冲突返回 `4006`。本地停止、网络切换与故障可取消待提交上电。实现和恢复边界见[配置与掉电恢复](implementation/配置V5与掉电恢复.md#电源请求账本标记)和[源码模块与依赖](implementation/源码模块与依赖.md)。

产品主机回归 60 项、公共组件 73 项及 ARM Release 链接通过；新增账本调用链静态栈检查通过。采用模拟输出、模拟时钟和测试标记的 ABox V1 RAM 试验，真实 EC800 UFS/MQTT 上验证了适配层与状态机的重复、冲突、并发、停止及复位恢复；首次查询两份不存在的隔离文件返回 `CME 405`，建账后及后续重启读取成功，证据见[测试索引](operations/evidence/2026-11-11-power-ledger/index.json)。该试验没有刷写产品固件或验证真实电源动作、整车运动、可信授时或真实 OTA 并发。

按用户确认，正式构建恢复既有 `PA0/OUT1` 动力继电器命令输出；本车没有独立接触器反馈，不能由软件返回推断接触器动作。为共享账本工作区，日志快照由 1536 缩为 976 字节，日志与账本写入互斥；一组固定样本由最近 20 行降为 13 行，实际行数取决于日志长度。本条只记录源码和验证，正式版本继续以 `dist` 清单为准，现场尚未验收。此前 `0.2.106` 使用启动会话约束和 RAM 重放，重启后不保留请求结果或冲突记录，不能将本轮持久账本能力套用于它。

从旧版升级时无法补回升级前仅存于 RAM 的请求记录；回滚到旧版也无法使用新账本提供跨重启重放。切换窗口内平台须保留旧请求的不确定状态、避免在保护期内复用其 requestId，并通过独立状态核验处理；不能把新固件的账本结果追溯到升级前或套用于回滚后的旧固件。

## 2026-10-29 运动分支集成

当时源码为 `patrol-chassis-0.2.106`：以同事 `liujiek/ljk@192fe580` 合并至原 `main@6bdc1aa`，保留双方历史及原 main 的 TLS、公共授时、MQTT 报文预算与维护能力，平台固定 `d3d940505eb5c534c83858fdc754f2c4ab5ac879`。

接收实际转角内轮差速（±1° 等速、90%/65%、11°进入/9°退出）、ACK 丢失只读核验、受控停车、物理遥控及 CAN2 控制/标定。行走上限 ±2000 rpm；换向先双零速并确认三组新鲜双轮低速反馈，6 秒超时撤使能并锁存故障。普通运动取消实时双角 2° 门禁，标定与回中校验保留。Config V5 与公共 MQTT V4 不变。

集成时补充热复位恢复行为测试，修复禁用输出构建仍发送 shutdown、单邮箱连续提交两帧的问题；恢复仅提交 `6040=6`，每帧检查邮箱并轮换节点，未改变使能授权或反馈确认语义。59 项产品 Python、产品 C 夹具、72 项公共 CTest、启动/OTA 初始化检查通过；`ActiveCar=0` 且两执行器与运动输出启用的 ARM Release、Bench/CAN2/服务栈检查通过。

正式构建显式固定 `PATROL_ACTIVE_CAR=0`，使用板上 Config V5；启动许可仍关闭。正式包已从干净源码 `0daf0041eca608f5f38b925db24a87586eb90b53` 构建并整体替换 `dist/`：App 165,316 字节，SHA256 `2F7AFF678DBDF11EF7C6CFE6526A9F265906296F6A7A8EFEA9C291018437A69E`，RAM 地址覆盖 61,432/65,536 字节；与本轮经主机及构建检查的运动候选逐字节一致。清单全部长度、CRC32、SHA256 和 Full 拼接已独立复核。完整日志、清单和证据边界见[集成发布索引](operations/evidence/2026-10-29-main-merge/index.json)。现场未刷写、未下发 OTA；差速、制动、热复位恢复、回中及机械行为继续由同事实测。同步及复现命令见[交接指南](operations/项目交接与接手指南.md#合并后的共同测试基线)。

## 此前源码与现场记录

2026-10-29 本轮源码构建标识为 `patrol-chassis-0.2.63`：公共 V4 入网、启动、候选切换和恢复统一要求 TLS，授时复用公共客户端；内部配置解析和事务沿用公共维护组件，保留 CA/PSK 模式及逐设备凭据。42 项 Python、产品 C 夹具、接入产品的 72 项公共 CTest、ARM Release 和服务栈预算检查通过。正式包以 `dist/release.manifest.json` 与实际哈希为准，发布使用干净工作区和冻结 Boot；本轮没有刷写、OTA 或现场授时验收。共同合同见[公共 V4 入网与运维](../platform/docs/internal/v4_common_maintenance.md)。以下带日期内容为此前记录。

2026-10-14 当前源码、正式包和本车现场固件为 `patrol-chassis-0.2.61`。回中后撤使能确认超时已按 MCU/CAN 时序修复，平台 `0.4.185` 已接入接管确认中的下电复位与新状态等待。修复后的接管、续租、结束会话、本地回中和再次接管均已实际验证，最后保持下电且 faultLatched=false。完整证据见[本次索引](operations/evidence/2026-10-14-can-stop-fix/index.json)。Config V5 与公共 MQTT V4 保持冻结；跨重启完整动作账本仍未接入。

2026-10-15 协议优化已落实到未提交源码，构建标识为 `patrol-chassis-0.2.62`：公共完整状态保留必填字段，省略可选大诊断，并分别约束 payload 768 字节和整包 1024 字节；VID 参数表、配置切换回执路由和丢回执对账边界已校正。真实编码器的长元数据及极值反馈夹具最大整包 853 字节，ARM Release 与服务栈检查通过。正式打包在干净工作区检查处拒绝，现有 dist 保留；0.2.62 尚未发布、刷写或做现场验证。最近一次正式包及现场验证仍按下列 0.2.61 证据记录解释。

## 2026-10-14 正式包与现场记录（历史）

2026-10-14 正式包为 `patrol-chassis-0.2.61`，App SHA256 `3990B87DC261692E429CD807327B8221CF81A238EA4ADC615E124645D63E67B6`，148,520 字节。源码提交 `586dd010c790cb488ddada5cc6462f4f906c0d6a`，公共平台固定 `bc64f52b290521f53ececa626dc91765861845f8`。正式构建经 VerifiedCandidate 与实测候选逐字节一致，再整体替换 dist；冻结 Boot 2.3.0、RAM 覆盖 61,432 字节及页边界不变。

PP 回中后的 Shutdown 写请求先应答，状态 6041 仍保持 Operation Enabled；旧 200 ms 窗口会误触发 step 22/fault 3。转向停机确认改为最多 500 ms，单条 SDO 100 ms 与确认后收尾 100 ms 继续独立有界，不重放运动写入。实板稳定读帧确认 140 ms 时仍为 0x2237，后续为 0x2231，执行器正常回到 IDLE，未触发锁存。41 项 Python 回归、产品 C 夹具、ARM/栈检查通过；恢复流程 26 项前端脚本和 15 项远控后端测试通过。

本车 J-Link App 与新启动元数据逐字节读回一致，配置页 SHA256 `58081e976d2b7c439dbca0f114b61916e1c6ae1ce4993f3130043ecb64fc0847` 保留，独立 get_info 确认 0.2.61、CONFIRMED、TLS READY、OTA 空闲就绪。修复后的双路转角反馈完成回中，随后再次接管成功并连续续租 40 次、约 8 秒，行走目标为 0 rpm，最终下电及 faultLatched=false 已读回。未用外部设备测量机械角度或测试行走。一次早期 get_info 和一次下电回执超时仍按未知记录，后续完整验证没有重写其原结果。下列 0.2.60 等为本日较早快照。

设备 `PATROL-05D3FF343733574E43043550` 已实际由 `0.2.58` 刷入 `0.2.60`：程序与启动状态逐字节读回匹配，运行后自动建立当前 UFS 稳定镜像，独立查询为 `CONFIRMED`、MQTT READY、OTA 空闲就绪，trialFailCount/lastOtaError 均为 0。随后仅更新 MQTT 字段和 PSK 扩展记录，VID、标定与其他配置字节保留；第 6 代 PSK 使用 profile 0、公网 19684，真实 TLS 1.2／`0xCCAC` 会话与 Broker 端点匹配，普通启动后的 Flash 实读一致，平台入网 `verified`。普通 0.2.60 缺少远程首次 PSK 迁移入口及 get_info PSK 字段，本次持久参数证明来自独立 SWD 读回，经原 worker/internal evidence 校验后确认；没有补充固件功能。

13:42:34 设备确认平台授时 RTT 239 ms、误差界 151 ms；13:44:44 审计上电操作返回 200，13:44:46 独立 get_info 确认输出开启且驱动、转向、编码器均在线。未读取继电器/接触器触点反馈，未下发运动。原始记录、受控备份路径和 SHA256 见[现场索引](operations/evidence/2026-10-14-jlink-0260/index.json)。随后运行未通过：13:44:49 自动回中接近零角后的转向停机/撤使能确认超时（bench step 22、fault 3），首次故障序号 5，锁存执行故障 stopReason 13 并关闭输出。13:45:34 ljk 与 13:48:28 admin 的接管会话均因设备拒绝结束；admin 设备响应为 400 / motion safety gate rejected。后续再次上电恢复节点和反馈，但不会清除锁存故障；当前不能据前面的瞬时上电读回宣称远控或持续上电验收通过。原始停机 CAN 时序尚缺，100/200 ms 窗口具体过期原因待定位；本次诊断未发动力、复位或运动命令。见[后续拒绝证据](operations/evidence/2026-10-14-takeover-rejection/index.json)。下面为此前失败快照。

2026-10-12 在线设备 `PATROL-05D3FF343733574E43043550` 的单车 `0.2.45 → 0.2.54` OTA 失败：13:04:35 CST 回报 `INSTALL_PENDING`，13:18:28 独立 `get_info` 读到旧版本 `0.2.45`、`ROLLBACK`、`trialFailCount=3`、`lastOtaError=5`；平台任务随即从 waiting_version 更新为 failed。13:22 通过审计 get_log 取回的 16 条记录全部属于回滚后的旧版启动，不能作为新固件试运行日志。现有日志在重启时清空，Boot 消费并清除故障邮箱，get_info 的 resetReason 来自 App 读取的已清除 RCC 标志，不能据其 0 值排除看门狗或软件复位。具体试运行失败原因尚未定位；现场没有主机，本次没有操作探针、重启、重试 OTA 或运动。完整证据及定位边界见 [本次原始记录索引](operations/evidence/2026-10-12-054-ota-rollback/index.json)。本地主机构建复现的 App 哈希与 dist 和服务器 revision 完全相同，BSS/故障邮箱边界及 TIM2 向量检查正常；这些静态检查不能替代故障现场记录。

## 公共平台收尾

内部 V2 包络与响应编码已同步公共组件，严格解析与历史错误映射保持，公共 V4 和 Config ABI 不变。公共平台 48 项 CTest、三产品固定基线响应逐字对照、本产品 40 项 Python 及 C 夹具通过。

正式编译继续启用转向、驱动和执行输出，startup_motion_permit=false。首次按完整正式选项链接时 BSS 超出固定故障邮箱边界 84 字节；移除 MQTT adapter 未使用的默认发布 Topic 副本及重复 transport 配置缓存，ARM 静态 RAM 回收 132 字节。桥接器复制临时配置描述符，字符串和订阅数组仍由产品长期持有；实际 AT 握手、复制后配置更新与重连夹具通过。协议尺寸、通信缓冲、日志容量和运动准入没有缩减，固定邮箱仍为 0x2000BC40；链接边界断言通过。新增初始化/配置调用链分别为已知帧 984/264 字节，各加 1,024 字节保留量不超过 4,096 字节，静态估计不等于现场栈高水位。

历史 TLS CA/主机名/有效期验证仍按原设备、版本和条件解释；当前正式包生成不能替代本产品完整网络、OTA、故障回滚或机械验收。

三产品固定相同公共平台提交，具体 SHA 以子模块与正式清单为准。构建接入 `abox_platform_attach_standard_app`；运行入口为 `ABoxAppService_Init/Poll`，通信只有一个 owner。公共 Cloud port 统一响应、启动、关联状态、事件、周期及精确回执；产品提供 Profile、报文、状态和业务 handler。维护使用 `ABoxMaintenanceService` 组合 trial/executor/ConfigStore。OTA 采用现有 Boot V2 App 状态机和公共 bridge 暂停/工作区接线。

产品 Config V5（400 字节） 字节 ABI 保持不变，公共 MQTT V4 冻结。真实轮速、反馈时效、转角、CAN 故障及 OTA 门禁不变；方向改变要求零速及连续三次左右实测不超过 20 rpm，当前 0.2.106 使用 6 秒超时撤销使能并锁存故障。正式编译选项沿用原正式版；构建不证明运动或机械反馈。

## 发布与资源

使用公共 `platform/tools/build_product_release.ps1 -ProductRoot <本仓> -AppVersion <版本>`。产品显式声明身份、版本参数与发布合同。只构建 App，消费冻结 Boot；暂存校验及产品门禁全部通过后整体替换 dist，失败保留或恢复原包。

Boot `0x08000000`、App `0x08008000`、State A/B `0x0803E800/0x0803F000`、配置页 `0x0803F800`。冻结 Boot 2.3.0 SHA256 `981409EF107D5F5C56A1A80FCE107C0292E2C1165668C0279BA6158F24A61C63`。App 上界以产品发布合同为准。固定故障邮箱、RAM/heap/stack 链接断言保持；发布前核对 `tools/service_stack_budget.json` 的 owner 调用链与编译器 `.su`，静态检查不等于运行时栈高水位。

当前正式构建 App Flash 148,520 字节、RAM 地址覆盖 61,432/65,536 字节。维护保存链已知帧加 1,024 字节保留量不超过 4,096 字节；此结果为静态估计。

## 验证与边界

本地空闲回中已接入产品源码：没有有效远控目标（包括租约到期）时，行走先确认停车并撤使能，安全条件满足后由本地转向执行器回中，不恢复行走授权；两路新鲜转角连续三组在 ±1° 内结束。新有效远控可接管，显式 stop / 下电及安全故障取消；总过程 30 秒超时进入执行故障。行为与流程见 [远控与本地回中](operations/架空行走与平台远控实现.md)。产品 40 项 Python 与 C 夹具通过；覆盖真实控制仲裁、租约撤销后回中、行走停车等待、接管、停车竞态、门禁、双角度新样本与超时。现场诊断原始材料见 [回中中断证据](operations/evidence/2026-09-30-remote-center-timeout/index.json)。包含新逻辑的 0.2.54 单车 OTA 试运行失败并回滚，尚未做真实转向、回中或整车机械验收；不能将主机测试视为现场通过。

公共最终 48 项 CTest 通过；本产品 40 项 Python 与产品 C 夹具通过。三产品正式 ARM Release 与声明的维护/授时调用链栈检查通过。公共逻辑仅运行一轮最终主机检查；产品只验证差异，修改或失败后只重跑受影响部分。产品 Profile、codec、证明、安全与幂等的既有证据继续有效。阶段记录和原始日志不改写，源码、主机、ARM、标准板及实车证据分别表述。

共享标准板 UID `05DAFF383734525243054363` 曾验证送餐车候选 1.1.39 空配置入网、独立 get_info 和 MQTT/OTA 就绪；这是前期候选证据，不能代替最终源码实板验证。COM3 是 485 业务接口，接收到了业务数据。当前没有可控整板电源；冷上电/pre-App 停机、完整蜂窝断网及真实持续 OTA 下载/恢复尚未实板验收。Broker kick 和就绪字段不能替代这些验证。没有下发 OTA，也没有进行现场车辆运动或机械验收。

此前已关闭阶段见 [历史记录](operations/history/2026-09-30-cloud-foundation-pre-close.txt)。原始 evidence 及既有哈希保持不变。

## 时间模型修复

源码版本 patrol-chassis-0.2.51 已接入公共 TIM2 monotonic、ClockSnapshot 与可信 UTC；CCLK只bootstrap，TLS上线/重连三次采样并按误差预算周期复校。有效期上限只校验 expiresAt-request.timestamp，已接受请求先重放，UTC及monotonic双保护阻止校时前跳提前淘汰。公共业务包络和Config ABI保持。时间敏感新请求没有可信平台授时时返回4003；安装前必须部署授时服务及精确ACL。

本产品只完成主机回归和ARM构建；共享送餐车标准板验证5次Flash保存403ms及32秒关中断不丢时，不能替代本产品实车验证。动作重放为RAM模型，跨重启持久账本仍需独立落实；本轮不宣称跨重启幂等验收。
