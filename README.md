# 巡防车底盘控制器

`patrol_vehicle_chassis` 是基于 FreeRTOS 的巡防车底盘控制器，支持 ABox V1、V2 和 V3。源码版本由根目录 `VERSION` 维护。最新正式固件及哈希以 `dist/v1/` 和 `dist/v2/` 各自的 `release.manifest.json` 为准。

烧录时从 [OUT](OUT/) 选择版本，再按板型选择 `-V1.bin`、`-V2.bin` 或 `-V3.bin` 完整镜像。同名子目录包含配套的 Boot、App、Full、清单和独立的启动状态页 `astate.bin`、`bstate.bin`。三板默认打包时，V3 台架候选与 V1、V2 均允许动力和运动输出，上电时仍禁止运动。详见[构建和烧录指南](docs/operations/项目交接与接手指南.md#选择板型和烧录包)。

## 固定边界

- Boot 从 `0x08000000` 开始，App 从 `0x08008000` 开始；Boot State A/B 和配置页边界不得改变。
- 换向前必须发送双零速，并连续三次取得左右实测转速绝对值不超过 20 rpm 的新反馈；6 秒超时撤销使能并锁存故障。
- 未标定、反馈过期、节点离线、CAN Bus-Off、驱动故障、编码器规格或范围异常、OTA 忙时禁止运动；普通运动取消双角实时 2° 比较，标定与自动回中边界校验保留。
- 本车动力输出使用 `PA0/OUT1`，没有独立接触器反馈；输出命令不能表述为实际供电状态。未确认的本地按键不得绑定。
- `dist/` 只保存最新正式版；候选、调试包、历史记录和原始证据不得混入正式制品目录。

## 公共依赖与协议维护

首次检出后，在仓库根目录执行 `git submodule update --init --recursive`，取得本产品已固定提交的 [A-BOX 公共平台](https://github.com/cxh0416/abox-platform)。该命令不会把平台升级到最新提交；构建使用 `platform/` 中的固定版本。

公共固件组件和 Boot 在平台仓库维护；本仓库维护产品实现、CAN 和内部运维。公共 MQTT V4 与产品业务协议统一在 [A-BOX MQTT V4 协议仓](https://github.com/cxh0416/abox-mqtt-contracts) 维护，本项目引用[协议基线 `v4-2026.11.18.1`](https://github.com/cxh0416/abox-mqtt-contracts/tree/c41d04a6074c1a09df4573d741901abe730dee80)。[协议文档中心](https://github.com/cxh0416/protocol-docs) 发布已登记的协议。

协议文档测试默认从同级目录的协议仓检出读取固定版本。协议仓位于其他目录时，设置 `ABOX_PROTOCOL_REPO` 指向其 Git 工作树。

## 构建与测试

```powershell
.\tools\run_tests.ps1
.\tools\build_bench_steering.ps1
.\tools\build_bench_steering.ps1 -Drive
python tools/clean_workspace.py --build
```

候选分别写入 `out/candidates/bench-steering/`、`out/candidates/bench-drive/`，在线调试包写入 `out/debug/online/`，日志写入 `out/logs/`。正式打包通过 `tools/build_release.ps1` 在暂存目录校验后整体替换 `dist/`；发布脚本不发起 OTA。清理命令默认只预览，显式加 `--apply` 才执行。

正常发布的 App 版本以 `-v1`（GD32）或 `-v2`（STM32）结尾。运行 `patrol-chassis-0.2.32` 或 `patrol-chassis-0.2.105` 的 STM32 设备只接收纯数字目标版本。确认设备 OTA 就绪后，用 `tools/build_release.ps1 -VersionScheme LegacyNumericV2` 生成并安装同板型过渡版，再升级到 `-v2`。过渡包的 V1 镜像使用 `-gd`。

只改产品代码且当前固定平台提交已通过公共测试时，可用 `./tools/run_tests.ps1 -SkipPlatformTests` 执行产品回归；平台代码或子模块版本变化时须运行上面的完整入口。

## 文档入口

1. [CURRENT](docs/CURRENT.md)：唯一当前状态、冻结测试基线、当前 blocker、下一步和权威文档入口。
2. [公共 MQTT V4](https://github.com/cxh0416/abox-mqtt-contracts/blob/release/docs/protocols/A-BOX设备公共MQTT协议-V4.0.md)与[底盘业务 Profile](https://github.com/cxh0416/abox-mqtt-contracts/blob/release/docs/protocols/A-BOX巡防车底盘业务协议-V4.0.md)：对外业务开发只需这两份协议，首次订阅、主动 Manifest、能力确认和消息归属见公共第 7.5 节及产品第 3.2 节。
3. [源码模块与依赖](docs/implementation/源码模块与依赖.md)与[硬件与安全边界](docs/hardware/硬件与安全边界.md)：当前实现和安全边界。
4. [当前运维说明](docs/operations/)与[巡防车底盘内部运维协议 V2.3](docs/protocols/A-BOX巡防车底盘内部运维协议-V2.3.md)：内部标定、CANopen、台架和维护流程。Profile 1.0、内部报文 2.0 和 Config V5 分别是不同的版本。
5. [Evidence 索引](docs/operations/evidence/README.md)：需要证明结论时再进入原始证据。

已完成工作包和旧阶段记录位于 `docs/operations/history/`，不代表当前发布或当前操作步骤。
