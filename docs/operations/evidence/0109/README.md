# 0109 — PA6/PA7 前后防撞候选

版本 `patrol-chassis-0.2.108`。前防撞固定为 PA6，后防撞固定为 PA7，光耦输出高有效。该包用于兼容 6 月和 11 月两版 A-BOX；尚未烧录或实车验收。

6 月版外部接前 B9/IO_IN6、后 B8/IO_IN5；11 月版改接前 B10/IO_IN3、后 B11/IO_IN4。两版公共端均接 B13/PGND。11 月版 PC0/PC1 为 NC，禁止按旧方案接 B6/B7 或 PC1/PC0。

## 配套烧录文件

| 文件 | 烧录地址 |
|---|---|
| `Patrol_Vehicle_Chassis_Full.bin` | `0x08000000` |
| `BootState_A.bin` | `0x0803E800` |
| `BootState_B.bin` | `0x0803F000` |

三文件配套写入并校验，禁止整片擦除。保留恢复页 `0x0803E000..0x0803E7FF` 和 Config V5/故障页 `0x0803F800..0x0803FFFF`。Boot State 是数据，全部校验完再正常复位。单独 App 位于 `artifacts/`，地址 `0x08008000`；不要重复写 Full 和 App。

烧录前保持车辆停止、T12 A 关闭并备份本车配置。用常开干接点分别连接对应 `IO_INx` 与 B13/PGND，先核对未受压两路均低、仅前受压 PA6 变高、仅后受压 PA7 变高，再核对车体真实前后方向。架空和急停可用条件下执行 current 防撞 runbook；不能以 CAN ACK、零速目标或构建成功代替机械停车和实车验收。

## 验证范围

ARM Release、CAN2/Bench 栈、固定 Flash 布局、冻结 Boot、Boot State V3 解析和 ARM 结构/RAM 边界检查通过。产品回归运行 60 个测试方法，新增 PA6/PA7 映射测试通过；剩余 14 条失败记录为未改动文档中的 13 条历史证据链接和 1 条既有静态身份断言。因此本包只作为烧录候选，正式 `dist/` 不变。

哈希、源码快照和验证日志见 `flash.manifest.json`、`index.json`、`source/` 和 `validation/`。本包不代表已烧录、OTA 下发或现场验收。
