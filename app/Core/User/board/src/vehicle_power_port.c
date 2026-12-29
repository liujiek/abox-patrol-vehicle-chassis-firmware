#include "vehicle_power_port.h"

#include "app_log.h"
#include "abox_board_io.h"
#include "vehicle_power_output.h"

static ABoxBoardIo g_board_io;

#if PATROL_CHASSIS_POWER_OUTPUT_ENABLED
/* PA0 is the only traction power command on all three boards. */
#ifdef ABOX_BOARD_V3
#define PATROL_POWER_OUTPUT ABOX_BOARD_IO_PWR_OUT1
#else
#define PATROL_POWER_OUTPUT ABOX_BOARD_IO_OUT1
#endif

// 通过公共板级 IO 提交 OUT1 动力输出命令。记录请求及端口结果，返回是否写入成功，不把 GPIO 结果当成接触器实测反馈。
static uint8_t write_power_output(uint8_t on)
{
    ABoxBoardIoResult result = ABoxBoardIo_OutputSet(&g_board_io, PATROL_POWER_OUTPUT, on);
    APP_LOGI("PWR", "vehicle output commanded=%u result=%u",
             (unsigned int)!!on, (unsigned int)result);
    return result == ABOX_BOARD_IO_OK ? 1U : 0U;
}
#endif

// 先确认板级输出均为低电平。初始化失败或输出禁用时不绑定动力回调。
void VehiclePowerPort_Init(void)
{
    uint8_t allowed_outputs = 0U;
#if PATROL_CHASSIS_POWER_OUTPUT_ENABLED
    allowed_outputs = (uint8_t)(1U << PATROL_POWER_OUTPUT);
#ifdef ABOX_BOARD_V3
    allowed_outputs |= (uint8_t)(1U << ABOX_BOARD_IO_P12V_OUT1);
#endif
#endif
    if (ABoxBoardIo_Init(&g_board_io, ABoxBoardIo_HardwarePort(), allowed_outputs) != ABOX_BOARD_IO_OK) {
        VehiclePowerOutput_Init(0);
        return;
    }
#if PATROL_CHASSIS_POWER_OUTPUT_ENABLED
    VehiclePowerOutput_Init(write_power_output);
#ifdef ABOX_BOARD_V3
    // B1 辅助供电只在初始化时开启，PA0 动力开关不操作 PA2。
    ABoxBoardIoResult result = ABoxBoardIo_OutputSet(&g_board_io, ABOX_BOARD_IO_P12V_OUT1, 1U);
    if (result != ABOX_BOARD_IO_OK) {
        APP_LOGE("PWR", "B1 P12V_OUT1 enable failed result=%u", (unsigned int)result);
    }
#endif
#else
    VehiclePowerOutput_Init(0);
#endif
}

// 按当前毫秒时间轮询板级 IO。由公共服务维护输入等状态，不在此授予底盘运动使能。
void VehiclePowerPort_Poll(uint32_t now_ms)
{
    ABoxBoardIo_Poll(&g_board_io, now_ms);
}

// 取得公共板级 IO 输入快照。返回端口结果枚举，调用者必须区分有效采样与未配置反馈，不能凭空推导接触器状态。
ABoxBoardIoResult VehiclePowerPort_InputSnapshot(ABoxBoardIoInputs *inputs)
{
    return ABoxBoardIo_InputsGet(&g_board_io, inputs);
}
