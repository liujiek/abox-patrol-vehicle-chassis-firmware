#include <assert.h>
#include <stdarg.h>
#include <stdint.h>

#include "abox_board_io.h"
#include "app_log.h"
#include "vehicle_power_output.h"
#include "vehicle_power_port.h"

#define BIT(ch) (1U << (ch))
#define B1 ABOX_BOARD_IO_P12V_OUT1
#ifdef ABOX_BOARD_V3
#define TRACTION ABOX_BOARD_IO_PWR_OUT1
#else
#define TRACTION ABOX_BOARD_IO_OUT1
#endif

enum Fault { NONE, PREPARE_FAIL, INITIAL_READ_FAIL, B1_WRITE_FAIL, B1_READ_FAIL, TRACTION_FAIL };
static enum Fault fault;
static uint8_t led[ABOX_BOARD_IO_LED_COUNT];
static unsigned outputs, high_attempts, b1_writes;

void AppLog_Printf(AppLogLevel_t level, const char *tag, const char *fmt, ...)
{ (void)level; (void)tag; (void)fmt; }
static int prepare(void *context)
{
    unsigned i;
    (void)context;
    outputs = high_attempts = b1_writes = 0U;
    for (i = 0; i < ABOX_BOARD_IO_LED_COUNT; ++i) led[i] = 0;
    return fault != PREPARE_FAIL;
}
static int write_output(void *context, ABoxBoardIoOutput channel, uint8_t on)
{
    (void)context;
    if (channel == B1) ++b1_writes;
    if (!on) { outputs &= ~BIT(channel); return 1; }
    high_attempts |= BIT(channel);
    outputs |= BIT(channel); /* A failed assertion can still require a low fallback. */
    return !(channel == B1 && fault == B1_WRITE_FAIL) && !(channel == TRACTION && fault == TRACTION_FAIL);
}
static int read_output(void *context, ABoxBoardIoOutput channel, uint8_t *on)
{
    (void)context;
    *on = !!(outputs & BIT(channel));
    return fault != INITIAL_READ_FAIL && !(channel == B1 && *on && fault == B1_READ_FAIL);
}
static int read_input(void *context, ABoxBoardIoInput channel, uint8_t *on)
{ (void)context; *on = (uint8_t)(channel & 1U); return 1; }
static int write_led(void *context, ABoxBoardIoLed channel, uint8_t on)
{ (void)context; led[channel] = on; return 1; }
static uint32_t enter(void *context) { (void)context; return 0; }
static void leave(void *context, uint32_t key) { (void)context; (void)key; }
const ABoxBoardIoPort *ABoxBoardIo_HardwarePort(void)
{
    static const ABoxBoardIoPort port = {
        .prepare = prepare,
        .write_output = write_output,
        .read_output = read_output,
        .read_input = read_input,
        .write_led = write_led,
        .enter_critical = enter,
        .exit_critical = leave,
#ifdef ABOX_BOARD_V3
        .valid_outputs = ABOX_BOARD_IO_V3_OUTPUTS,
#endif
    };
    return &port;
}
static void check_power(enum Fault injected)
{
    fault = injected;
    VehiclePowerPort_Init();
    assert(!VehiclePowerOutput_IsOn());
    if (!PATROL_CHASSIS_POWER_OUTPUT_ENABLED || injected == PREPARE_FAIL || injected == INITIAL_READ_FAIL) {
        assert(!VehiclePowerOutput_IsAvailable() && !VehiclePowerOutput_Set(1U));
        assert(!outputs && !high_attempts);
        return;
    }
#ifdef ABOX_BOARD_V3
    const unsigned idle = injected == NONE ? BIT(B1) : 0U;
    assert(high_attempts == BIT(B1));
    assert(b1_writes == (injected == NONE ? 1U : 2U));
#else
    const unsigned idle = 0U;
    assert(!high_attempts && !b1_writes);
#endif
    const unsigned initial_writes = b1_writes;
    assert(VehiclePowerOutput_IsAvailable() && outputs == idle);
#if PATROL_CHASSIS_ACTUATION_ENABLED
    fault = TRACTION_FAIL;
    assert(!VehiclePowerOutput_Set(1U) && !VehiclePowerOutput_IsOn() && outputs == idle);
    fault = injected;
    assert(VehiclePowerOutput_Set(1U) && VehiclePowerOutput_IsOn());
    assert(outputs == (idle | BIT(TRACTION)));
#else
    assert(!VehiclePowerOutput_Set(1U) && !(high_attempts & BIT(TRACTION)));
#endif
    uint32_t generation = VehiclePowerOutput_StopGeneration();
    assert(VehiclePowerOutput_Set(0U) && !VehiclePowerOutput_IsOn());
    assert(VehiclePowerOutput_StopGeneration() != generation);
    VehiclePowerPort_Poll(0U);
    assert(outputs == idle && b1_writes == initial_writes);
    assert(!(high_attempts & ~(BIT(TRACTION) | BIT(B1))));
}

int main(void)
{
    ABoxBoardIoInputs inputs;
#if defined(ABOX_BOARD_V3) && PATROL_CHASSIS_POWER_OUTPUT_ENABLED
    check_power(B1_WRITE_FAIL);
    check_power(B1_READ_FAIL);
#endif
    check_power(PREPARE_FAIL);
    check_power(INITIAL_READ_FAIL);
    check_power(NONE);
    const unsigned idle = outputs;
    VehiclePowerPort_Poll(1U);
    VehiclePowerPort_Poll(21U);
    assert(outputs == idle);
    assert(VehiclePowerPort_InputSnapshot(&inputs) == ABOX_BOARD_IO_OK);
    assert(inputs.valid_mask == 0xffU && inputs.stable_mask == 0xaaU);
    return 0;
}
