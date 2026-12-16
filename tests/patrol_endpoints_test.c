/* Exercise the product bindings with the real enrollment, AT and JSON code.
 * Model the Flash read, board identity, UFS contents and OTA App boundary. */
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "abox_boot_v2_device_ota_ca_pem.h"
#include "abox_boot_v2_services.h"
#ifdef ABOX_BOARD_V3
#include "abox_board_v3_nor.h"
#include "abox_platform_port.h"
#endif
#include "boot_state.h"
#include "patrol_runtime.h"
#include "patrol_can_status.h"
#include "time_base.h"
#include "vehicle_power_output.h"
#include "../app/Core/User/cloud/src/patrol_enrollment.c"

_Static_assert(sizeof(PatrolRemoteConfigV5_t) == 400U, "Config V5 size");
_Static_assert(offsetof(PatrolRemoteConfigV5_t, ota_origin) == 276U, "Config V5 origin");

CloudContext g_cloud;
uint8_t __app_image_end;
static PatrolRemoteConfigV5_t stored;
static ABoxBootV2AppConfig bound;
static ABoxMqttEc800Bridge bridge;
static uint8_t use_flash, enroll, storage_busy;
static char command[128];

#if defined(ABOX_BOARD_V3)
#define BUILD_IDENTITY ABoxTargetIdentity_Build
#define BOOT_VERSION "abox-boot-2.3.0-gd-v3-nor"
static uint8_t nor_failed;
static uint32_t tick(void *ctx);
const ABoxPlatformPort *ABox_PlatformPortGet(void)
{
    static const ABoxPlatformPort port = {.get_tick_ms = tick};
    return &port;
}
int ABoxBoardV3_NorOpen(ABoxNor *nor, uint32_t (*tick_ms)(void *), uint32_t *jedec_id)
{
    (void)jedec_id;
    assert(nor && tick_ms == tick);
    nor->ready = !nor_failed;
    return nor->ready;
}
#elif defined(ABOX_MCU_GD32F105)
#define BUILD_IDENTITY ABoxTargetIdentity_Build
#define BOOT_VERSION "abox-boot-2.3.0-gd"
#else
#define BUILD_IDENTITY ABoxStm32F105Ec800Identity_Build
#define BOOT_VERSION "abox-boot-2.3.0"
#endif
int BUILD_IDENTITY(ABoxEnrollmentIdentity *out, ABoxEnrollmentIdentityStorage *storage,
                   const char *iccid, const char *vid, uint8_t assigned, const char *prefix,
                   const char *hardware, const char *version)
{
    return ABoxEnrollmentIdentity_Build(out, storage, 1, 2, 3, iccid, vid, assigned,
                                        prefix, hardware, BOOT_VERSION, version);
}
uint8_t OTA_Info_LoadRemoteConfig(PatrolRemoteConfigV5_t *cfg)
{ if (use_flash) *cfg = stored; return use_flash; }
uint8_t OTA_Info_LoadMqttCredentials(ABoxTlsCredentials *c)
{ c->mode = ABOX_TLS_AUTH_CA; return 1; }
void AppLog_Printf(AppLogLevel_t level, const char *tag, const char *fmt, ...)
{ (void)level; (void)tag; (void)fmt; }
uint32_t HAL_GetTick(void) { return 123U; }
uint8_t EC_Power_IsOnDone(void) { return 1; }
uint8_t CloudService_NeedsEnrollment(void) { return enroll; }
int PatrolPowerLedger_StorageBusy(void) { return storage_busy; }
uint8_t MQTT_Core_IsIccidValid(void) { return 1; }
const char *MQTT_Core_GetIccid(void) { return "1234567890123456789012345678901"; }
void MQTT_Core_SetPaused(uint8_t paused) { (void)paused; }
ABoxMqttEc800Bridge *MQTT_Core_Bridge(void) { return &bridge; }
uint8_t MqttRuntime_ActiveClient(void) { return 0; }
int MqttTrialManager_StartEnrollment(const ABoxMqttConfig *cfg, const char *vid, uint32_t now)
{ (void)cfg; (void)vid; (void)now; return 0; }
void MqttTrialManager_Cancel(uint32_t now) { (void)now; }
ABoxMqttTrialState MqttTrialManager_State(void) { return ABOX_MQTT_TRIAL_FAILED; }
int ABoxBootV2Ec800Adapter_BindServices(ABoxBootV2Ec800Adapter *a, ABoxEc800At *at,
                                      ABoxMqttEc800Bridge *b, ABoxBootV2AppPort *p)
{ (void)a; (void)p; return at && b == &bridge; }
int ABoxBootV2_StateBindLayout(const ABoxBootV2Layout *layout) { return layout != NULL; }
int ABoxBootV2App_Init(const ABoxBootV2AppPort *port, const ABoxBootV2AppConfig *cfg)
{
    memset(&bound, 0, sizeof(bound));
    if (!port || !cfg || !cfg->ota_origin) return 0;
    bound = *cfg;
    return 1;
}
int ABoxBootV2App_IsProvisioned(void) { return 1; }
int ABoxBootV2App_IsBusy(void) { return 0; }
int ABoxBootV2App_IsInitialized(void) { return bound.ota_origin != NULL; }
int ABoxBootV2App_Start(const ABoxBootV2AppRequest *request)
{
    assert(!strcmp(request->version, Patrol_AppFwVersion()));
    return 1;
}

static void check_ota_targets(void)
{
    CloudProtocolRequest_t request = {0};
    char *suffix;
    strcpy(request.ota_version, Patrol_AppFwVersion());
    suffix = strrchr(request.ota_version, '-');
    assert(suffix && suffix[1] == 'v');
    for (char board = '1'; board <= '3'; ++board) {
        suffix[2] = board;
        assert(OtaService_Start(&request) == !strcmp(request.ota_version, Patrol_AppFwVersion()));
    }
}

static void check_ota(const char *expected)
{
    PatrolConfig_Load();
    OtaService_Init(&g_cloud.at_core);
    assert(bound.ota_origin && !strcmp(bound.ota_origin, expected));
#ifdef ABOX_BOARD_V3
    assert(bound.nor && bound.nor->ready);
#else
    assert(!bound.nor);
#endif
    assert(bound.ca_file && !strcmp(bound.ca_file, "UFS:fw_ota_ca_v1.pem"));
    assert(bound.ca_pem_length == sizeof(g_device_ota_ca_pem) - 1U);
    assert(!memcmp(bound.ca_pem, g_device_ota_ca_pem, bound.ca_pem_length));
    if (use_flash) assert(!memcmp(PatrolConfig_Get(), &stored, sizeof(stored)));
}

static uint32_t tick(void *ctx) { (void)ctx; return HAL_GetTick(); }
static int write_at(void *ctx, const uint8_t *data, uint16_t length, uint32_t timeout)
{
    (void)ctx; (void)timeout;
    assert(length < sizeof(command));
    memcpy(command, data, length);
    command[length] = 0;
    return 1;
}
static void feed(const char *line)
{ ABoxEc800At_Feed(&g_cloud.at_core, (const uint8_t *)line, (uint16_t)strlen(line)); }
static void expect_at(const char *part)
{
    command[0] = 0;
    ABoxEc800At_Task(&g_cloud.at_core);
    assert(strstr(command, part));
}
static void read_ca(const char *file, const uint8_t *pem, unsigned size)
{
    char line[112];
    assert(!strcmp(g_service.http.ca_file, file) && g_service.http.ca_length == size);
    assert(!memcmp(g_service.http.ca_pem, pem, size));
    expect_at(file);
    snprintf(line, sizeof(line), "+QFLST: \"%s\",%u\r\nOK\r\n", file, size);
    feed(line);
    expect_at("QFOPEN");
    feed("+QFOPEN: 1\r\nOK\r\n");
    for (unsigned offset = 0; offset < size; ) {
        unsigned n = size - offset > 1024U ? 1024U : size - offset;
        expect_at("QFREAD=1,");
        snprintf(line, sizeof(line), "CONNECT %u\r\n", n);
        feed(line);
        ABoxEc800At_Feed(&g_cloud.at_core, pem + offset, (uint16_t)n);
        feed("\r\nOK\r\n");
        offset += n;
    }
    expect_at("QFCLOSE=1");
    feed("OK\r\n");
    assert(ABoxEnrollmentEc800Http_Ready(&g_service.http));
}

static void check_enrollment(void)
{
    ABoxEc800AtPort port = {.tick_ms = tick, .write = write_at};
    assert(ABoxEc800At_Init(&g_cloud.at_core, &port));
    assert(PatrolEnrollment_Init(&g_cloud.at_core));
    assert(!strcmp(g_service.enrollment.origin, "https://enroll.abox.ntiov.com:20443"));
    assert(!strcmp(g_service.http.ca_file, "UFS:enrollment_ca_v1.pem"));
    /* An already configured public broker can borrow the owner before the
     * first enrollment CA verification. Reset during the loan must restore it. */
    enroll = 0;
    storage_busy = 1;
    assert(!PatrolEnrollment_PrepareMqttCa() && !PatrolEnrollment_TransportBusy());
    storage_busy = 0;
    assert(!PatrolEnrollment_PrepareMqttCa() && PatrolEnrollment_TransportBusy());
    PatrolEnrollment_AfterModemReset();
    assert(!strcmp(g_service.http.ca_file, "UFS:enrollment_ca_v1.pem"));
    assert(g_service.http.ca_pem == abox_enrollment_ca_pem && !g_service.http.ca_verified);
    assert(!PatrolEnrollment_PrepareMqttCa());
    read_ca(ABOX_MQTT_PUBLIC_CA_FILE, (const uint8_t *)abox_mqtt_public_ca_pem,
            sizeof(abox_mqtt_public_ca_pem) - 1U);
    PatrolEnrollment_Task();
    assert(PatrolEnrollment_PrepareMqttCa() && !g_service.http.ca_verified);
    enroll = 1;
    PatrolEnrollment_Task();
    read_ca("UFS:enrollment_ca_v1.pem", abox_enrollment_ca_pem, sizeof(abox_enrollment_ca_pem) - 1U);
    PatrolEnrollment_Task();
    assert(g_service.enrollment.state == ABOX_ENROLLMENT_HTTP);
    assert(!strcmp(g_service.http.url, "https://enroll.abox.ntiov.com:20443/api/v1/enroll/abox/requests"));
    puts(g_service.http.body);
    PatrolEnrollment_AfterModemReset();
}

uint32_t CloudPort_Now(void) { return UINT32_MAX; }
uint8_t TimeBase_FormatUtcMs(char *out, uint16_t size)
{ return snprintf(out, size, "18446744073709551615") < size; }
ABoxClockSnapshot TimeBase_GetSnapshot(void) { return (ABoxClockSnapshot){0}; }
uint8_t MqttRuntime_ActiveTls(void) { return 0; }
MQTT_CoreState_t MQTT_Core_GetState(void) { return MQTT_CORE_ST_RECONNECT_WAIT; }
uint8_t BootState_Load(BootStateRecord_t *record)
{
    memset(record, 0, sizeof(*record));
    record->stable_slot = record->candidate_slot = record->trial_fail_count = UINT8_MAX;
    record->state = BOOT_STATE_INSTALL_PENDING;
    memset(record->image_version, 'T', sizeof(record->image_version) - 1U);
    return 1;
}
int ABoxBootV2_DescriptorRead(ABoxBootV2Descriptor *d)
{
    strcpy(d->build_version, BOOT_VERSION);
    d->abi_version = ABOX_BOOT_V2_DESCRIPTOR_ABI;
    d->feature_flags = ABOX_BOOT_V2_FEATURE_STATE_V3 | ABOX_BOOT_V2_FEATURE_APP_STAGING |
                       ABOX_BOOT_V2_FEATURE_ROLLBACK_REPORT |
                       (bound.nor ? ABOX_BOOT_V2_FEATURE_NOR_AB : ABOX_BOOT_V2_FEATURE_UFS_AB);
    return 1;
}
int ABoxBootV2_DescriptorValid(const ABoxBootV2Descriptor *d) { return d != NULL; }
const char *ABoxBootV2App_StableSeedSource(void) { return "local_flash"; }
int ABoxBootV2App_IsReady(void) { return 0; }
const char *ABoxBootV2App_Phase(void) { return "DOWNLOADING_DIRECT"; }
const char *ABoxBootV2App_TargetVersion(void) { return ""; }
uint32_t ABoxBootV2App_LastError(void) { return UINT32_MAX; }
void PatrolRuntime_GetDiagnostics(PatrolDiagnosticsSnapshot *d)
{ memset(d, 0, sizeof(*d)); d->can_rx_count = UINT32_MAX; }
uint8_t PatrolRtos_CanStarted(void) { return 0; }
uint8_t PatrolRtos_CanBusOff(void) { return 0; }
uint32_t PatrolRtos_CanRxOverflowCount(void) { return UINT32_MAX; }
uint32_t PatrolRtos_CanLastBusOffMs(void) { return UINT32_MAX; }
uint8_t PatrolRtos_CanRecoverySamples(void) { return UINT8_MAX; }
uint8_t VehiclePowerOutput_IsAvailable(void) { return 0; }
uint8_t VehiclePowerOutput_IsOn(void) { return 0; }

static void check_info(void)
{
    char id[CLOUD_PROTOCOL_REQUEST_ID_SIZE];
    memset(id, '"', sizeof(id) - 1U);
    id[sizeof(id) - 1U] = 0;
    g_cloud.reset_reason = UINT8_MAX;
    CloudMessages_BuildInfoResult(g_cloud.tx_payload, sizeof(g_cloud.tx_payload), 0);
    assert(strstr(g_cloud.tx_payload, "\"otaCaProfile\":\"device-ota-rsa-v1\""));
    assert(CloudMessages_ScheduleResponse("info", id, 200U, "OK", g_cloud.tx_payload, 0));
    CloudMessages_CacheResponse(id, "info", g_cloud.response_payload);
    assert(!strcmp(g_cloud.response_payload, g_cloud.last_response_payload));
    puts(g_cloud.response_payload);
    CloudMessages_BuildInfoResult(g_cloud.tx_payload, sizeof(g_cloud.tx_payload), 1);
    assert(strstr(g_cloud.tx_payload, "\"mqttCaProfile\"") && !strstr(g_cloud.tx_payload, "\"otaCaProfile\""));
}

int main(int argc, char **argv)
{
    const char *current = "https://fw.abox.ntiov.com:20443";
    assert(argc == 2);
    check_ota(current);
    check_ota_targets();
#ifdef ABOX_BOARD_V3
    /* A failed re-open invalidates the previous binding without UFS fallback. */
    nor_failed = 1U;
    OtaService_Init(&g_cloud.at_core);
    assert(!OtaService_IsInitialized());
    nor_failed = 0U;
    check_ota(current);
#endif
    assert(!strcmp(PatrolConfig_Get()->ota_origin, current));
    check_enrollment();
    FILE *page = fopen(argv[1], "rb");
    assert(page && !fseek(page, offsetof(OTA_Info_t, remote_config), SEEK_SET));
    assert(fread(&stored, sizeof(stored), 1U, page) == 1U);
    fclose(page);
    assert(stored.version == 5U && !strcmp(stored.ota_origin, "https://ota.zxwl.ntiov.com:20443"));
    use_flash = 1;
    check_ota(current);
    check_enrollment();
    check_info();
    strcat(stored.ota_origin, "///");
    check_ota(current);
    strcpy(stored.ota_origin, "https://fw.abox.ntiov.com:20443/");
    check_ota(current);
    strcpy(stored.ota_origin, "https://ota.zxwl.ntiov.com:20443/custom");
    check_ota(stored.ota_origin);
    /* A valid page checksum alone does not prove that the field terminates. */
    memset(stored.ota_origin, '/', sizeof(stored.ota_origin));
    memcpy(stored.ota_origin, current, strlen(current));
    PatrolConfig_Load();
    OtaService_Init(&g_cloud.at_core);
    assert(!bound.ota_origin);
    return 0;
}
