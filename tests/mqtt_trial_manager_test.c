#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mqtt_trial_manager.h"
#include "mqtt_trial_persistent.h"
#include "mqtt_runtime.h"
#include "mqtt_core.h"
#include "abox_mqtt_device_ca.h"
#include "../app/Core/User/cloud/src/cloud_commands.c"

static ABoxMqttConfig active = {"plain", 19683, "u", "p", 0, 0, {0}};
static ABoxMqttConfig staged;
static uint32_t pub_sequence;
static unsigned activations, restores;
static unsigned saves;
static unsigned stages;
static unsigned fail_save;
static unsigned fail_restore;
static MqttRuntimeState runtime_state = ABOX_MQTT_RUNTIME_READY;
static int first_stop_result;
static PatrolRemoteConfigV5_t persisted;
static PatrolRemoteConfigV5_t flash_config;
static ABoxTlsCredentials persisted_credentials, flash_credentials;
const ABoxTlsCredentials *PatrolConfig_MqttCredentials(void) { return &persisted_credentials; }
void PatrolConfig_Load(void) { persisted=flash_config; persisted_credentials=flash_credentials; }
uint8_t PatrolConfig_WriteMqttSnapshot(const PatrolRemoteConfigV5_t *c, const ABoxTlsCredentials *credentials)
{ saves++; if (fail_save) { fail_save=0; return 0; } flash_config=*c; flash_credentials=*credentials; return 1; }
static char identity[32];

const PatrolRemoteConfigV5_t *PatrolConfig_Get(void) { return &persisted; }
uint8_t PatrolConfig_IsCloudReady(const PatrolRemoteConfigV5_t *c) { return c && c->vid[0] && c->mqtt_host[0]; }
uint8_t PatrolConfig_IsVidValid(const char *vid)
{
    if (!vid || !vid[0]) return 0;
    unsigned i;
    for (i = 0; i < 32 && vid[i]; ++i) {
        unsigned char c = (unsigned char)vid[i];
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) return 0;
    }
    return i < 32;
}
uint8_t PatrolMqttConfig_FromV5(const PatrolRemoteConfigV5_t *c, ABoxMqttConfig *out)
{
    if (!c || !out) return 0;
    *out = (ABoxMqttConfig){c->mqtt_host,c->mqtt_port,c->mqtt_username,c->mqtt_password,
                            c->mqtt_tls_enabled,c->mqtt_tls_profile_id,{0}};
    out->tls_credentials = persisted_credentials;
    return 1;
}
uint8_t PatrolConfig_Save(const PatrolRemoteConfigV5_t *c)
{ saves++; if (fail_save) { fail_save=0; return 0; } persisted=*c; return 1; }
uint8_t CloudService_ApplyMqttIdentity(const char *vid)
{ strcpy(identity, vid); return 1; }

int MqttRuntime_StageRamCandidate(const ABoxMqttConfig *c)
{ stages++; staged = *c; return 1; }
int MqttRuntime_ActivateStagedCandidate(uint32_t now)
{ (void)now; activations++; return 1; }
int MqttRuntime_StopFirst(void) { return first_stop_result; }
int MqttRuntime_RestoreRamActive(const ABoxMqttConfig *c, uint32_t now)
{ (void)now; active = *c; restores++; return !fail_restore; }
int MqttRuntime_IsReady(void) { return 1; }
MqttRuntimeState MqttRuntime_State(void) { return runtime_state; }
const ABoxMqttConfig *MqttRuntime_ActiveConfig(void) { return &active; }
const ABoxMqttConfig *MqttRuntime_StagedConfig(void) { return &staged; }
void MqttRuntime_BlockForRestoreFailure(void) { assert(0); }
uint8_t MQTT_Core_IsReady(void) { return 1; }
uint32_t MQTT_Core_GetPubOkSeq(void) { return pub_sequence; }

CloudContext g_cloud;
static uint16_t response_code;
static const char *response_message;
uint32_t CloudPort_Now(void) { return 1200U; }
uint8_t BootState_Load(BootStateRecord_t *state) { (void)state; return 0U; }
uint8_t OtaService_IsBusy(void) { return 0U; }
int TimeSync_OnMessage(const char *topic, const char *payload) { (void)topic; (void)payload; return 0; }
uint8_t MqttRuntime_ActiveTls(void) { return active.tls_enabled; }
void AppLog_Printf(AppLogLevel_t level, const char *tag, const char *format, ...)
{ (void)level; (void)tag; (void)format; }
void CloudMessages_CopyString(char *dst, uint16_t size, const char *src)
{ (void)snprintf(dst, size, "%s", src); }
uint8_t CloudMessages_ScheduleResponse(const char *topic, const char *id, uint16_t code,
    const char *message, const char *result, uint8_t reboot)
{
    (void)topic; (void)result;
    assert(!strcmp(id, "ca-rename") && !reboot);
    response_code = code;
    response_message = message;
    return 1U;
}
void CloudMessages_ScheduleSimpleError(const char *topic, const char *id, uint16_t code, const char *message)
{ (void)CloudMessages_ScheduleResponse(topic, id, code, message, NULL, 0U); }

/* The config dispatcher also links unrelated maintenance handlers. */
int ABoxCloudService_QueueResponse(ABoxCloudService *service, const char *id, int sync_state)
{ (void)service; (void)id; (void)sync_state; assert(0); return 0; }
void CloudCommands_HandlePublicControl(const char *topic, const char *payload)
{ (void)topic; (void)payload; assert(0); }
const char *Patrol_AppFwVersion(void) { assert(0); return NULL; }
uint8_t OtaService_IsReady(void) { assert(0); return 0U; }
uint8_t OtaService_Start(const CloudProtocolRequest_t *request) { (void)request; assert(0); return 0U; }
uint32_t OtaService_LastError(void) { assert(0); return 0U; }
void CloudMessages_BuildInfoResult(char *out, uint16_t size, uint8_t mqtt_only)
{ (void)out; (void)size; (void)mqtt_only; assert(0); }
void CloudMessages_BuildCalibrationResult(char *out, uint16_t size) { (void)out; (void)size; assert(0); }
void CloudMessages_PrepareLogSnapshot(const char *id) { (void)id; assert(0); }
uint32_t AppLog_GetMqttDroppedCount(void) { assert(0); return 0; }
void PatrolRuntime_GetDiagnostics(PatrolDiagnosticsSnapshot *snapshot) { (void)snapshot; assert(0); }
uint8_t PatrolDiagnostics_FormatCanJson(const PatrolDiagnosticsSnapshot *snapshot,
    uint8_t off, uint8_t active_off, uint32_t overflow, uint32_t can1, uint32_t can2, char *out, uint16_t size)
{
    (void)snapshot; (void)off; (void)active_off; (void)overflow;
    (void)can1; (void)can2; (void)out; (void)size; assert(0); return 0U;
}
uint8_t PatrolRtos_CanBusOff(void) { assert(0); return 0U; }
uint8_t PatrolRtos_CanBusOffActive(void) { assert(0); return 0U; }
uint32_t PatrolRtos_CanRxOverflowCount(void) { assert(0); return 0U; }
uint32_t PatrolRtos_CanRawRxCount(uint8_t bus) { (void)bus; assert(0); return 0U; }
uint8_t PatrolRuntime_ResetFault(void) { assert(0); return 0U; }
int PatrolPowerLedger_StorageBusy(void) { assert(0); return 0; }
uint8_t CenterCalibration_Start(void) { assert(0); return 0U; }
uint8_t CenterCalibration_KeepAlive(const char *id) { (void)id; assert(0); return 0U; }
uint8_t CenterCalibration_Jog(const char *id, int16_t delta)
{ (void)id; (void)delta; assert(0); return 0U; }
uint8_t CenterCalibration_Commit(const char *id) { (void)id; assert(0); return 0U; }
uint8_t CenterCalibration_Cancel(const char *id) { (void)id; assert(0); return 0U; }
uint8_t CenterCalibration_Format(char *out, uint16_t size) { (void)out; (void)size; assert(0); return 0U; }
uint8_t CenterCalibration_FormatDiagnostics(char *out, uint16_t size)
{ (void)out; (void)size; assert(0); return 0U; }
uint8_t RemoteService_FormatNetworkState(char *out, uint16_t size) { (void)out; (void)size; assert(0); return 0U; }
uint8_t MqttRuntime_ActiveClient(void) { assert(0); return 0U; }
uint8_t MqttRuntime_ActiveContext(void) { assert(0); return 0U; }

static void to_verifying(uint32_t now)
{
    MqttTrialManager_Accepted(now);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_PREPARING);
    MqttTrialManager_Poll(now);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_PREPARED, now+1);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_CONNECTING);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_CONNECTED, now+2);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_SUBSCRIBING);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_READY, now+3);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_VERIFYING);
}

static CloudProtocolRequest_t device_ca_vid_request(void)
{
    memset(&g_cloud, 0, sizeof(g_cloud));
    strcpy(g_cloud.topic_config_cmd, "/test/config");
    persisted = (PatrolRemoteConfigV5_t){0};
    strcpy(persisted.vid, "PATROL-OLD");
    strcpy(persisted.mqtt_host, ABOX_MQTT_DEVICE_PRIMARY_HOST);
    strcpy(persisted.mqtt_username, "fixture-user");
    strcpy(persisted.mqtt_password, "fixture-pass");
    persisted.mqtt_port = ABOX_MQTT_DEVICE_PORT;
    persisted.mqtt_tls_enabled = 1U;
    persisted.mqtt_tls_profile_id = PATROL_MQTT_TLS_PROFILE_DEFAULT;
    flash_config = persisted;
    persisted_credentials = (ABoxTlsCredentials){.mode = ABOX_TLS_AUTH_CA};
    flash_credentials = persisted_credentials;
    assert(PatrolMqttConfig_FromV5(&persisted, &active));
    strcpy(identity, persisted.vid);
    response_code = 0U;
    MqttTrialManager_Init();

    CloudProtocolRequest_t request = {.action = CLOUD_PROTOCOL_ACTION_SET_MQTT};
    strcpy(request.request_id, "ca-rename");
    strcpy(request.mqtt_vid, "PATROL-RENAMED");
    strcpy(request.mqtt_host, persisted.mqtt_host);
    strcpy(request.mqtt_username, persisted.mqtt_username);
    strcpy(request.mqtt_password, persisted.mqtt_password);
    request.mqtt_port = persisted.mqtt_port;
    request.mqtt_device_ca = request.mqtt_tls_enabled = 1U;
    request.mqtt_tls_profile_id = persisted.mqtt_tls_profile_id;
    return request;
}

static void test_device_ca_vid_trial(int fail_write)
{
    CloudProtocolRequest_t request = device_ca_vid_request();
    PatrolRemoteConfigV5_t expected = persisted;
    unsigned writes_before = saves;
    char payload[512];
    int length = snprintf(payload, sizeof(payload),
        "{\"version\":\"2.0\",\"timestamp\":1,\"data\":{\"requestId\":\"%s\","
        "\"command\":\"internal_config\",\"params\":{\"action\":\"set_mqtt\","
        "\"mqttCaProfile\":\"" ABOX_MQTT_DEVICE_CA_PROFILE "\",\"vid\":\"%s\",\"host\":\"%s\",\"port\":%u,"
        "\"username\":\"%s\",\"password\":\"%s\",\"tlsEnabled\":true,\"tlsProfileId\":%u}}}",
        request.request_id, request.mqtt_vid, request.mqtt_host, request.mqtt_port,
        request.mqtt_username, request.mqtt_password, request.mqtt_tls_profile_id);
    assert(length > 0 && (size_t)length < sizeof(payload));
    CloudCommands_OnMessage(g_cloud.topic_config_cmd, payload);
    assert(response_code == 202U && !strcmp(response_message, "MQTT_CANDIDATE_TESTING"));
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_WAIT_ACCEPT);
    assert(saves == writes_before && !strcmp(identity, "PATROL-OLD"));
    assert(staged.tls_credentials.mode == ABOX_TLS_AUTH_CA);
    assert(!strcmp(staged.host, expected.mqtt_host) && staged.port == expected.mqtt_port);
    assert(!strcmp(staged.username, expected.mqtt_username) && !strcmp(staged.password, expected.mqtt_password));

    to_verifying(1200U);
    assert(!strcmp(identity, "PATROL-RENAMED") && !strcmp(flash_config.vid, "PATROL-OLD"));
    MqttTrialManager_OnHeartbeatProof(pub_sequence, 1204U);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_VERIFYING && saves == writes_before);
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 1205U);
    fail_save = fail_write;
    MqttTrialManager_Poll(1206U);
    if (fail_write) {
        assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORING);
        MqttTrialManager_Poll(1207U);
        assert(!strcmp(identity, "PATROL-OLD") && active.tls_credentials.mode == ABOX_TLS_AUTH_CA);
        MqttTrialManager_OnHeartbeatProof(++pub_sequence, 1208U);
        assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_FAILED && saves == writes_before + 2U);
    } else {
        assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTED && saves == writes_before + 1U);
        strcpy(expected.vid, request.mqtt_vid);
    }
    assert(!memcmp(&flash_config, &expected, sizeof(expected)));
    assert(!memcmp(&persisted, &expected, sizeof(expected)) && flash_credentials.mode == ABOX_TLS_AUTH_CA);
}

static void expect_device_ca_vid_rejected(const CloudProtocolRequest_t *request)
{
    unsigned stages_before = stages, writes_before = saves;
    handle_config_request(request);
    assert(response_code == 409U && !strcmp(response_message, "MQTT_IDENTITY_MISMATCH"));
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_IDLE && stages == stages_before && saves == writes_before);
    assert(!strcmp(identity, "PATROL-OLD") && !strcmp(persisted.vid, identity));
}

static void test_device_ca_vid_rejections(void)
{
    CloudProtocolRequest_t request = device_ca_vid_request();
    active.tls_credentials.mode = ABOX_TLS_AUTH_PSK;
    expect_device_ca_vid_rejected(&request);
    request = device_ca_vid_request();
    persisted_credentials.mode = ABOX_TLS_AUTH_PSK;
    expect_device_ca_vid_rejected(&request);
    request = device_ca_vid_request();
    persisted.mqtt_tls_enabled = 0U;
    expect_device_ca_vid_rejected(&request);

    request = device_ca_vid_request();
    strcpy(request.mqtt_host, ABOX_MQTT_DEVICE_HOST);
    expect_device_ca_vid_rejected(&request);
    request = device_ca_vid_request();
    --persisted.mqtt_port;
    active.port = persisted.mqtt_port;
    expect_device_ca_vid_rejected(&request);
    request = device_ca_vid_request();
    strcpy(request.mqtt_username, "different-user");
    expect_device_ca_vid_rejected(&request);
    request = device_ca_vid_request();
    strcpy(request.mqtt_password, "different-password");
    expect_device_ca_vid_rejected(&request);
}

int main(void)
{
    ABoxMqttConfig tls = {"tls", 19688, "u", "p", 1, 0, {0}};
    ABoxMqttConfig plain = {"plain", 19683, "u", "p", 0, 0, {0}};
    MqttTrialManager_Init();
    assert(MqttTrialManager_Stage(&tls, 11, 100));
    to_verifying(100);
    assert(!MqttTrialManager_Stage(&plain, 12, 105));
    assert(activations == 1);
    MqttTrialManager_OnHeartbeatProof(pub_sequence, 106);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_VERIFYING);
    active = tls;
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 107);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTING);
    MqttTrialManager_Poll(108);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTED);

    assert(MqttTrialManager_Stage(&plain, 13, 200));
    to_verifying(200);
    MqttTrialManager_Cancel(204);
    MqttTrialManager_Poll(204);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORING && restores == 1);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_READY, 205);
    MqttTrialManager_OnHeartbeatProof(pub_sequence, 206);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORING);
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 207);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_FAILED);
    assert(strcmp(active.host, "tls") == 0);
    memset(&persisted, 0, sizeof(persisted));
    strcpy(persisted.vid, "OLD");
    strcpy(persisted.mqtt_host, "plain");
    strcpy(persisted.mqtt_username, "u");
    strcpy(persisted.mqtt_password, "p");
    strcpy(persisted.diag_log_host, "diag.example");
    strcpy(persisted.ota_origin, "https://ota.example");
    persisted.steering_center_count = 12345;
    persisted.mqtt_port = 19683;
    active = plain;
    MqttTrialManager_Init();
    PatrolRemoteConfigV5_t candidate = persisted;
    strcpy(candidate.vid, "NEW");
    strcpy(candidate.mqtt_host, "tls");
    candidate.mqtt_port = 19688;
    candidate.mqtt_tls_enabled = 1;
    PatrolRemoteConfigV5_t bad_candidate = candidate;
    strcpy(bad_candidate.vid, "bad.id");
    unsigned before_stages = stages, before_saves = saves;
    assert(!MqttTrialManager_StagePersistent(&bad_candidate, 30, 300));
    memset(bad_candidate.vid, 'a', sizeof(bad_candidate.vid));
    assert(!MqttTrialManager_StagePersistent(&bad_candidate, 30, 300));
    assert(stages == before_stages && saves == before_saves);
    assert(MqttTrialManager_StagePersistent(&candidate, 30, 300));
    assert(saves == 0 && strcmp(identity, "") == 0);
    to_verifying(300);
    assert(strcmp(identity, "NEW") == 0 && saves == 0);
    active = tls;
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 304);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTING && saves == 0);
    MqttTrialManager_Poll(305);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTED);
    assert(saves == 1 && strcmp(persisted.vid, "NEW") == 0 && persisted.mqtt_tls_enabled == 1);
    assert(strcmp(persisted.diag_log_host, "diag.example") == 0 &&
           strcmp(persisted.ota_origin, "https://ota.example") == 0 &&
           persisted.steering_center_count == 12345);
    MqttTrialManager_Init();
    candidate = persisted;
    strcpy(candidate.vid, "FAIL");
    strcpy(candidate.mqtt_host, "plain");
    candidate.mqtt_tls_enabled = 0;
    assert(MqttTrialManager_StagePersistent(&candidate, 31, 400));
    to_verifying(400);
    active = plain;
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 404);
    fail_save = 1;
    MqttTrialManager_Poll(405);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORING);
    MqttTrialManager_Poll(406);
    assert(strcmp(identity, "NEW") == 0 && strcmp(persisted.vid, "NEW") == 0);
    MqttTrialManager_Init();
    first_stop_result = 0;
    const char *invalid_vid[] = {"", "bad.id", "bad/id", "bad id",
        "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"};
    for (unsigned i = 0; i < sizeof(invalid_vid) / sizeof(invalid_vid[0]); ++i) {
        unsigned before_stages = stages, before_saves = saves;
        ABoxMqttConfig before_staged = staged;
        PatrolRemoteConfigV5_t before_persisted = persisted;
        char before_identity[sizeof(identity)]; memcpy(before_identity, identity, sizeof(identity));
        assert(!MqttTrialManager_StartEnrollment(&plain, invalid_vid[i], 500));
        assert(stages == before_stages && saves == before_saves);
        assert(!memcmp(&before_staged, &staged, sizeof(staged)));
        assert(!memcmp(&before_persisted, &persisted, sizeof(persisted)));
        assert(!memcmp(before_identity, identity, sizeof(identity)));
    }
    assert(MqttTrialManager_StartEnrollment(&plain, "PATROL-NEW", 500));
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_PREPARING);
    MqttTrialManager_Poll(500);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_PREPARED, 501);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_CONNECTED, 502);
    MqttTrialManager_OnRuntimeState(ABOX_MQTT_RUNTIME_READY, 503);
    MqttTrialManager_OnHeartbeatProof(++pub_sequence, 504);
    MqttTrialManager_Poll(505);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTED);
    assert(strcmp(persisted.vid, "PATROL-NEW") == 0 && persisted.reserved0 == 1U);
    MqttTrialManager_Init();
    assert(MqttTrialManager_StartEnrollment(&plain, "PATROL-FAIL", 600));
    MqttTrialManager_Cancel(601);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORING);
    first_stop_result = 1;
    MqttTrialManager_Poll(602);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_FAILED);
    assert(strcmp(persisted.vid, "PATROL-NEW") == 0);
    MqttTrialManager_Init();
    active = plain;
    candidate = persisted;
    strcpy(candidate.mqtt_host, "broker.invalid");
    candidate.mqtt_tls_enabled = 1U;
    assert(MqttTrialManager_StagePersistent(&candidate, 32, 700));
    fail_restore = 1U;
    MqttTrialManager_Accepted(701);
    runtime_state = ABOX_MQTT_RUNTIME_BLOCKED;
    MqttTrialManager_Poll(702);
    MqttTrialManager_Poll(703);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_RESTORE_FAILED);
    assert(strcmp(persisted.vid, "PATROL-NEW") == 0);
    /* Secret and endpoint form one trial snapshot, including save recovery. */
    fail_restore=0; runtime_state=ABOX_MQTT_RUNTIME_READY; active=plain;
    ABoxTlsCredentials key={0}; key.mode=ABOX_TLS_AUTH_PSK; key.generation=1;
    strcpy(key.identity,"host-test.g1"); strcpy(key.secret,"0123456789abcdefghijklmnopqrstuv");
    candidate=persisted; candidate.mqtt_tls_enabled=1;
    MqttTrialManager_Init();
    assert(MqttTrialManager_StagePersistentPsk(&candidate,&key,40,800));
    to_verifying(800); MqttTrialManager_OnHeartbeatProof(++pub_sequence,804);
    MqttTrialManager_Poll(805);
    assert(MqttTrialManager_State()==ABOX_MQTT_TRIAL_COMMITTED);
    assert(persisted_credentials.generation==1 && !memcmp(&persisted_credentials,&key,sizeof(key)));
    MqttTrialManager_Init(); key.generation=2; strcpy(key.identity,"host-test.g2");
    assert(MqttTrialManager_StagePersistentPsk(&candidate,&key,41,900));
    to_verifying(900); MqttTrialManager_OnHeartbeatProof(++pub_sequence,904);
    fail_save=1; MqttTrialManager_Poll(905);
    assert(MqttTrialManager_State()==ABOX_MQTT_TRIAL_RESTORING);
    assert(persisted_credentials.generation==1 && flash_credentials.generation==1);
    /* Migrate an enrolled PSK device using the existing trial proof and account. */
    const ABoxTlsCredentials ca = {.mode=ABOX_TLS_AUTH_CA};
    const PatrolRemoteConfigV5_t previous = persisted;
    candidate = persisted;
    strcpy(candidate.mqtt_host, "mqtt-device.zxwl.ntiov.com");
    candidate.mqtt_port = 19688;
    MqttTrialManager_Init();
    assert(MqttTrialManager_StagePersistentPsk(&candidate,&ca,42,1000));
    to_verifying(1000);
    assert(persisted_credentials.mode == ABOX_TLS_AUTH_PSK);
    MqttTrialManager_OnHeartbeatProof(++pub_sequence,1004);
    MqttTrialManager_Poll(1005);
    assert(MqttTrialManager_State() == ABOX_MQTT_TRIAL_COMMITTED);
    PatrolConfig_Load();
    assert(!strcmp(persisted.mqtt_host,candidate.mqtt_host) && persisted.mqtt_port == 19688);
    assert(!strcmp(persisted.vid,previous.vid) && !strcmp(persisted.mqtt_username,previous.mqtt_username));
    assert(!strcmp(persisted.mqtt_password,previous.mqtt_password) && !memcmp(&persisted_credentials,&ca,sizeof(ca)));
    test_device_ca_vid_trial(0);
    test_device_ca_vid_trial(1);
    test_device_ca_vid_rejections();
    puts("MQTT trial manager: real phases, secret snapshot and failed-save recovery passed");
    return 0;
}
