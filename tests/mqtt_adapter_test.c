#include "mqtt_core.h"
#ifdef ABOX_MQTT_DEVICE_CA_SUPPORTED
#include "mqtt_runtime.h"
#endif
#include "abox_boot_v2_services.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#undef assert
#define assert(check) do { if (!(check)) { \
    fprintf(stderr, "check failed %s:%d: %s\n", __FILE__, __LINE__, #check); \
    exit(1); \
} } while (0)

static ABoxEc800At at;
static uint32_t now_ms;
static char command[256];
static unsigned messages, revoked;
static char last_topic[128], last_payload[64];
static char full_payload[MQTT_CORE_PUBLISH_CAPACITY];
static unsigned full_payload_sent;

uint32_t HAL_GetTick(void) { return now_ms; }
static uint32_t tick(void *context) { (void)context; return now_ms; }
static int write_bytes(void *context, const uint8_t *bytes, uint16_t length,
                       uint32_t timeout)
{
    (void)context; (void)timeout;
    if (length == sizeof(full_payload) - 1U) {
        assert(!memcmp(bytes, full_payload, length));
        ++full_payload_sent;
    }
    if (length >= 2U && bytes[0] == 'A' && bytes[1] == 'T') {
        assert(length < sizeof(command));
        memcpy(command, bytes, length);
        command[length] = 0;
        if (!strncmp(command, "AT+QMTCONN", 10U)) {
            assert(strstr(command, "\"patrol-2\""));
            assert(strstr(command, "\"user\",\"pass\""));
        }
        if (!strncmp(command, "AT+QMTSUB", 9U))
            assert(strstr(command, "\"a/c\""));
    }
    return 1;
}
static void message(const char *topic, const char *payload)
{
    ++messages;
    snprintf(last_topic, sizeof(last_topic), "%s", topic);
    snprintf(last_payload, sizeof(last_payload), "%s", payload);
}
static void network_changed(void) { ++revoked; }
static void feed(const char *bytes)
{
    ABoxEc800At_Feed(&at, (const uint8_t *)bytes, (uint16_t)strlen(bytes));
}
static void cycle(void)
{
    MQTT_Core_Task();
    ABoxEc800At_Task(&at);
}
static void answer(const char *expected, const char *reply)
{
    unsigned i;
    for (i = 0U; i < 4U && !command[0]; ++i) cycle();
    assert(!strncmp(command, expected, strlen(expected)));
    command[0] = 0;
    feed(reply);
    ++now_ms;
    cycle();
}
int main(void)
{
    ABoxEc800AtPort at_port = {0};
    ABoxBootV2Ec800Adapter ota_adapter = {0};
    ABoxBootV2AppPort ota_port = {0};
    MQTT_CoreConfig_t core = {0};
    ABoxMqttConfig config = {.host = "broker.example", .port = 1883U,
                            .username = "user", .password = "pass"};
    at_port.tick_ms = tick;
    at_port.write = write_bytes;
    assert(ABoxEc800At_Init(&at, &at_port));
    strcpy(core.client_id, "patrol-1");
    strcpy(core.sub_topics[0], "a/b");
    core.sub_topic_count = 1U;
    MQTT_Core_Init(&core, message);
    memset(&core, 0, sizeof(core)); /* The adapter owns its copied strings. */
    assert(MQTT_Core_SetClientId("patrol-2"));
    {
        char topic[8] = "a/c";
        const char *topics[] = {topic};
        MQTT_Core_SetTopics(topics, 1U, "unused/default");
        memset(topic, 0, sizeof(topic));
    }
    MQTT_Core_SetNetworkChangedCallback(network_changed);
    /* OTA borrows the product bridge; AT initialization alone is insufficient. */
    assert(!ABoxBootV2Ec800Adapter_BindServices(&ota_adapter, &at,
                                               MQTT_Core_Bridge(), &ota_port));
    MQTT_Core_SetAtCore(&at);
    assert(MQTT_Core_Bridge()->transport.buffers.publish_capacity == MQTT_CORE_PUBLISH_CAPACITY);
    assert(ABoxBootV2Ec800Adapter_BindServices(&ota_adapter, &at,
                                              MQTT_Core_Bridge(), &ota_port));
    assert(ota_port.tick_ms(ota_port.context) == now_ms);
    assert(ota_port.transfer_buffer && ota_port.transfer_buffer_size >= 1024U);
#ifdef ABOX_MQTT_DEVICE_CA_SUPPORTED
    ABoxMqttConfig cert = config;
    cert.host = "zxwl.ntiov.com";
    cert.tls_enabled = 1U;
    assert(MQTT_Core_ApplyRuntimeConfig(&cert));
    assert(MQTT_Core_Bridge()->transport.config.ca_retry_context == PATROL_MQTT_TLS_CONTEXT);
    cert.host = "mqtt-device.zxwl.ntiov.com";
    assert(MQTT_Core_ApplyRuntimeConfig(&cert));
    assert(MQTT_Core_Bridge()->transport.config.ca_retry_context == 0U);
#endif
    assert(MQTT_Core_ApplyRuntimeConfig(&config));
    MQTT_Core_SetSecurityReady(1U);
    MQTT_Core_SetPaused(0U);
    answer("ATE0", "OK\r\n");
    answer("AT+QMTCFG", "OK\r\n");
    answer("AT+CEREG?", "+CEREG: 0,1\r\nOK\r\n");
    answer("AT+CGATT?", "+CGATT: 1\r\nOK\r\n");
    answer("AT+QIACT?", "+QIACT: 1,1,1\r\nOK\r\n");
    answer("AT+QMTOPEN", "OK\r\n+QMTOPEN: 0,0\r\n");
    answer("AT+QMTCONN", "OK\r\n+QMTCONN: 0,0,0\r\n");
    answer("AT+QMTSUB", "OK\r\n+QMTSUB: 0,1,0,1\r\n");
    cycle();
    assert(MQTT_Core_IsReady());
    feed("+QMTRECV: 0,0,\"a/b\",4,te");
    ++now_ms;
    cycle();
    assert(!messages);
    feed("st\r\n");
    assert(messages == 1U && !strcmp(last_topic, "a/b") &&
           !strcmp(last_payload, "test"));
    memset(full_payload, 'x', sizeof(full_payload) - 1U);
    assert(MQTT_Core_Publish("a/c", full_payload, 1U));
    answer("AT+QMTPUBEX=", "> ");
    assert(full_payload_sent == 1U);
    feed("\r\n+QMTPUBEX: 0,1,0\r\n");
    cycle();
    assert(MQTT_Core_GetPubOkSeq() == 1U);
    feed("+QMTSTAT: 0,1\r\n");
    cycle();
    assert(!MQTT_Core_IsReady() && revoked == 1U);
    MQTT_Core_SetPaused(1U);
    assert(MQTT_Core_Stop(now_ms) == 0);
    answer("AT+QMTDISC", "+QMTDISC: 0,0\r\n");
    answer("AT+QMTCLOSE", "+QMTCLOSE: 0,0\r\n");
    now_ms += 1500U;
    cycle();
    assert(MQTT_Core_Stop(now_ms) == 1);
    assert(MQTT_Core_BorrowWorkspace());
    MQTT_Core_ReturnWorkspace();
    MQTT_Core_SetPaused(0U);
    assert(!MQTT_Core_IsReady());
    cycle();
    assert(!strncmp(command, "ATE0", 4U));
    puts("mqtt_adapter_test passed");
    return 0;
}
