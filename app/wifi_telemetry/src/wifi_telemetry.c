#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "telemetry.h"
#include <lwip/apps/mqtt.h>
#include <lwip/arch.h>
#include <string.h>

static volatile bool mqtt_connected = 0;
static mqtt_config_t s_config;
static mqtt_config_t *config = NULL;
static char rx_topic[32];
static char rx_buf[64];
static u32_t rx_len;

void mqtt_pub_request_cb(void *arg, err_t result) {
    if (result == ERR_OK) {
        printf("[INFO] Published to broker %s:%d\n", config->ip, config->port);
    }
}

void mqtt_sub_request_cb(void *arg, err_t result) {
    if (result == ERR_OK) {
        printf("[INFO] Subscribed to topic: %s\n", config->telem_topic);
    }
}

void mqtt_incoming_publish_cb(void *arg, const char *topic, u32_t tot_len) {
    LWIP_UNUSED_ARG(arg);
    if (config->log) printf("[INFO] Topic: %s (len: %lu)\n", topic, tot_len);

    snprintf(rx_topic, sizeof(rx_topic), "%s", topic);
    rx_len = 0;
}

void mqtt_incoming_data_cb(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    if (config->log) printf("[INFO] Data: %.*s\n", len, (char *)data);

    if (rx_len + len < sizeof(rx_buf)) {
        memcpy(&rx_buf[rx_len], data, len);
        rx_len += len;
    }

    if (flags & MQTT_DATA_FLAG_LAST) {
        if (strcmp(rx_topic, config->cmd_topic) == 0) {
            /* Handle the complete payload in rx_buf[0..rx_len) */
            mqtt_cmd_rx_cb_t cb = (mqtt_cmd_rx_cb_t)arg;
            cb(rx_buf);
        }
    } 
}

void mqtt_connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status) {
    mqtt_config_t *config = (mqtt_config_t *)arg; 

    if (status == MQTT_CONNECT_ACCEPTED) {
        mqtt_connected = 1;
        printf("[INFO] Connected to broker %s:%d\n", config->ip, config->port);
        mqtt_subscribe(client, config->telem_topic, 0, mqtt_sub_request_cb, NULL);
        mqtt_subscribe(config->client, config->cmd_topic, 1, mqtt_sub_request_cb, NULL);
    } else {
        mqtt_connected = 0;
        printf("[ERROR] MQTT connection failed: %d\n", status);
    }
}

mqtt_config_t *mqtt_setup(const char *ip, uint16_t port, const char *telem_topic, const char *cmd_topic, bool log, mqtt_cmd_rx_cb_t cb) { 
    if (config != NULL) return config;
    config = &s_config;

    cyw43_arch_lwip_begin();
    if (config->client == NULL) config->client = mqtt_client_new();
    config->ip = ip;
    config->port = port;
    config->telem_topic = telem_topic;
    config->cmd_topic = cmd_topic;
    config->log = log;
    config->cb = cb;

    mqtt_set_inpub_callback(config->client, mqtt_incoming_publish_cb, mqtt_incoming_data_cb, cb);
    cyw43_arch_lwip_end();

    return config;
}

void mqtt_connect(mqtt_config_t *config) {
    if (mqtt_connected) return;

    ip_addr_t broker_ip;
    ipaddr_aton(config->ip, &broker_ip);

    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.client_id = "pico_w";
    ci.keep_alive = 60;

    if (config->log) {
        printf("[INFO] Attempting to connect to broker at %s:%d\n", config->ip, config->port);
    }
    cyw43_arch_lwip_begin();
    mqtt_client_connect(config->client, &broker_ip, config->port,
        mqtt_connection_cb, config, &ci);
    cyw43_arch_lwip_end();
}

void mqtt_pub(mqtt_config_t *config, const void *payload, u16_t payload_len) {
    cyw43_arch_lwip_begin();
    if (config->log) {
        mqtt_publish(config->client, config->telem_topic, payload, payload_len, 0, 0, 
            mqtt_pub_request_cb, NULL);
    } else {
        mqtt_publish(config->client, config->telem_topic, payload, payload_len, 0, 0, 
            NULL, NULL);
    }
    cyw43_arch_lwip_end();
}

u8_t mqtt_status(mqtt_config_t *config) {
    return mqtt_connected;
}

void mqtt_wifi_disconnect(mqtt_config_t *config) {
    /* Keep the client allocated so mqtt_connect() can reuse it on reconnect. */
    cyw43_arch_lwip_begin();
    mqtt_disconnect(config->client);
    cyw43_arch_lwip_end();
    mqtt_connected = 0;
}