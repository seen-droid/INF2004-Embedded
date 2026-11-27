#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "lwip/apps/mqtt.h"

typedef void (*mqtt_cmd_rx_cb_t)(const char *data);

typedef enum {
    /** Re-initiate auto-drive */
    MQTT_CMD_AUTO   = 0,
    /** Command to move foward */
    MQTT_CMD_F      = 1,
    /** Command to u-turn */
    MQTT_CMD_UT     = 2,
    /** Command to turn left */
    MQTT_CMD_L      = 3,
    /** Command to turn right */
    MQTT_CMD_R      = 4,
    /** Command to stop */
    MQTT_CMD_S      = 5
} mqtt_cmd_t;

struct mqtt_config_s {
    mqtt_client_t *client;
    const char *ip;
    uint16_t port;
    const char *telem_topic;
    const char *cmd_topic;
    bool log;
    mqtt_cmd_rx_cb_t cb;
} typedef mqtt_config_t;

mqtt_config_t *mqtt_setup(const char *ip, uint16_t port, const char *telem_topic, const char *cmd_topic, bool log, mqtt_cmd_rx_cb_t cb);
void mqtt_connect(mqtt_config_t *config);
void mqtt_pub(mqtt_config_t *config, const void *payload, u16_t payload_len);
u8_t mqtt_status(mqtt_config_t *config);

/** Call this function when the Wi-Fi connection drops, or if you want to manually disconnect. */
void mqtt_wifi_disconnect(mqtt_config_t *config);

#endif