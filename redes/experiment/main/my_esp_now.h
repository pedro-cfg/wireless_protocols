#ifndef MY_ESP_NOW_H
#define MY_ESP_NOW_H

#ifdef __cplusplus
extern "C" {
#endif

extern const net_driver_t espnow_driver;

#if defined(ROLE_SENSOR)
void espnow_unregister_rx(void);
#elif defined(ROLE_SINK)
void send_flood_start_packet(void);
#endif

#ifdef __cplusplus
}
#endif

#endif
