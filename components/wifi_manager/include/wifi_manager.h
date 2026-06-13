#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include <stddef.h>

void wifi_manager_init_sta(const char *ssid, const char *password);
bool wifi_manager_is_connected(void);
void wifi_manager_deinit(void);

bool wifi_manager_load_saved_credentials(char *out_ssid, size_t ssid_max, char *out_pass, size_t pass_max);
void wifi_manager_save_credentials(const char *ssid, const char *pass);

#endif