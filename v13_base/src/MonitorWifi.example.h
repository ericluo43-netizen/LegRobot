#pragma once

#define MONITOR_WIFI_SSID "Your 2.4 GHz hotspot"
#define MONITOR_WIFI_PASSWORD "Your hotspot password"

// Example subnet. Match the gateway and mask of your phone hotspot.
#define MONITOR_WIFI_IP IPAddress(172, 20, 10, 14)
#define MONITOR_WIFI_GATEWAY IPAddress(172, 20, 10, 1)
#define MONITOR_WIFI_SUBNET IPAddress(255, 255, 255, 240)
