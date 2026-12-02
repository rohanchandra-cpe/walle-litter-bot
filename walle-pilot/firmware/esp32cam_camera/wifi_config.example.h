// Copy this file to wifi_config.h (same folder) and fill in your network.
// wifi_config.h is git-ignored: never commit the real one.
// The ESP32-CAM only supports 2.4 GHz Wi-Fi.
#ifndef WIFI_CONFIG_H
#define WIFI_CONFIG_H

#define WIFI_SSID "YOUR_2_4_GHZ_WIFI_NAME"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define ROS_AGENT_IP "192.168.1.25"   // the computer running the micro-ROS Agent
#define ROS_AGENT_PORT 8888

#endif
