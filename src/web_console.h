// web_console.h - Built-in HTTP diagnostic console served from the ESP32 itself.
//
// When connected to the ESP32-OBDII WiFi AP, open http://192.168.0.10 in any
// browser to get a full test console: AT command sender, preset buttons,
// init-sequence runner, CAN frame capture, and live status — no app needed.
#pragma once
#include <Arduino.h>

void webConsoleBegin();
