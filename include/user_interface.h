//
// Created by Cameloah on 19.01.2022.
//

#pragma once

#include <Arduino.h>


extern bool enable_serial_stream;
extern bool enable_serial_verbose;
extern bool enable_measurements;

/// delimiters for splitting user input into words; '\r' covers terminals sending CRLF
#define UI_DELIMITERS " \r\n"

/// \brief discards all pending console input without waiting
void ui_flush_input();

/// \brief reads the pending console input into buffer (always null-terminated, truncated to capacity)
///        and discards the rest
/// \return number of characters read
size_t ui_read_input(char* buffer, size_t capacity);

/// \brief waits for console input, keeping WiFi, OTA and the web console running, then reads it
/// \return number of characters read
size_t ui_wait_input(char* buffer, size_t capacity);

/// \brief declares the web dashboard (home page) with live angles and settings; call after ProjectUtils.begin()
void ui_web_init();

/// \brief writes out info such as firmware version
String ui_info();

/// \brief checks for user input via serial comm and offers commands for accessing internal features
void ui_serial_comm_handler();