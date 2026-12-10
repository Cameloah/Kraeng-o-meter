//
// Created by Cameloah on 21.01.2022.
//

#pragma once

#include <Arduino.h>


#define DISPLAY_MANAGER_CENTER_X                120
#define DISPLAY_MANAGER_CENTER_Y                120

#define DISPLAY_MANAGER_DISPLAY_SIZE            240

#define ART_2DFRAME_MAX_RAD                     (DISPLAY_MANAGER_DISPLAY_SIZE / 2.0 - 10)
#define ART_2DFRAME_DESC_DISTANCE_X             60
#define ART_2DFRAME_DESC_DISTANCE_y             10

#define ART_2DFRAME_DESC_X_LIMIT                105
#define ART_2DFRAME_DESC_Y_LIMIT                75

#define ART_PRINT_TEXTFIELD_WIDTH               210
#define ART_PRINT_TEXTFIELD_HEIGHT              100
#define ART_PRINT_HOLD_MSEC                     5000
#define ART_PRINT_NUM_LINES                     3

#define DISPLAY_MANAGER_WARING_BLINK_FREQ       1

#define ART_STATUS_MAX_DETAILS                  4
#define ART_STATUS_HOLD_MSEC                    10000

void display_manager_init();
void display_manager_update();
void display_manager_print(const char c[]);

/// \brief shows a title (large font) and up to ART_STATUS_MAX_DETAILS lines (small font) in the text field
/// \param hold_ms how long the text field stays on screen
void display_manager_show_status(const char* title, const String details[], uint8_t count,
                                 uint32_t hold_ms = ART_STATUS_HOLD_MSEC);