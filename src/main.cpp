#include <Arduino.h>
#include <Wire.h>
#include "BasicLinearAlgebra.h"

#include "tools/loop_timer.h"
#include "linalg_core.h"
#include <ProjectUtils.h>
#include <WiFi.h>
#include "device_manager.h"
#include "display_manager.h"
#include "user_interface.h"
#include "calibration_page.h"
#include "version.h"




/* Changelog:
 * - 2.2.0 web dashboard and calibration page, network status on the display
        - home page with tilt, thresholds and settings; calibration page (housing first, then ship)
        - start screen shows firmware version, WiFi and IP address
        - updated ProjectUtils-esp32 to v2.5.0
 * - 2.1.1 bugfixes
        - commands without their argument no longer crash the device
        - commands work with CRLF line endings (PlatformIO monitor)
        - inverted calibration check in the serial stream
        - display no longer reads past its image buffer; no 1 s freeze after every command
        - input validation for filter strength, thresholds and matrices
 * - 2.1.0 updated ProjectUtils-esp32 to v2.4.0
        - web pages (settings, update, console, device info) embedded in the firmware, no SPIFFS image
        - web console moved from /webserial to /console
        - admin password, static IP and access point settings on the settings page
 * - 2.0.0 added ProjectUtils-esp32 library
        new features:
        - wifi handler for connection and configuration
        - ramlog for error handling
        - github update handler
        - webserial monitor for debugging
        - new memory module for configuration data
        - time module for time stamps and conversions
 * - 1.1.0 ability to update firmware automatically from github
 * - 1.0.1 minor improvements such as ability to cancel calibration procedure
 *      and several minor bugfixes
 * - 1.0.0 basic readout adapted from adafruit mpu6050 example
 *      display data and interface via serial comm
 *      calculates rot matrices from sensor to device housing and from device to ship during calibration
*/

pu::Config config;

/// shows firmware version and how to reach the device on the display
void show_network_status() {
    char version[16];
    config.firmwareVersion.format(version, sizeof(version));

    String details[ART_STATUS_MAX_DETAILS];
    uint8_t count = 0;
    details[count++] = String("Firmware ") + version;

    if (ProjectUtils.wifi().isConnected()) {
        details[count++] = "WLAN: " + WiFi.SSID();
        details[count++] = "IP: " + WiFi.localIP().toString();
        details[count++] = ProjectUtils.wifi().hostname() + ".local";
    } else if (ProjectUtils.wifi().portalActive()) {
        details[count++] = "Kein WLAN. Einrichtung ueber:";
        details[count++] = WiFi.softAPSSID();
        details[count++] = "http://" + WiFi.softAPIP().toString();
    } else {
        details[count++] = "Kein WLAN";
    }

    display_manager_show_status("Kraeng-o-Meter", details, count);
}

// debug and system control options
#define SYSCTRL_LOOPTIMER               // enable loop frequency control, remember to also set the loop freq in the loop_timer.h

void setup() {
    delay(1000);
    // Setup serial communication
    Serial.begin(115200);

    // Initialize modules
    linalg_core_init();
    device_manager_init();
    display_manager_init();
    display_manager_print("Initialisiere...");

    config.deviceName = "Kraeng-o-Meter";
    config.firmwareVersion = pu::Semver{FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH};
    config.apMode = pu::ApMode::Always;
    config.apTimeoutMs = 300000;            // 5 min
    config.wifiConnectTimeoutMs = 5000;
    config.githubRepo = GITHUB_REPO;
    config.githubFirmwareAsset = GITHUB_FW_BIN;
    ProjectUtils.begin(config);
    ui_web_init();
    calibration_page_init();
    

    ui_info();  // firmware, network and log on the console
    show_network_status();
    

    delay(100);
}

void loop() {
    // save t_0 time stamp in loop_timer
    t_0 = micros();

    ui_serial_comm_handler();
    ProjectUtils.loop();

    // WiFi connected later than during start-up (or again after a loss): show the new address
    static bool wifi_connected = ProjectUtils.wifi().isConnected();
    if (ProjectUtils.wifi().isConnected() != wifi_connected) {
        wifi_connected = !wifi_connected;
        if (wifi_connected)
            show_network_status();
    }

    // calculate angles
    if (enable_measurements)
        calculate_tiltangle_x_y(device_manager_get_accel_raw(), angles_x_y);

    if (enable_serial_stream) {
        switch (config_data.getInt("state_mode")) {
            case 0:
                ProjectUtils.console().print("Sensorkoordinaten, ");
                break;

            case 1:
                if (get_calibration_state() == 2) {
                    ProjectUtils.console().println("Nicht möglich. Gehäusekoordinatensystem nicht kalibriert.");
                    put_state_mode(0);
                    delay(2000);
                    break;
                }
                ProjectUtils.console().print("Gehäusekoordinaten, ");
                break;

            case 2:
                if (get_calibration_state() == 2) {
                    ProjectUtils.console().println("Nicht möglich. Gehäusekoordinatensystem nicht kalibriert.");
                    put_state_mode(0);
                    delay(2000);
                    break;
                }
                else if (get_calibration_state() == 1){
                    ProjectUtils.console().println("Nicht möglich. Schiffskoordinatensystem nicht kalibriert.");
                    put_state_mode(1);
                    delay(2000);
                    break;
                }
                ProjectUtils.console().print("Schiffskoordinaten, ");
                break;

            default:
                break;
        }

        ProjectUtils.console() << "Neigung um Achse X: " << angles_x_y[0] << "°, Y: " << angles_x_y[1] << "° ";

        if (enable_serial_verbose) {
#ifdef SYSCTRL_LOOPTIMER
            ProjectUtils.console() << "Main loop freq: " << loop_timer_get_loop_freq() << "Hz ";
#endif
        }

        ProjectUtils.console() << "\n";
    }

    device_manager_check_warning();
    display_manager_update();
    loop_timer++;   // iterate loop timer to track loop frequency

#ifdef SYSCTRL_LOOPTIMER
    // keep loop at constant cycle frequency
    loop_timer_check_cycle_freq();
#endif
}