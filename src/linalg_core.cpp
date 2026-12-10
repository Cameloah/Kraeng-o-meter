//
// Created by Jo Uni on 02/01/2022.
//

#include <Arduino.h>
#include <Wire.h>
#include "BasicLinearAlgebra.h"
#include <cmath>
#include <atomic>
#include <mutex>

#include "linalg_core.h"
#include <ProjectUtils.h>
#include "device_manager.h"
#include "display_manager.h"
#include "user_interface.h"



pu::Settings config_data;

#define LINALG_CORE_REINIT_INTERVAL_MS          10000

Matrix<3, 3> get_rot_mat(const char* key) {
    Matrix<3, 3> mat;
    config_data.getBlob(key, (uint8_t*) &mat, sizeof(mat));
    return mat;
}

void get_threshold(const char* key, float out[2]) {
    config_data.getBlob(key, (uint8_t*) out, 2 * sizeof(float));
}

// ProjectUtils v1 stored every value as a blob; v2 stores ints and bools as native NVS types.
// Read the old blobs once, erase them, and write them back in the new format after loadAll().
struct LegacyValue { const char* key; bool is_bool; bool found; int32_t value; };

static void read_legacy_values_(LegacyValue* values, size_t count) {
    nvs_handle_t handle;
    if (nvs_open("kraengometer", NVS_READWRITE, &handle) != ESP_OK)
        return;
    bool erased = false;
    for (size_t i = 0; i < count; ++i) {
        uint8_t buffer[4] = {0, 0, 0, 0};
        size_t size = values[i].is_bool ? 1 : 4;
        if (nvs_get_blob(handle, values[i].key, buffer, &size) != ESP_OK)
            continue;
        values[i].found = true;
        values[i].value = values[i].is_bool ? (buffer[0] != 0) : *reinterpret_cast<int32_t*>(buffer);
        erased |= nvs_erase_key(handle, values[i].key) == ESP_OK;
    }
    if (erased)
        nvs_commit(handle);
    nvs_close(handle);
}


float length_(Matrix<3> &vector) {
    return std::sqrt(vector(0) * vector(0)
                     + vector(1) * vector(1)
                     + vector(2) * vector(2));
}

Matrix<3> normalize_(Matrix<3> &vector) {
    float length = length_(vector);
    Matrix<3> unit_vector = {vector(0) / length, vector(1) / length, vector(2) / length};
    return unit_vector;
}

Matrix<3> cross_(Matrix<3> &a, Matrix<3> &b) {
    Matrix<3> result = {(a(1) * b(2)) - (a(2) * b(1)),
                            (a(2) * b(0)) - (a(0) * b(2)),
                            (a(0) * b(1)) - (a(1) * b(0))}; // calculate cross product
    return result;
}

void linalg_core_init() {
    // set up memory
    config_data.begin("kraengometer", &ProjectUtils.log());
    config_data.define("ext_warning", false);
    config_data.define("calib_device", false);
    config_data.define("calib_ship", false);
    config_data.define("state_mode", 2);
    config_data.define("filter_factor", 1.0f);

    float threshold_angle_x[2] = {-1, 1};
    float threshold_angle_y[2] = {-1, 1};
    config_data.defineBlob("th_angle_x", (uint8_t*) threshold_angle_x, sizeof(threshold_angle_x));
    config_data.defineBlob("th_angle_y", (uint8_t*) threshold_angle_y, sizeof(threshold_angle_y));

    Matrix<3, 3> rot_mat_1_0;
    Matrix<3, 3> rot_mat_2_1;
    rot_mat_1_0.Fill(0);
    rot_mat_2_1.Fill(0);
    // create identity matrices
    for (int i = 0; i < 3; i++) {
        rot_mat_1_0(i, i) = 1;
        rot_mat_2_1(i, i) = 1;
    }
    config_data.defineBlob("rot_mat_1_0", (uint8_t*) &rot_mat_1_0, sizeof(Matrix<3, 3>));
    config_data.defineBlob("rot_mat_2_1", (uint8_t*) &rot_mat_2_1, sizeof(Matrix<3, 3>));

    LegacyValue legacy[] = {{"ext_warning", true}, {"calib_device", true},
                            {"calib_ship", true}, {"state_mode", false}};
    read_legacy_values_(legacy, sizeof(legacy) / sizeof(legacy[0]));

    if (config_data.loadAll() != ESP_OK) {
        ProjectUtils.console().println("Fehler beim Laden der Konfigurationsdaten.");
        return;
    }

    for (const auto& entry : legacy) {
        if (!entry.found)
            continue;
        if (entry.is_bool)
            config_data.set(entry.key, entry.value != 0);
        else
            config_data.set(entry.key, (int) entry.value);
        ProjectUtils.log().info("Einstellung '%s' aus Version 1 uebernommen.", entry.key);
    }

    ProjectUtils.console().println("Konfigurationsdaten geladen.");
}

// ---------- calibration, shared by the serial console and the dashboard ----------

// minimum sine of the angle between the two measured directions (30°); below that the
// rotation matrix cannot be determined reliably
#define CALIB_MIN_SINE                          0.5f

// state of the guided calibration; written from loop(), read by the web server task too
static std::mutex calib_mutex_;
static CalibrationStep calib_step_ = CalibrationStep::Idle;
static bool calib_ship_ = false;          // the calibration in progress is the ship's
static String calib_message_;
static std::atomic<uint8_t> calib_request_{(uint8_t) CalibrationAction::None};
static Matrix<3> calib_first_up_;

static void set_calib_state_(CalibrationStep step, const String& message) {
    std::lock_guard<std::mutex> lock(calib_mutex_);
    calib_step_ = step;
    calib_message_ = message;
}

// values before the last calibration was applied, to restore them when it is discarded
static struct {
    bool active = false;
    bool ship = false;
    Matrix<3, 3> rot_mat_1_0;
    Matrix<3, 3> rot_mat_2_1;
    bool calib_device = false;
    bool calib_ship = false;
    int state_mode = 0;
} calib_backup_;

static Matrix<3, 3> identity_() {
    Matrix<3, 3> mat;
    mat.Fill(0);
    for (int i = 0; i < 3; i++)
        mat(i, i) = 1;
    return mat;
}

/// measures the gravity vector, normalized and flipped: the direction pointing up
static Matrix<3> measure_up_() {
    Matrix<3> up = device_manager_get_accel_mean();
    up = normalize_(up);
    up *= -1;
    return up;
}

/// rotation from sensor to device frame, from the up directions in the two positions
/// (housing upright, then tilted 90° towards the user); false if they are too similar
static bool compute_device_(Matrix<3> e_z_device, Matrix<3> e_y_device, Matrix<3, 3>& rot_mat_1_0) {
    Matrix<3> e_x_device = cross_(e_y_device, e_z_device);
    if (length_(e_x_device) < CALIB_MIN_SINE)
        return false;
    e_x_device = normalize_(e_x_device);
    e_y_device = cross_(e_z_device, e_x_device);

    Matrix<3, 3> rot_mat_0_1 = e_x_device || e_y_device || e_z_device;
    rot_mat_1_0 = ~rot_mat_0_1; // transpose mat
    return true;
}

/// rotation from device to ship frame, from the up direction of the installed device;
/// false if the device's x axis points too close to up or down to define the bow direction
static bool compute_ship_(Matrix<3> up, Matrix<3, 3>& rot_mat_2_1) {
    Matrix<3> e_x = {1, 0, 0};
    Matrix<3> e_z_ship = get_rot_mat("rot_mat_1_0") * up; // rotate to device frame

    Matrix<3> e_y_ship = cross_(e_z_ship, e_x);
    if (length_(e_y_ship) < CALIB_MIN_SINE)
        return false;
    e_y_ship = normalize_(e_y_ship);
    Matrix<3> e_x_ship = cross_(e_y_ship, e_z_ship);

    Matrix<3, 3> rot_mat_1_2 = e_x_ship || e_y_ship || e_z_ship;
    rot_mat_2_1 = ~rot_mat_1_2; // transpose mat
    return true;
}

/// puts a new calibration into effect (RAM only) and remembers the previous values.
/// A new housing calibration invalidates the ship calibration, which is relative to it.
/// The display switches to the coordinate system just calibrated.
static void apply_calibration_(bool ship, const Matrix<3, 3>& mat) {
    calib_backup_.active = true;
    calib_backup_.ship = ship;
    calib_backup_.rot_mat_1_0 = get_rot_mat("rot_mat_1_0");
    calib_backup_.rot_mat_2_1 = get_rot_mat("rot_mat_2_1");
    calib_backup_.calib_device = config_data.getBool("calib_device");
    calib_backup_.calib_ship = config_data.getBool("calib_ship");
    calib_backup_.state_mode = config_data.getInt("state_mode");

    if (ship) {
        config_data.setBlob("rot_mat_2_1", (const uint8_t*) &mat, sizeof(Matrix<3, 3>), false);
    } else {
        config_data.setBlob("rot_mat_1_0", (const uint8_t*) &mat, sizeof(Matrix<3, 3>), false);
        Matrix<3, 3> identity = identity_();
        config_data.setBlob("rot_mat_2_1", (const uint8_t*) &identity, sizeof(Matrix<3, 3>), false);
        config_data.set("calib_ship", false, false);
    }
    config_data.set(ship ? "calib_ship" : "calib_device", true, false);
    config_data.set("state_mode", ship ? 2 : 1, false);
}

/// writes the calibration applied last to flash
static bool save_calibration_() {
    if (!calib_backup_.active)
        return false;
    calib_backup_.active = false;
    bool ok = true;
    for (const char* key : {"rot_mat_1_0", "rot_mat_2_1", "calib_device", "calib_ship", "state_mode"})
        ok = config_data.save(key) == ESP_OK && ok;
    return ok;
}

/// restores the values from before the calibration applied last
static void discard_calibration_() {
    if (!calib_backup_.active)
        return;
    calib_backup_.active = false;
    config_data.setBlob("rot_mat_1_0", (const uint8_t*) &calib_backup_.rot_mat_1_0, sizeof(Matrix<3, 3>), false);
    config_data.setBlob("rot_mat_2_1", (const uint8_t*) &calib_backup_.rot_mat_2_1, sizeof(Matrix<3, 3>), false);
    config_data.set("calib_device", calib_backup_.calib_device, false);
    config_data.set("calib_ship", calib_backup_.calib_ship, false);
    config_data.set("state_mode", calib_backup_.state_mode, false);
}

static void calibration_cancel_() {
    if (calib_step_ == CalibrationStep::Idle || calib_step_ == CalibrationStep::Console)
        return;
    const bool pending = calib_step_ == CalibrationStep::Confirm;
    discard_calibration_();
    set_calib_state_(CalibrationStep::Idle, pending ? "Kalibrierung verworfen, die vorherige gilt wieder."
                                                    : "Kalibrierung abgebrochen.");
    display_manager_print(pending ? "Kalibrierung verworfen" : "Kalibrierung abgebrochen");
}

/// marks a console calibration as running for its lifetime; ends a guided calibration first
struct ConsoleCalibration {
    ConsoleCalibration() {
        calib_request_ = (uint8_t) CalibrationAction::None;
        calibration_cancel_();
        set_calib_state_(CalibrationStep::Console, "");
    }
    ~ConsoleCalibration() { set_calib_state_(CalibrationStep::Idle, ""); }
};

CalibrationStatus calibration_status() {
    std::lock_guard<std::mutex> lock(calib_mutex_);
    return {calib_step_, calib_ship_, calib_message_};
}

String calibration_check(CalibrationAction action) {
    const CalibrationStep step = calibration_status().step;
    if (step == CalibrationStep::Console)
        return "Es läuft gerade eine Kalibrierung über die serielle Konsole.";
    switch (action) {
        case CalibrationAction::StartShip:
            if (!config_data.getBool("calib_device"))
                return "Zuerst das Gehäuse kalibrieren.";
            return "";
        case CalibrationAction::StartDevice:
            return "";
        case CalibrationAction::Measure:
            return step == CalibrationStep::DevicePosition1 || step == CalibrationStep::DevicePosition2 ||
                           step == CalibrationStep::ShipPosition
                       ? "" : "Es wartet keine Messung.";
        case CalibrationAction::Save:
            return step == CalibrationStep::Confirm ? "" : "Es gibt keine neue Kalibrierung zu speichern.";
        case CalibrationAction::Cancel:
            return "";
        default:
            return "Unbekannte Aktion.";
    }
}

void calibration_request(CalibrationAction action) {
    calib_request_ = (uint8_t) action;
}

void calibration_loop() {
    const auto action = (CalibrationAction) calib_request_.exchange((uint8_t) CalibrationAction::None);
    if (action == CalibrationAction::None || !calibration_check(action).isEmpty())
        return;

    Matrix<3, 3> mat;
    switch (action) {
        case CalibrationAction::StartDevice:
        case CalibrationAction::StartShip: {
            const bool ship = action == CalibrationAction::StartShip;
            discard_calibration_(); // a result not saved yet
            {
                std::lock_guard<std::mutex> lock(calib_mutex_);
                calib_ship_ = ship;
            }
            set_calib_state_(ship ? CalibrationStep::ShipPosition : CalibrationStep::DevicePosition1, "");
            display_manager_print(ship ? "Kalibrierung im Schiff..." : "Kalibrierung im Gehaeuse...");
            break;
        }

        case CalibrationAction::Measure:
            if (calib_step_ == CalibrationStep::DevicePosition1) {
                calib_first_up_ = measure_up_();
                set_calib_state_(CalibrationStep::DevicePosition2, "");
            } else if (calib_step_ == CalibrationStep::DevicePosition2) {
                if (!compute_device_(calib_first_up_, measure_up_(), mat)) {
                    set_calib_state_(CalibrationStep::Idle,
                                     "Fehlgeschlagen: die beiden Lagen unterscheiden sich zu wenig. Bitte erneut starten.");
                    display_manager_print("Kalibrierung fehlgeschlagen");
                    break;
                }
                apply_calibration_(false, mat);
                set_calib_state_(CalibrationStep::Confirm, "");
            } else if (calib_step_ == CalibrationStep::ShipPosition) {
                if (!compute_ship_(measure_up_(), mat)) {
                    set_calib_state_(CalibrationStep::Idle,
                                     "Fehlgeschlagen: das Gerät ist zu stark gekippt eingebaut. Bitte erneut starten.");
                    display_manager_print("Kalibrierung fehlgeschlagen");
                    break;
                }
                apply_calibration_(true, mat);
                set_calib_state_(CalibrationStep::Confirm, "");
            }
            break;

        case CalibrationAction::Save:
            if (save_calibration_()) {
                set_calib_state_(CalibrationStep::Idle, "Kalibrierung gespeichert.");
                display_manager_print("Kalibrierung gespeichert");
            } else {
                set_calib_state_(CalibrationStep::Idle,
                                 "Fehler beim Speichern. Bei Neustart ist möglicherweise Re-Kalibrierung nötig!");
                ProjectUtils.log().error("Kalibrierung konnte nicht gespeichert werden.");
            }
            break;

        case CalibrationAction::Cancel:
            calibration_cancel_();
            break;

        default:
            break;
    }
}

/// waits for console input; returns false if the user typed 'abbruch'
static bool console_confirm_() {
    char rx_user_input[64];
    ui_wait_input(rx_user_input, sizeof(rx_user_input));   // wait for any user input
    // extract first word
    char* rx_command_key = strtok(rx_user_input, UI_DELIMITERS);
    if (rx_command_key != nullptr && !strcmp(rx_command_key, "abbruch")) {
        ProjectUtils.console().println("Kalibrierung abgebrochen.");
        return false;
    }
    return true;
}

/// asks whether to save the calibration just applied. 'nein' keeps it in effect until restart.
static void console_ask_save_() {
    char rx_user_input[64];
    while (true) {
        ui_wait_input(rx_user_input, sizeof(rx_user_input));   // wait for any user input

        // extract first word
        char* rx_command_key = strtok(rx_user_input, UI_DELIMITERS);
        if (rx_command_key != nullptr && !strcmp(rx_command_key, "nein")) {
            calib_backup_.active = false;   // stays in effect, not saved
            ProjectUtils.console().println("Abgeschlossen.");
            return;
        }

        if (rx_command_key != nullptr && !strcmp(rx_command_key, "ja")) {
            if (save_calibration_())
                ProjectUtils.console().println("Abgeschlossen. Kalibrierung wurde gespeichert.");
            else
                ProjectUtils.console().println("Fehler beim Speichern. Bei Neustart ist möglicherweise Re-Kalibrierung nötig!");
            return;
        }

        ProjectUtils.console().println("Optionen sind 'ja' oder 'nein'.");
    }
}

void calibrate_device() {
    /*
     * 1. wait for enter
     * 2. measure g vector, normalize, flip and save as e_z_device
     * 3. wait for enter
     * 4. measure g vector, normalize, flip and temp save as e_y_device
     * 5. calculate y cross z and save as e_x_device
     * 6. calculate z cross x and save as e_y_device
     * 7. save R_0_1 to later rotate sensor data to device frame
     */
    ConsoleCalibration running;

    ProjectUtils.console().println("Gehäuse-Kalibrierung");
    ProjectUtils.console().println("Stellen sie das Gehäuse hochkant auf den Tisch, die Anzeige zeigt nach oben.");
    ProjectUtils.console().println("Bestätigen Sie mit beliebiger Konsoleneingabe. Abbrechen mit 'abbruch'.");

    display_manager_print("Kalibrierung im Gehaeuse...");

    if (!console_confirm_())
        return;
    Matrix<3> e_z_device = measure_up_();

    ProjectUtils.console().println("Kippen Sie das Gehäuse 90° zu sich, die Anzeige zeigt nach vorn und liegt gerade.");
    ProjectUtils.console().println("Bestätigen Sie mit beliebiger Konsoleneingabe. Abbrechen mit 'abbruch'.");

    if (!console_confirm_())
        return;

    Matrix<3, 3> rot_mat_1_0;
    if (!compute_device_(e_z_device, measure_up_(), rot_mat_1_0)) {
        ProjectUtils.console().println("Die beiden Lagen unterscheiden sich zu wenig. Kalibrierung abgebrochen.");
        display_manager_print("Kalibrierung fehlgeschlagen");
        return;
    }
    apply_calibration_(false, rot_mat_1_0);

    ProjectUtils.console().println("Kalibrierung der Sensorlage im Gehäuse abgeschlossen. Soll die Kalibrierung gespeichert werden? 'ja', 'nein'");
    console_ask_save_();
}

void calibrate_ship() {
    /*
     * 1. wait for enter
     * 2. measure g vector, normalize, flip and save as e_z_ship
     * 3. draw orthnorm vec between e_z_ship and e_x_device, normalize and save as e_y_ship
     * 4. draw orthnorm vec between e_y_ship and e_z_ship and save as e_x_ship
     * 5. save R_1_2 to later rotate device data to ship frame
     */
    if (!config_data.getBool("calib_device")) {
        ProjectUtils.console().println("Zuerst muss das Gehäuse kalibriert werden: 'konfiguriere -r 1 --auto'.");
        return;
    }
    ConsoleCalibration running;

    ProjectUtils.console().println("Schiffs-Kalibrierung");
    ProjectUtils.console().println("Achten Sie beim Einbau auf eine moeglichst genaue Ausrichtung Richtung Bug. Gehäuseschräglage wird korrigiert. ");
    ProjectUtils.console().println("Bestätigen Sie mit beliebiger Konsoleneingabe. Abbrechen mit 'abbruch'.");

    display_manager_print("Kalibrierung im Schiff...");

    if (!console_confirm_())
        return;

    Matrix<3, 3> rot_mat_2_1;
    if (!compute_ship_(measure_up_(), rot_mat_2_1)) {
        ProjectUtils.console().println("Das Gerät ist zu stark gekippt eingebaut. Kalibrierung abgebrochen.");
        display_manager_print("Kalibrierung fehlgeschlagen");
        return;
    }
    apply_calibration_(true, rot_mat_2_1);

    ProjectUtils.console().println("Kalibrierung der Gehäuselage im Schiff abgeschlossen. Soll die Kalibrierung gespeichert werden? 'ja', 'nein'");
    console_ask_save_();
}

void calculate_tiltangle_x_y(Matrix<3> data_vector, float* return_buffer) {
    float new_angles[2];

    // rotate vector
    switch (config_data.getInt("state_mode")) {
        case 1:
            data_vector = get_rot_mat("rot_mat_1_0") * data_vector;
            break;

        case 2:
            data_vector = get_rot_mat("rot_mat_1_0") * data_vector;
            data_vector = get_rot_mat("rot_mat_2_1") * data_vector;
    }

    data_vector *= -1; // invert vector

    // use zyx euler rotation angles
    data_vector = normalize_(data_vector);
    float c_1_3 = data_vector(0);
    float c_2_3 = data_vector(1);
    float c_3_3 = data_vector(2);
    float c_3_1 = -1 * c_1_3 / sqrt(c_1_3 * c_1_3 + c_3_3 * c_3_3);
    float c_3_2 = -1 * c_2_3 * c_3_3 / sqrt(c_1_3 * c_1_3 + c_3_3 * c_3_3);

    new_angles[0] = -atan2(c_3_2, c_3_3) * 180 / PI;
    new_angles[1] = -atan2( -1 * c_3_1, sqrt(c_3_2 * c_3_2 + c_3_3 * c_3_3)) * 180 / PI;


    // no valid sensor data (sensor missing or failing): keep the last known values and try to
    // restart the sensor every few seconds, logging only then instead of on every cycle
    static uint32_t time_last_reinit = 0;
    if(isnan(new_angles[0]) or isnan(new_angles[1])) {
        if (millis() - time_last_reinit > LINALG_CORE_REINIT_INTERVAL_MS) {
            time_last_reinit = millis();
            ProjectUtils.log().error("Keine gültigen Sensordaten, starte Sensor neu.");
            device_manager_init_imu(0);
        }
        // we take the last known values
        new_angles[0] = return_buffer[0];
        new_angles[1] = return_buffer[1];
    }

    device_manager_filter_mavg(new_angles, return_buffer);
}

int get_calibration_state() {
    if (!config_data.getBool("calib_device"))
        return 2;
    if (!config_data.getBool("calib_ship"))
        return 1;
    return 0;
}

void put_state_mode(uint8_t mode) {
    config_data.set("state_mode", (int) mode);
}