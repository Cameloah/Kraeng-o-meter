//
// Created by Jo Uni on 02/01/2022.
//
#pragma once

#include "BasicLinearAlgebra.h"
#include <ProjectUtils.h>

using namespace BLA;

extern pu::Settings config_data;

/// \brief reads a rotation matrix ("rot_mat_1_0" or "rot_mat_2_1") from the config data
Matrix<3, 3> get_rot_mat(const char* key);

/// \brief reads a threshold pair ("th_angle_x" or "th_angle_y") from the config data
void get_threshold(const char* key, float out[2]);

/// \brief sets up rot matrices as identity matrices
void linalg_core_init();

/// \brief calibrates the device frame and creates rotation matrix to display sensor data
///        in device coordinates.
void calibrate_device();

/// \brief calibrates the ship frame and creates rotation matrix to display device data
///        in ship coordinates.
void calibrate_ship();

/// steps of a guided calibration (web page); Console while one runs on the serial console
enum class CalibrationStep : uint8_t { Idle, DevicePosition1, DevicePosition2, ShipPosition, Confirm, Console };

/// what the web page asks for; carried out from loop() by calibration_loop()
enum class CalibrationAction : uint8_t { None, StartDevice, StartShip, Measure, Save, Cancel };

struct CalibrationStatus {
    CalibrationStep step;
    bool ship;          ///< the calibration in progress is the ship's (else the housing's)
    String message;     ///< result of the last calibration, empty while one is running
};

/// \brief state of the guided calibration; safe to call from any task
CalibrationStatus calibration_status();

/// \brief why `action` is not possible right now, or an empty string; safe to call from any task
String calibration_check(CalibrationAction action);

/// \brief asks for `action` to be carried out by calibration_loop(); safe to call from any task
void calibration_request(CalibrationAction action);

/// \brief carries out a requested calibration action (measuring reads the sensor); call from loop()
void calibration_loop();

/// \brief calculates tilt angle in x and y axis by rotating first to device then to ship frame
/// \param sensor_data array with raw acceleration sensor data in m/s
/// \param return_buffer array with tilt angles in X and Y
///
void calculate_tiltangle_x_y(Matrix<3> data_vector, float* return_buffer);

/// \brief returns calibration state
/// \return 0 - calibrated, 1 - ship frame not calbrated, 2 - no calibration
int get_calibration_state();

/// \brief sets the mode in the config data and saves it
/// \param mode
void put_state_mode(uint8_t mode);