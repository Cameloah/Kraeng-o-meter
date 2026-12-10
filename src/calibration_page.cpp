//
// Page for the guided calibration (/kalibrierung): housing first, then the ship.
// Declared with the library's page elements; callbacks and getters run from loop().
//

#include <Arduino.h>
#include <ProjectUtils.h>

#include "calibration_page.h"
#include "device_manager.h"
#include "linalg_core.h"

namespace {

const char* const kFrames[] = {"Sensor", "Gehäuse", "Schiff"};

bool running() {
    const CalibrationStep step = calibration_step();
    return step != CalibrationStep::Idle && step != CalibrationStep::Console;
}

bool measuring() {
    const CalibrationStep step = calibration_step();
    return step == CalibrationStep::DevicePosition1 || step == CalibrationStep::DevicePosition2 ||
           step == CalibrationStep::ShipPosition;
}

bool device_calibrated() {
    return config_data.getBool("calib_device");
}

bool ship_calibrated() {
    return config_data.getBool("calib_ship");
}

String frame_name() {
    const int mode = config_data.getInt("state_mode");
    return mode >= 0 && mode <= 2 ? kFrames[mode] : "?";
}

String instruction() {
    switch (calibration_step()) {
        case CalibrationStep::DevicePosition1:
            return "Gehäuse – Lage 1 von 2\n"
                   "Stellen Sie das Gehäuse hochkant auf einen ebenen Tisch, die Anzeige zeigt nach oben. "
                   "Halten Sie es ruhig und tippen Sie auf „Messen“.";
        case CalibrationStep::DevicePosition2:
            return "Gehäuse – Lage 2 von 2\n"
                   "Kippen Sie das Gehäuse um 90° zu sich hin: die Anzeige zeigt nach vorn, das Gehäuse "
                   "liegt gerade. Halten Sie es ruhig und tippen Sie auf „Messen“.";
        case CalibrationStep::ShipPosition:
            return "Schiff\n"
                   "Das Gerät ist fest eingebaut und möglichst genau Richtung Bug ausgerichtet; eine Schräglage "
                   "des Gehäuses wird korrigiert. Das Schiff liegt ruhig. Tippen Sie auf „Messen“.";
        case CalibrationStep::Confirm:
            return String(calibration_is_ship() ? "Schiff" : "Gehäuse") + " – prüfen und speichern\n" +
                   "Die neue Kalibrierung ist aktiv, aber noch nicht gespeichert. Die Anzeige zeigt jetzt das "
                   "Koordinatensystem „" + frame_name() + "“. Prüfen Sie die Neigungswerte und speichern Sie, "
                   "oder verwerfen Sie die Kalibrierung, um zur vorherigen zurückzukehren.";
        default:
            return "";
    }
}

} // namespace

void calibration_page_init() {
    pu::Page& page = ProjectUtils.web().page("/kalibrierung", "Kalibrierung");

    page.section("Status");
    page.indicator("Gehäuse kalibriert", device_calibrated).color(pu::Color::Green);
    page.indicator("Schiff kalibriert", ship_calibrated).color(pu::Color::Green);
    page.value("Bug / Heck (X)", []() { return angles_x_y[0]; }).unit("°").decimals(2);
    page.value("Backbord / Steuerbord (Y)", []() { return angles_x_y[1]; }).unit("°").decimals(2);
    page.value("Koordinatensystem", frame_name);

    page.section("Kalibrierung läuft").visibleWhen(running);
    page.note(instruction);
    page.button("Messen", calibration_measure).visibleWhen(measuring);
    page.button("Abbrechen", calibration_cancel).color(pu::Color::Red).visibleWhen(measuring);
    page.button("Speichern", calibration_save).visibleWhen([]() {
        return calibration_step() == CalibrationStep::Confirm;
    });
    page.button("Verwerfen", calibration_cancel).color(pu::Color::Red).visibleWhen([]() {
        return calibration_step() == CalibrationStep::Confirm;
    });

    page.section("Kalibrierung über die Konsole").visibleWhen([]() {
        return calibration_step() == CalibrationStep::Console;
    });
    page.note("Solange sie läuft, ist hier keine Kalibrierung möglich.");

    // Steps: usable only while no calibration runs
    page.section("Schritte").enabledWhen([]() { return calibration_step() == CalibrationStep::Idle; });
    page.note([]() { return calibration_message(); }).visibleWhen([]() {
        return !calibration_message().isEmpty();
    });
    page.note("1. Gehäuse\n"
              "Lage des Sensors im Gehäuse. Das Gehäuse wird dazu nacheinander in zwei Lagen auf einen ebenen "
              "Tisch gestellt. Setzt eine vorhandene Schiffskalibrierung zurück.");
    page.button("Gehäuse kalibrieren", []() { calibration_start(false); }).visibleWhen([]() {
        return !device_calibrated();
    });
    page.button("Gehäuse neu kalibrieren", []() { calibration_start(false); }).visibleWhen(device_calibrated);
    page.note("2. Schiff\n"
              "Einbaulage im Schiff. Das Gerät ist fest eingebaut, möglichst genau Richtung Bug ausgerichtet, "
              "und das Schiff liegt ruhig. Erst nach dem Gehäuse möglich.");
    page.button("Schiff kalibrieren", []() { calibration_start(true); })
        .visibleWhen([]() { return !ship_calibrated(); })
        .enabledWhen(device_calibrated);
    page.button("Schiff neu kalibrieren", []() { calibration_start(true); }).visibleWhen(ship_calibrated);
}
