//
// Web page for the guided calibration: housing first, then the ship.
//

#include <Arduino.h>
#include <ArduinoJson.h>
#include <ProjectUtils.h>

#include "calibration_page.h"
#include "device_manager.h"
#include "linalg_core.h"

namespace {

const char kCalibrationHtml[] = R"HTML(<!DOCTYPE html>
<html lang="de">
<head>
  <meta charset="UTF-8">
  <title>Kalibrierung</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <link rel="icon" href="data:,">
  <link rel="stylesheet" href="/pu/app.css">
  <script src="/pu/app.js"></script>
  <style>
    .wizard { display: flex; flex-direction: column; gap: 14px; }
    .wizard h2 { margin: 0; font-size: 18px; }
    .wizard .progress { display: flex; gap: 6px; }
    .wizard .progress i { flex: 1; height: 4px; border-radius: 2px; background: var(--line); }
    .wizard .progress i.done { background: var(--accent); }
    .wizard p { margin: 0; line-height: 1.5; }
    .wizard .buttons { display: flex; flex-wrap: wrap; gap: 10px; }
    .result { margin: 0 4px; }
    .result.bad { color: var(--bad); }
  </style>
</head>
<body>
<h1>Kalibrierung</h1>
<p class="lede">Zuerst die Lage des Sensors im Gehäuse, danach die Einbaulage im Schiff.</p>
<div class="content">
  <div class="tiles">
    <div class="tile"><span class="label">Gehäuse</span><div class="lamp" id="lampDevice">-</div></div>
    <div class="tile"><span class="label">Schiff</span><div class="lamp" id="lampShip">-</div></div>
    <div class="tile"><span class="label">Bug / Heck (X)</span><strong id="angleX">-</strong>
      <span class="muted frame"></span></div>
    <div class="tile"><span class="label">Backbord / Steuerbord (Y)</span><strong id="angleY">-</strong>
      <span class="muted frame"></span></div>
  </div>

  <div class="card wizard" id="wizard" hidden>
    <div class="progress" id="progress"></div>
    <h2 id="wizardTitle"></h2>
    <p id="wizardText"></p>
    <div class="buttons" id="wizardButtons"></div>
  </div>

  <p class="result" id="result" hidden></p>

  <div class="group" id="steps">
    <p class="eyebrow">Schritte</p>
    <div class="panel">
      <div class="row">
        <span class="label">1. Gehäuse<small>Lage des Sensors im Gehäuse. Das Gehäuse wird dazu nacheinander in
          zwei Lagen auf einen ebenen Tisch gestellt. Setzt eine vorhandene Schiffskalibrierung zurück.</small></span>
        <button type="button" class="primary" id="startDevice">Starten</button>
      </div>
      <div class="row">
        <span class="label">2. Schiff<small id="shipHint">Einbaulage im Schiff. Das Gerät ist fest eingebaut, möglichst
          genau Richtung Bug ausgerichtet, und das Schiff liegt ruhig.</small></span>
        <button type="button" class="primary" id="startShip">Starten</button>
      </div>
    </div>
  </div>
</div>
<script>
const FRAMES = ["Sensor", "Gehäuse", "Schiff"];
const STEPS = {
  device1: { title: "Gehäuse – Lage 1 von 2", done: 0, total: 2,
    text: "Stellen Sie das Gehäuse hochkant auf einen ebenen Tisch, die Anzeige zeigt nach oben. " +
          "Halten Sie es ruhig und tippen Sie auf „Messen“." },
  device2: { title: "Gehäuse – Lage 2 von 2", done: 1, total: 2,
    text: "Kippen Sie das Gehäuse um 90° zu sich hin: die Anzeige zeigt nach vorn, das Gehäuse liegt gerade. " +
          "Halten Sie es ruhig und tippen Sie auf „Messen“." },
  ship: { title: "Schiff", done: 0, total: 1,
    text: "Das Gerät ist fest eingebaut und möglichst genau Richtung Bug ausgerichtet; eine Schräglage des Gehäuses " +
          "wird korrigiert. Das Schiff liegt ruhig. Tippen Sie auf „Messen“." },
  confirm: { done: 1, total: 1,
    text: "Die neue Kalibrierung ist aktiv, aber noch nicht gespeichert. Die Anzeige zeigt jetzt das " +
          "Koordinatensystem „{frame}“. Prüfen Sie die Neigungswerte und speichern Sie, oder verwerfen Sie die " +
          "Kalibrierung, um zur vorherigen zurückzukehren." },
};
const $ = (id) => document.getElementById(id);
let busy = false;   // an action was sent and the device has not answered with a new step yet
let lastStep = "";
let shownWizard = ""; // what the wizard card shows; rebuilt only when this changes, so clicks are not lost

function lamp(element, on) {
  element.className = "lamp" + (on ? " on" : "");
  element.textContent = on ? "Kalibriert" : "Nicht kalibriert";
}

function act(action) {
  busy = true;
  render(window.lastState);
  pu.post("/api/calibration", { action })
    .then(() => setTimeout(refresh, 300))
    .catch((error) => { busy = false; pu.toast(error.message, true); refresh(); });
}

function button(label, action, className) {
  return pu.el("button", { type: "button", className: className || "", disabled: busy,
                           onclick: () => act(action) }, label);
}

function render(state) {
  if (!state) return;
  lamp($("lampDevice"), state.device);
  lamp($("lampShip"), state.ship);
  $("angleX").textContent = state.angles[0].toFixed(2) + "°";
  $("angleY").textContent = state.angles[1].toFixed(2) + "°";
  document.querySelectorAll(".frame").forEach((e) => { e.textContent = "System " + FRAMES[state.mode]; });

  const running = state.step !== "idle" && state.step !== "console";
  $("startDevice").disabled = running || state.step === "console";
  $("startShip").disabled = running || state.step === "console" || !state.device;
  $("startDevice").textContent = state.device ? "Neu kalibrieren" : "Starten";
  $("startShip").textContent = state.ship ? "Neu kalibrieren" : "Starten";

  const wizard = $("wizard");
  wizard.hidden = !running && state.step !== "console";
  const wizardKey = [state.step, state.calibrating, state.mode, busy].join("|");
  if (wizardKey === shownWizard) {
    // unchanged: keep the buttons
  } else if (state.step === "console") {
    $("progress").replaceChildren();
    $("wizardTitle").textContent = "Kalibrierung über die serielle Konsole";
    $("wizardText").textContent = "Solange sie läuft, ist hier keine Kalibrierung möglich.";
    $("wizardButtons").replaceChildren();
  } else if (running) {
    const step = STEPS[state.step];
    const kind = state.calibrating === "ship" ? "Schiff" : "Gehäuse";
    $("progress").replaceChildren(...Array.from({ length: step.total },
      (_, i) => pu.el("i", { className: i < step.done || state.step === "confirm" ? "done" : "" })));
    $("wizardTitle").textContent = step.title || kind + " – prüfen und speichern";
    $("wizardText").textContent = step.text.replace("{frame}", FRAMES[state.mode]);
    $("wizardButtons").replaceChildren(...(state.step === "confirm"
      ? [button("Speichern", "save", "primary"), button("Verwerfen", "cancel", "red")]
      : [button(busy ? "Messe …" : "Messen", "measure", "primary"), button("Abbrechen", "cancel", "red")]));
  }
  shownWizard = wizardKey;

  const result = $("result");
  result.hidden = running || !state.message;
  result.textContent = state.message;
  result.className = "result" + (state.message.startsWith("Fehl") ? " bad" : "");
}

function refresh() {
  pu.get("/api/calibration").then((state) => {
    if (state.step !== lastStep) busy = false;
    lastStep = state.step;
    window.lastState = state;
    render(state);
  }).catch(() => {});
}

$("startDevice").onclick = () => act("startDevice");
$("startShip").onclick = () => act("startShip");
refresh();
setInterval(refresh, 700);
</script>
</body>
</html>)HTML";

const char* stepName(CalibrationStep step) {
    switch (step) {
        case CalibrationStep::DevicePosition1: return "device1";
        case CalibrationStep::DevicePosition2: return "device2";
        case CalibrationStep::ShipPosition: return "ship";
        case CalibrationStep::Confirm: return "confirm";
        case CalibrationStep::Console: return "console";
        default: return "idle";
    }
}

bool parseAction(const String& name, CalibrationAction& action) {
    struct { const char* name; CalibrationAction action; } const actions[] = {
        {"startDevice", CalibrationAction::StartDevice}, {"startShip", CalibrationAction::StartShip},
        {"measure", CalibrationAction::Measure},         {"save", CalibrationAction::Save},
        {"cancel", CalibrationAction::Cancel},
    };
    for (const auto& entry : actions) {
        if (name == entry.name) {
            action = entry.action;
            return true;
        }
    }
    return false;
}

void sendResult(AsyncWebServerRequest* request, int code, const String& message) {
    JsonDocument doc;
    doc["ok"] = code < 300;
    doc["message"] = message;
    String body;
    serializeJson(doc, body);
    request->send(code, "application/json", body);
}

} // namespace

void calibration_page_init() {
    ProjectUtils.web().addPage("/kalibrierung", "Kalibrierung", kCalibrationHtml);

    ProjectUtils.server().on("/api/calibration", HTTP_GET, [](AsyncWebServerRequest* request) {
        if (!ProjectUtils.web().authorize(request))
            return;
        const CalibrationStatus status = calibration_status();
        JsonDocument doc;
        doc["step"] = stepName(status.step);
        doc["calibrating"] = status.ship ? "ship" : "device";
        doc["message"] = status.message;
        doc["device"] = config_data.getBool("calib_device");
        doc["ship"] = config_data.getBool("calib_ship");
        doc["mode"] = config_data.getInt("state_mode");
        JsonArray angles = doc["angles"].to<JsonArray>();
        angles.add(angles_x_y[0]);
        angles.add(angles_x_y[1]);
        String body;
        serializeJson(doc, body);
        request->send(200, "application/json", body);
    });

    ProjectUtils.server().on("/api/calibration", HTTP_POST, [](AsyncWebServerRequest* request) {
        if (!ProjectUtils.web().authorize(request))
            return;
        CalibrationAction action;
        if (!request->hasParam("action", true) || !parseAction(request->getParam("action", true)->value(), action)) {
            sendResult(request, 400, "Unbekannte Aktion.");
            return;
        }
        const String refusal = calibration_check(action);
        if (!refusal.isEmpty()) {
            sendResult(request, 409, refusal);
            return;
        }
        calibration_request(action);
        sendResult(request, 202, "ok");
    });
}
