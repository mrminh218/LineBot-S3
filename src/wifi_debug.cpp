#include "wifi_debug.h"
#include "web_ui.h"
#include "event_logger.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

// Extern variables & functions from main.cpp (khớp chính xác kiểu dữ liệu)
extern volatile float Kp, Ki, Kd;
extern volatile int BASE_SPEED;
extern volatile uint16_t LINE_THRESHOLD;
extern volatile int g_obstacleCm;
extern volatile int g_obsTurnPwm, g_obsTurn90LMs, g_obsTurn90RMs;
extern volatile int g_obsDrivePwm, g_obsOutMs, g_obsPassMs;
extern volatile int g_uCreepMs, g_uSpinSpeed, g_uAlignMs, g_juncCreepMs;
extern volatile int g_obsRetMaxMs, g_obsCrossMs;
extern volatile int g_juncTurnSpd, g_juncTurnMinMs, g_juncTurnMaxMs, g_juncCooldownMs, g_gapStraightMs;
extern volatile int g_obsOutPwm, g_obsPassPwm, g_obsRetPwm, g_obsTurnParMs, g_obsTurnInMs, g_obsAlignMaxMs;
extern volatile int g_manPwmL, g_manPwmR;
extern volatile uint32_t g_manUntil;
extern volatile bool g_manualCalActive;
extern uint16_t sensorMin[5], sensorMax[5];
extern volatile bool LINE_IS_BLACK;
extern volatile RobotState currentState;

extern void recalcDerivedParams();
extern void requestNvsSave();
extern void requestCalSave();
extern void requestStateChange(RobotState newState);
extern void getRouteCStr(char* out, size_t maxLen);
extern void setRouteCStr(const char* s);
extern void getObsRouteCStr(char* out, size_t maxLen);
extern void setObsRouteCStr(const char* s);

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static TelemetrySnapshot latestSnap;
static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;

void wifi_debugBroadcast(const TelemetrySnapshot& snap) {
    portENTER_CRITICAL(&snapMux);
    latestSnap = snap;
    portEXIT_CRITICAL(&snapMux);
}

static void wifiDebugTask(void* pvParameters) {
    (void)pvParameters;
    JsonDocument doc;
    char jsonBuf[384];

    for (;;) {
        ws.cleanupClients();

        if (ws.count() > 0) {
            TelemetrySnapshot snap;
            portENTER_CRITICAL(&snapMux);
            snap = latestSnap;
            portEXIT_CRITICAL(&snapMux);

            doc.clear();
            doc["ts"] = millis();
            doc["st"] = (int)snap.currentState;
            doc["err"] = snap.error;
            doc["pL"] = snap.pwmL;
            doc["pR"] = snap.pwmR;
            doc["dist"] = snap.distanceCm;
            doc["ev"] = (int)snap.lastEvent;
            doc["evSeq"] = snap.eventSeq;
            doc["sL"] = snap.sideL ? 1 : 0;
            doc["sR"] = snap.sideR ? 1 : 0;
            doc["jc"] = snap.juncCount;
            doc["ri"] = snap.routeIdx;
            doc["rl"] = snap.routeLen;
            doc["oh"] = snap.obsHits;
            doc["sc"] = snap.speedScale;
            JsonArray arr = doc["s"].to<JsonArray>();
            for (int i = 0; i < 5; i++) arr.add(snap.sensors[i]);

            size_t len = serializeJson(doc, jsonBuf, sizeof(jsonBuf));
            ws.textAll(jsonBuf, len);
        }
        vTaskDelay(pdMS_TO_TICKS(65)); // ~15Hz
    }
}

void wifi_debugInit() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("LineBot-S3", "12345678");
    WiFi.setSleep(false);
    Serial.print("WiFi AP started: IP=");
    Serial.println(WiFi.softAPIP());

    ws.onEvent([](AsyncWebSocket* /*server*/, AsyncWebSocketClient* client, AwsEventType type, void* /*arg*/, uint8_t* /*data*/, size_t /*len*/) {
        if (type == WS_EVT_CONNECT) Serial.printf("WS client #%lu connected\n", (unsigned long)client->id());
    });
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send(200, "text/html", INDEX_HTML);
    });

    server.on("/api/params", HTTP_GET, [](AsyncWebServerRequest* req) {
        JsonDocument doc;
        doc["Kp"] = Kp;
        doc["Ki"] = Ki;
        doc["Kd"] = Kd;
        doc["baseSpeed"] = BASE_SPEED;
        doc["obstacleCm"] = g_obstacleCm;
        doc["lineThreshold"] = LINE_THRESHOLD;
        doc["obsTurnPwm"] = g_obsTurnPwm;
        doc["obsTurn90L"] = g_obsTurn90LMs;
        doc["obsTurn90R"] = g_obsTurn90RMs;
        doc["obsDrivePwm"] = g_obsDrivePwm;
        doc["obsOutMs"] = g_obsOutMs;
        doc["obsPassMs"] = g_obsPassMs;
        doc["uCreepMs"] = g_uCreepMs;
        doc["uSpinSpd"] = g_uSpinSpeed;
        doc["uAlignMs"] = g_uAlignMs;
        doc["juncCreepMs"] = g_juncCreepMs;
        doc["lineIsBlack"] = LINE_IS_BLACK ? 1 : 0;
        doc["obsRetMax"] = g_obsRetMaxMs;
        doc["obsCrossMs"] = g_obsCrossMs;
        doc["juncTurnSpd"] = g_juncTurnSpd;
        doc["juncTurnMin"] = g_juncTurnMinMs;
        doc["juncTurnMax"] = g_juncTurnMaxMs;
        doc["juncCooldown"] = g_juncCooldownMs;
        doc["gapStraight"] = g_gapStraightMs;
        doc["obsOutPwm"] = g_obsOutPwm;
        doc["obsPassPwm"] = g_obsPassPwm;
        doc["obsRetPwm"] = g_obsRetPwm;
        doc["obsTurnPar"] = g_obsTurnParMs;
        doc["obsTurnIn"] = g_obsTurnInMs;
        doc["obsAlignMax"] = g_obsAlignMaxMs;
        char obsBuf[24];
        getObsRouteCStr(obsBuf, sizeof(obsBuf));
        doc["obsRoute"] = obsBuf;
        char routeBuf[40];
        getRouteCStr(routeBuf, sizeof(routeBuf));
        doc["route"] = routeBuf;
        String out;
        serializeJson(doc, out);
        req->send(200, "application/json", out);
    });

    server.on("/api/params", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("Kp", true)) Kp = req->getParam("Kp", true)->value().toFloat();
        if (req->hasParam("Ki", true)) Ki = req->getParam("Ki", true)->value().toFloat();
        if (req->hasParam("Kd", true)) Kd = req->getParam("Kd", true)->value().toFloat();
        if (req->hasParam("baseSpeed", true)) BASE_SPEED = req->getParam("baseSpeed", true)->value().toInt();
        if (req->hasParam("obstacleCm", true)) g_obstacleCm = req->getParam("obstacleCm", true)->value().toInt();
        if (req->hasParam("lineThreshold", true)) LINE_THRESHOLD = (uint16_t)req->getParam("lineThreshold", true)->value().toInt();
        if (req->hasParam("obsTurnPwm", true)) g_obsTurnPwm = req->getParam("obsTurnPwm", true)->value().toInt();
        if (req->hasParam("obsTurn90L", true)) g_obsTurn90LMs = req->getParam("obsTurn90L", true)->value().toInt();
        if (req->hasParam("obsTurn90R", true)) g_obsTurn90RMs = req->getParam("obsTurn90R", true)->value().toInt();
        if (req->hasParam("obsDrivePwm", true)) g_obsDrivePwm = req->getParam("obsDrivePwm", true)->value().toInt();
        if (req->hasParam("obsOutMs", true)) g_obsOutMs = req->getParam("obsOutMs", true)->value().toInt();
        if (req->hasParam("obsPassMs", true)) g_obsPassMs = req->getParam("obsPassMs", true)->value().toInt();
        if (req->hasParam("uCreepMs", true)) g_uCreepMs = req->getParam("uCreepMs", true)->value().toInt();
        if (req->hasParam("uSpinSpd", true)) g_uSpinSpeed = req->getParam("uSpinSpd", true)->value().toInt();
        if (req->hasParam("uAlignMs", true)) g_uAlignMs = req->getParam("uAlignMs", true)->value().toInt();
        if (req->hasParam("juncCreepMs", true)) g_juncCreepMs = constrain(req->getParam("juncCreepMs", true)->value().toInt(), 0, 1000);
        if (req->hasParam("lineIsBlack", true)) LINE_IS_BLACK = (req->getParam("lineIsBlack", true)->value().toInt() != 0);
        if (req->hasParam("obsRetMax", true)) g_obsRetMaxMs = constrain(req->getParam("obsRetMax", true)->value().toInt(), 200, 5000);
        if (req->hasParam("obsCrossMs", true)) g_obsCrossMs = constrain(req->getParam("obsCrossMs", true)->value().toInt(), 0, 1000);
        if (req->hasParam("juncTurnSpd", true)) g_juncTurnSpd = constrain(req->getParam("juncTurnSpd", true)->value().toInt(), 60, 255);
        if (req->hasParam("juncTurnMin", true)) g_juncTurnMinMs = constrain(req->getParam("juncTurnMin", true)->value().toInt(), 20, 1000);
        if (req->hasParam("juncTurnMax", true)) g_juncTurnMaxMs = constrain(req->getParam("juncTurnMax", true)->value().toInt(), 150, 2000);
        if (req->hasParam("juncCooldown", true)) g_juncCooldownMs = constrain(req->getParam("juncCooldown", true)->value().toInt(), 50, 2000);
        if (req->hasParam("gapStraight", true)) g_gapStraightMs = constrain(req->getParam("gapStraight", true)->value().toInt(), 0, 1000);
        if (req->hasParam("obsOutPwm", true)) g_obsOutPwm = constrain(req->getParam("obsOutPwm", true)->value().toInt(), 60, 255);
        if (req->hasParam("obsPassPwm", true)) g_obsPassPwm = constrain(req->getParam("obsPassPwm", true)->value().toInt(), 60, 255);
        if (req->hasParam("obsRetPwm", true)) g_obsRetPwm = constrain(req->getParam("obsRetPwm", true)->value().toInt(), 60, 255);
        if (req->hasParam("obsTurnPar", true)) g_obsTurnParMs = constrain(req->getParam("obsTurnPar", true)->value().toInt(), 0, 1500);
        if (req->hasParam("obsTurnIn", true)) g_obsTurnInMs = constrain(req->getParam("obsTurnIn", true)->value().toInt(), 0, 1500);
        if (req->hasParam("obsAlignMax", true)) g_obsAlignMaxMs = constrain(req->getParam("obsAlignMax", true)->value().toInt(), 0, 2000);
        if (req->hasParam("obsRoute", true)) setObsRouteCStr(req->getParam("obsRoute", true)->value().c_str());
        recalcDerivedParams();
        Serial.println("[Web] Parameters applied");
        req->send(200, "text/plain", "Applied to RAM");
    });

    server.on("/api/route", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("route", true)) {
            String r = req->getParam("route", true)->value();
            setRouteCStr(r.c_str());
            char routeBuf[40];
            getRouteCStr(routeBuf, sizeof(routeBuf));
            Serial.printf("[Web] Route set: %s\n", routeBuf);
            req->send(200, "text/plain", String("Route: ") + routeBuf);
        } else {
            req->send(400, "text/plain", "Missing route");
        }
    });

    server.on("/api/params/save", HTTP_POST, [](AsyncWebServerRequest* req) {
        requestNvsSave();
        Serial.println("[Web] Scheduled NVS save");
        req->send(200, "text/plain", "Saved to NVS");
    });

    server.on("/api/manual", HTTP_POST, [](AsyncWebServerRequest* req) {
        int l = req->hasParam("l", true) ? req->getParam("l", true)->value().toInt() : 0;
        int r = req->hasParam("r", true) ? req->getParam("r", true)->value().toInt() : 0;
        int dur = req->hasParam("dur", true) ? req->getParam("dur", true)->value().toInt() : 400;
        g_manPwmL = constrain(l, -255, 255);
        g_manPwmR = constrain(r, -255, 255);
        g_manUntil = (dur > 0 && (l != 0 || r != 0)) ? (millis() + (uint32_t)constrain(dur, 50, 3000)) : 0;
        if (currentState != ROBOT_MANUAL) requestStateChange(ROBOT_MANUAL);
        req->send(200, "text/plain", "OK");
    });

    server.on("/api/manual/cal", HTTP_POST, [](AsyncWebServerRequest* req) {
        String cmd = req->hasParam("cmd", true) ? req->getParam("cmd", true)->value() : "";
        if (cmd == "start") {
            for (int i = 0; i < 5; i++) { sensorMin[i] = 1100; sensorMax[i] = 0; }
            g_manualCalActive = true;
            requestStateChange(ROBOT_MANUAL);
            req->send(200, "text/plain", "Manual Cal Started: drive across line!");
        } else if (cmd == "save") {
            g_manualCalActive = false;
            g_manUntil = 0; g_manPwmL = 0; g_manPwmR = 0;
            requestCalSave();
            requestStateChange(ROBOT_STANDBY);
            char buf[128];
            snprintf(buf, sizeof(buf), "Saved Cal! Min[%u,%u,%u,%u,%u] Max[%u,%u,%u,%u,%u]",
                sensorMin[0],sensorMin[1],sensorMin[2],sensorMin[3],sensorMin[4],
                sensorMax[0],sensorMax[1],sensorMax[2],sensorMax[3],sensorMax[4]);
            req->send(200, "text/plain", buf);
        } else {
            g_manualCalActive = false;
            g_manUntil = 0; g_manPwmL = 0; g_manPwmR = 0;
            requestStateChange(ROBOT_STANDBY);
            req->send(200, "text/plain", "Manual exited");
        }
    });

    server.on("/api/state", HTTP_POST, [](AsyncWebServerRequest* req) {
        if (req->hasParam("state", true)) {
            int st = req->getParam("state", true)->value().toInt();
            if (st >= ROBOT_STANDBY && st <= ROBOT_MANUAL) {
                requestStateChange((RobotState)st);
                Serial.printf("[Web] State requested: %d\n", st);
            }
        }
        req->send(200, "text/plain", "OK");
    });

    server.on("/api/logs/download", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncResponseStream* res = req->beginResponseStream("text/csv");
        res->addHeader("Content-Disposition", "attachment; filename=logs.csv");
        res->println("timestamp_ms,event,error,pwmL,pwmR,s0,s1,s2,s3,s4,sideL,sideR,juncCount");
        size_t count = ringBufferCount();
        if (count > 0) {
            LogEntry* buf = new LogEntry[count];
            ringBufferCopyEntries(buf, count);
            for (size_t i = 0; i < count; i++) {
                res->printf("%lu,%d,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u\n",
                    (unsigned long)buf[i].timestampMs, (int)buf[i].event,
                    (long)buf[i].error, (long)buf[i].pwmL, (long)buf[i].pwmR,
                    buf[i].sensors[0], buf[i].sensors[1], buf[i].sensors[2],
                    buf[i].sensors[3], buf[i].sensors[4],
                    buf[i].sideL, buf[i].sideR, buf[i].juncCount);
            }
            delete[] buf;
        }
        req->send(res);
    });

    server.on("/api/logs/clear", HTTP_POST, [](AsyncWebServerRequest* req) {
        ringBufferClear();
        Serial.println("[Web] Logs cleared");
        req->send(200, "text/plain", "Cleared");
    });

    server.begin();
    xTaskCreatePinnedToCore(wifiDebugTask, "WiFiDebugTask", 4096, NULL, 1, NULL, 0);
}
