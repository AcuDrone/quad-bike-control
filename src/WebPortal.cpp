#include "WebPortal.h"
#include "BrakeCurrentSense.h"
#include "BrakeDiagLaw.h"
#include "Changelog.h"
#include "Debug.h"
#include "DeviceId.h"
#include "EventJournal.h"
#include <esp_mac.h>

// Telemetry gate (change reduce-web-heap-usage, design D3): telemetry fills at most
// WS_MAX_QUEUED_MESSAGES - 1 slots per client, so one slot stays free for command replies.
static_assert(WS_MAX_QUEUED_MESSAGES >= 2,
              "WS_MAX_QUEUED_MESSAGES must leave one slot for command replies");

// True when every connected client has fewer than WS_MAX_QUEUED_MESSAGES - 1 messages
// queued (not yet acknowledged). Walks the same list from the same loop() context as the
// library's own availableForWriteAll().
static bool wsTelemetrySlotFree(AsyncWebSocket& ws) {
    for (const auto& c : ws.getClients()) {
        if (c.status() == WS_CONNECTED && c.queueLen() >= WS_MAX_QUEUED_MESSAGES - 1) {
            return false;
        }
    }
    return true;
}

char WebPortal::apSsid_[33] = "";
char WebPortal::otaHostname_[33] = "";

WebPortal::WebPortal()
    : server(WEB_SERVER_PORT),
      ws(WEBSOCKET_PATH),
      lastCommandTime(0),
      lastTelemetryTime(0),
      otaInProgress(false),
      otaUpdateType(U_FLASH),
      lastActivityTime(0) {
    currentCommand.hasCommand = false;
}

WebPortal::~WebPortal() {
    // Cleanup if needed
}

bool WebPortal::begin() {
    Debug::printlnFeature(DebugFeature::WEB,"\n=== Initializing Web Portal ===");

    // Per-chip names: last two octets of the eFuse base MAC (include/DeviceId.h).
    {
        uint8_t mac[6] = {0};
        esp_efuse_mac_get_default(mac);
        char suffix[5];
        DeviceId::formatChipSuffix(mac, suffix);
        DeviceId::buildSuffixedName(WIFI_AP_SSID, suffix, false, apSsid_, sizeof(apSsid_));
        DeviceId::buildSuffixedName(OTA_HOSTNAME, suffix, true, otaHostname_, sizeof(otaHostname_));
    }

    // Mount filesystem first (the event journal starts writing to it from here on)
    if (!mountFilesystem()) {
        Debug::printlnFeature(DebugFeature::WEB,"  ✗ Filesystem mount failed");
        EventJournal::attachFs(false);
        return false;
    }
    EventJournal::attachFs(true);

    // Setup WiFi Access Point
    if (!setupWiFiAP()) {
        Debug::printlnFeature(DebugFeature::WEB,"  ✗ WiFi AP setup failed");
        return false;
    }

    // Setup WebSocket
    setupWebSocket();

    // Setup Web Server
    setupWebServer();

    // Setup OTA
    setupOTA();

    // Setup DNS server for captive portal
    setupDNS();

    // Start web server
    server.begin();
    Debug::printlnFeature(DebugFeature::WEB,"  ✓ Web server started");
    Debug::printfFeature(DebugFeature::WEB,"  ✓ Access portal at: http://%s\n", getAPIP().c_str());
    Debug::printlnFeature(DebugFeature::WEB,"=== Web Portal Initialization Complete ===\n");

    return true;
}

void WebPortal::update() {
    // Process DNS requests for captive portal
    dnsServer.processNextRequest();

    // Handle OTA updates
    ArduinoOTA.handle();

    // Check for command timeout (web control inactive)
    if (currentCommand.hasCommand) {
        if (millis() - lastCommandTime > WEB_COMMAND_TIMEOUT) {
            // Command timed out
            currentCommand.hasCommand = false;
        }
    }

    // Cleanup WebSocket clients periodically
    ws.cleanupClients();
}

WebPortal::WebCommand WebPortal::getCommand() {
    return currentCommand;
}

void WebPortal::clearCommand() {
    currentCommand.hasCommand = false;
}

void WebPortal::broadcastTelemetry(const Telemetry& telemetry) {
    // Rate limit telemetry broadcasts (5 Hz = 200ms interval)
    if (millis() - lastTelemetryTime < TELEMETRY_INTERVAL) {
        return;
    }

    // Skip if no clients connected
    if (ws.count() == 0) {
        lastTelemetryTime = millis();
        return;
    }

    // Skip this frame for all clients while any client lags (>= WS_MAX_QUEUED_MESSAGES - 1
    // queued): bounds the queue heap and keeps one slot for command replies (design D3)
    if (wsTelemetrySlotFree(ws)) {
        String json = createTelemetryJSON(telemetry);
        ws.textAll(json);
    }

    lastTelemetryTime = millis();
}

void WebPortal::sendResponse(bool success, const String& message) {
    String json = createResponseJSON(success, message);
    ws.textAll(json);
}

uint8_t WebPortal::getClientCount() {
    return ws.count();
}

String WebPortal::getAPIP() {
    return WiFi.softAPIP().toString();
}

// ============================================================================
// PRIVATE METHODS - SETUP
// ============================================================================

bool WebPortal::setupWiFiAP() {
    Debug::printlnFeature(DebugFeature::WEB,"Setting up WiFi Access Point...");

    // Configure Access Point
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(WIFI_AP_IP, WIFI_AP_GATEWAY, WIFI_AP_SUBNET);

    bool success = false;
    if (strlen(WIFI_AP_PASSWORD) > 0) {
        // With password
        success = WiFi.softAP(apSsid_, WIFI_AP_PASSWORD, WIFI_AP_CHANNEL, false, WIFI_AP_MAX_CLIENTS);
    } else {
        // Open network (no password)
        success = WiFi.softAP(apSsid_, NULL, WIFI_AP_CHANNEL, false, WIFI_AP_MAX_CLIENTS);
    }

    if (!success) {
        Debug::printlnFeature(DebugFeature::WEB,"  ✗ Failed to start WiFi AP");
        return false;
    }

    Debug::printfFeature(DebugFeature::WEB,"  ✓ WiFi AP started\n");
    Debug::printfFeature(DebugFeature::WEB,"  ✓ SSID: %s\n", apSsid_);
    Debug::printfFeature(DebugFeature::WEB,"  ✓ IP: %s\n", WiFi.softAPIP().toString().c_str());
    Debug::printfFeature(DebugFeature::WEB,"  ✓ Max clients: %d\n", WIFI_AP_MAX_CLIENTS);

    return true;
}

void WebPortal::setupWebServer() {
    Debug::printlnFeature(DebugFeature::WEB,"Setting up web server...");

    // Serve index.html from SPIFFS
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(FILESYSTEM, "/index.html", "text/html");
    });

    // Captive portal detection endpoints for different operating systems
    // Android captive portal check
    server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/");
    });

    // iOS/macOS captive portal check
    server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/");
    });

    // Windows captive portal check
    server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/");
    });

    // Firefox captive portal check
    server.on("/success.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/");
    });

    // Canonical captive portal check
    server.on("/canonical.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/");
    });

    // Firmware changelog - static JSON compiled into the firmware (include/Changelog.h)
    server.on("/api/changelog", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncWebServerResponse* response = request->beginResponse(200, "application/json",
            reinterpret_cast<const uint8_t*>(CHANGELOG_JSON), strlen(CHANGELOG_JSON));
        response->addHeader("Cache-Control", "no-cache");
        request->send(response);
    });

    // Debug control API - GET current debug state
    server.on("/api/debug", HTTP_GET, [](AsyncWebServerRequest* request) {
        StaticJsonDocument<256> doc;
        doc["enabled"] = Debug::isEnabled();

        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });

    // Debug control API - POST to toggle debug state
    server.on("/api/debug", HTTP_POST, [](AsyncWebServerRequest* request) {}, nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            // Parse JSON body
            StaticJsonDocument<256> doc;
            DeserializationError error = deserializeJson(doc, data, len);

            if (error) {
                request->send(400, "application/json", "{\"success\":false,\"message\":\"Invalid JSON\"}");
                return;
            }

            if (!doc.containsKey("enabled")) {
                request->send(400, "application/json", "{\"success\":false,\"message\":\"Missing 'enabled' field\"}");
                return;
            }

            bool enabled = doc["enabled"];
            Debug::setEnabled(enabled);

            StaticJsonDocument<256> response;
            response["success"] = true;
            response["enabled"] = enabled;
            response["message"] = enabled ? "Debug output enabled" : "Debug output disabled";

            String responseStr;
            serializeJson(response, responseStr);
            request->send(200, "application/json", responseStr);
        }
    );

    // Event journal (text/plain, streamed in chunks from the AsyncTCP task; never blocks the loop).
    // "/api/events" also matches "/api/events/<x>" in this server, so the longer routes go first.
    // GET /api/events/download — /events.1 then /events.log, then the RAM lines, as one attachment
    // (flash writes off: the files are read-only history and each part gets a "# ---" label line)
    server.on("/api/events/download", HTTP_GET, [](AsyncWebServerRequest* request) {
        std::shared_ptr<EventJournal::Stream> st = EventJournal::openStream(0);
        AsyncWebServerResponse* response = request->beginChunkedResponse("text/plain",
            [st](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
                (void)index;
                const size_t r = st->read(buffer, maxLen);
                return r == EventJournal::Stream::TRY_AGAIN ? RESPONSE_TRY_AGAIN : r;
            });
        char disp[80];
        snprintf(disp, sizeof(disp), "attachment; filename=\"%s-events-boot%lu.log\"",
                 apSsid_, (unsigned long)EventJournal::bootNumber());
        response->addHeader("Content-Disposition", disp);
        response->addHeader("Cache-Control", "no-cache");
        request->send(response);
    });
    // Journal flash-write switch (NVS journal/fs, default off) — same style as /api/debug.
    // GET → {"fs":bool}; POST {"fs":bool} → applied by the main loop (journal_fs line + flush).
    server.on("/api/events/config", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "application/json",
                      EventJournal::flashWritesEnabled() ? "{\"fs\":true}" : "{\"fs\":false}");
    });
    server.on("/api/events/config", HTTP_POST, [](AsyncWebServerRequest* request) {}, nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            StaticJsonDocument<64> doc;
            DeserializationError error = deserializeJson(doc, data, len);
            if (error) {
                request->send(400, "application/json", "{\"success\":false,\"message\":\"Invalid JSON\"}");
                return;
            }
            if (!doc["fs"].is<bool>()) {
                request->send(400, "application/json", "{\"success\":false,\"message\":\"Missing 'fs' field\"}");
                return;
            }
            const bool fs = doc["fs"];
            EventJournal::setFlashWrites(fs);
            request->send(200, "application/json",
                          fs ? "{\"success\":true,\"fs\":true}" : "{\"success\":true,\"fs\":false}");
        }
    );
    // POST /api/events/clear — executed by the main loop (both files + RAM, SYS I journal_cleared)
    server.on("/api/events/clear", HTTP_POST, [](AsyncWebServerRequest* request) {
        EventJournal::requestClear();
        request->send(200, "application/json", "{\"ok\":true}");
    });

    // GET /api/events?tail=N — last N lines (default 100, max 500), RAM lines included.
    // Headers X-Journal-Fs (0/1) and X-Journal-Ram-Lines (lines held in RAM) feed the card status.
    server.on("/api/events", HTTP_GET, [](AsyncWebServerRequest* request) {
        long n = 100;
        if (request->hasParam("tail")) {
            n = request->getParam("tail")->value().toInt();
        }
        if (n <= 0) n = 100;
        if (n > 500) n = 500;
        std::shared_ptr<EventJournal::Stream> st = EventJournal::openStream((size_t)n);
        AsyncWebServerResponse* response = request->beginChunkedResponse("text/plain",
            [st](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
                (void)index;
                const size_t r = st->read(buffer, maxLen);
                return r == EventJournal::Stream::TRY_AGAIN ? RESPONSE_TRY_AGAIN : r;
            });
        response->addHeader("Cache-Control", "no-cache");
        response->addHeader("X-Journal-Fs", EventJournal::flashWritesEnabled() ? "1" : "0");
        response->addHeader("X-Journal-Ram-Lines", String((unsigned long)st->ramLines()));
        request->send(response);
    });
    // GET /api/brake/trace — the ready brake stroke recording as a CSV attachment (change
    // add-brake-current-contact-control, design D20), streamed in chunks from the AsyncTCP task:
    // the control loop is never blocked. 409 {"error":"no trace"} unless a trace is ready; the
    // download ends early if a new recording is armed meanwhile (sequence number changed). No
    // other route starts with /api/brake, so the prefix match of this server cannot shadow it.
    server.on("/api/brake/trace", HTTP_GET, [](AsyncWebServerRequest* request) {
        if (BrakeCurrentSense::traceState() != BrakeCurrentSense::RecState::READY) {
            request->send(409, "application/json", "{\"error\":\"no trace\"}");
            return;
        }
        struct TraceStream {
            uint32_t seq = 0;
            int32_t hdr = 0;       // next header line (include/BrakeDiagLaw.h), −1 = rows
            int32_t row = 0;       // next data row, 0..count-1
            uint16_t count = 0;
            BrakeTraceHeaderInfo info = {};
            char line[200];        // one CSV line at a time (header lines < 200 B)
            size_t len = 0;
            size_t pos = 0;
            bool done = false;
        };
        std::shared_ptr<TraceStream> st = std::make_shared<TraceStream>();
        st->seq = BrakeCurrentSense::traceSeq();
        st->count = BrakeCurrentSense::traceCount();
        {
            const BrakeCurrentSense::TraceMeta m = BrakeCurrentSense::traceMeta();
            st->info = BrakeTraceHeaderInfo{FIRMWARE_VERSION, BOARD_NAME, millis(), m.startUptimeMs, st->count,
                                            BRAKE_IS_SAMPLE_MS, m.travelMs, m.holdPwm, BRAKE_IS_MV_PER_A,
                                            BRAKE_IS_SAT_MV};
        }
        AsyncWebServerResponse* response = request->beginChunkedResponse("text/csv",
            [st](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
                (void)index;
                size_t out = 0;
                while (out < maxLen) {
                    if (st->pos >= st->len) {
                        // Next line. A new recording armed meanwhile ends the file here.
                        if (st->done || BrakeCurrentSense::traceSeq() != st->seq ||
                            BrakeCurrentSense::traceState() != BrakeCurrentSense::RecState::READY) {
                            st->done = true;
                            break;
                        }
                        // Same text as the USB console's `brake rec dump` (include/BrakeDiagLaw.h).
                        int n = 0;
                        if (st->hdr >= 0) {
                            n = brakeTraceHeaderLine(st->hdr, st->line, sizeof(st->line), st->info);
                            st->hdr = (n > 0) ? st->hdr + 1 : -1;
                        }
                        if (st->hdr < 0) {
                            if (st->row < (int32_t)st->count) {
                                BrakeCurrentSense::TraceSample smp;
                                if (!BrakeCurrentSense::traceSample((uint16_t)st->row, smp)) {
                                    st->done = true;
                                    break;
                                }
                                const int mv = (smp.mv == BrakeCurrentSense::TRACE_MV_NONE) ? -1 : (int)smp.mv;
                                n = brakeTraceRowLine(st->line, sizeof(st->line), smp.t,
                                    BrakeCurrentSense::traceDriveToRaw(smp.drive),
                                    (smp.flags & BrakeCurrentSense::TRACE_F_CH2) != 0, mv,
                                    (smp.flags & BrakeCurrentSense::TRACE_F_IN5) != 0,
                                    (smp.flags & BrakeCurrentSense::TRACE_F_SAT) != 0);
                                st->row++;
                            } else {
                                st->done = true;
                                break;
                            }
                        }
                        if (n <= 0) { st->done = true; break; }
                        st->len = ((size_t)n < sizeof(st->line)) ? (size_t)n : sizeof(st->line) - 1;
                        st->pos = 0;
                    }
                    const size_t take = min(maxLen - out, st->len - st->pos);
                    memcpy(buffer + out, st->line + st->pos, take);
                    st->pos += take;
                    out += take;
                }
                return out;   // 0 ends the chunked response
            });
        char disp[80];
        snprintf(disp, sizeof(disp), "attachment; filename=\"%s-brake-trace.csv\"", apSsid_);
        response->addHeader("Content-Disposition", disp);
        response->addHeader("Cache-Control", "no-cache");
        request->send(response);
    });

    // OTA firmware update endpoint
    server.on("/update", HTTP_POST,
        // Handler when upload finishes
        [this](AsyncWebServerRequest* request) {
            bool success = !Update.hasError();

            if (success) {
                Debug::printlnFeature(DebugFeature::WEB,"[WEB OTA] Update successful, rebooting...");
                request->send(200, "text/plain", "OK");

                // Controlled reboot: journal it and flush the journal first (a filesystem
                // update has already suspended the journal's file output).
                EventJournal::flushNow(otaUpdateType == U_SPIFFS ? "ota_fs" : "ota");

                // Reboot after short delay to allow response to be sent
                delay(1000);
                ESP.restart();
            } else {
                String error = "Update failed: ";
                error += Update.errorString();
                Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] %s\n", error.c_str());
                request->send(500, "text/plain", error);
            }

            otaInProgress = false;
        },
        // Upload handler for data chunks
        [this](AsyncWebServerRequest* request, const String& filename, size_t index, uint8_t* data, size_t len, bool final) {
            // Start of upload
            if (index == 0) {
                // Determine update type from query parameter or filename
                otaUpdateType = U_FLASH;  // Default: firmware update
                String updateTypeName = "firmware";

                // Check for ?type= query parameter
                if (request->hasParam("type")) {
                    String type = request->getParam("type")->value();
                    if (type == "littlefs" || type == "spiffs" || type == "filesystem") {
                        otaUpdateType = U_SPIFFS;
                        updateTypeName = "LittleFS";
                        EventJournal::suspendFs();   // no journal file I/O from here on
                        FILESYSTEM.end();
                    }
                }
                // Or detect from filename (pio buildfs generates littlefs.bin)
                else if (filename.indexOf("littlefs") >= 0 || filename.indexOf("spiffs") >= 0 || filename.indexOf("filesystem") >= 0) {
                    otaUpdateType = U_SPIFFS;
                    updateTypeName = "LittleFS";
                    EventJournal::suspendFs();   // no journal file I/O from here on
                    FILESYSTEM.end();
                }

                Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Starting %s update: %s\n", updateTypeName.c_str(), filename.c_str());
                Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] File size: %zu bytes\n", request->contentLength());
                Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Free heap before update: %u bytes\n", ESP.getFreeHeap());

                otaInProgress = true;

                // Begin OTA update with specified type and size
                size_t updateSize;
                if (otaUpdateType == U_SPIFFS) {
                    // For LittleFS, use UPDATE_SIZE_UNKNOWN to let Update library determine size
                    updateSize = UPDATE_SIZE_UNKNOWN;
                    Debug::printlnFeature(DebugFeature::WEB,"[WEB OTA] Using UPDATE_SIZE_UNKNOWN for LittleFS");
                } else {
                    // For firmware, use actual content length
                    updateSize = request->contentLength();
                    if (updateSize == 0) {
                        updateSize = UPDATE_SIZE_UNKNOWN;
                    }
                }

                if (!Update.begin(updateSize, otaUpdateType)) {
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Begin failed: %s\n", Update.errorString());
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Requested size: %zu, Update type: %d\n", updateSize, otaUpdateType);
                    otaInProgress = false;

                    // Remount SPIFFS if it was unmounted for failed SPIFFS update
                    if (otaUpdateType == U_SPIFFS) {
                        Debug::printlnFeature(DebugFeature::WEB,"[WEB OTA] Remounting LittleFS after failed update...");
                        FILESYSTEM.begin(false);
                    }
                    return;
                }
            }

            // Write firmware/filesystem chunk
            if (len) {
                size_t written = Update.write(data, len);
                if (written != len) {
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Write failed at %zu bytes (wrote %zu of %zu bytes)\n", index, written, len);
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Error: %s\n", Update.errorString());
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Free heap: %u bytes\n", ESP.getFreeHeap());
                    return;
                }

                // Log progress every 64KB
                if (index % (64 * 1024) == 0 && index > 0) {
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Progress: %zu bytes written (free heap: %u)\n", index + len, ESP.getFreeHeap());
                }
            }

            // End of upload
            if (final) {
                if (Update.end(true)) {
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] Update complete: %zu bytes\n", index + len);
                } else {
                    Debug::printfFeature(DebugFeature::WEB,"[WEB OTA] End failed: %s\n", Update.errorString());

                    // Remount SPIFFS if it was unmounted for failed SPIFFS update
                    if (otaUpdateType == U_SPIFFS) {
                        Debug::printlnFeature(DebugFeature::WEB,"[WEB OTA] Remounting LittleFS after failed update...");
                        FILESYSTEM.begin(false);
                    }
                }
            }
        }
    );

    // Serve static files from SPIFFS
    server.serveStatic("/", FILESYSTEM, "/");

    // Handle 404 - redirect to main page for captive portal
    server.onNotFound([](AsyncWebServerRequest* request) {
        // Redirect to main page instead of showing 404
        request->redirect("/");
    });

    Debug::printlnFeature(DebugFeature::WEB,"  ✓ Web server configured");
    Debug::printlnFeature(DebugFeature::WEB,"  ✓ Captive portal endpoints added");
}

void WebPortal::setupWebSocket() {
    Debug::printlnFeature(DebugFeature::WEB,"Setting up WebSocket...");

    // Attach WebSocket event handler (using lambda to call member function)
    ws.onEvent([this](AsyncWebSocket* server, AsyncWebSocketClient* client,
                      AwsEventType type, void* arg, uint8_t* data, size_t len) {
        this->onWebSocketEvent(server, client, type, arg, data, len);
    });

    // Add WebSocket handler to server
    server.addHandler(&ws);

    Debug::printlnFeature(DebugFeature::WEB,"  ✓ WebSocket configured on /ws");
}

void WebPortal::setupOTA() {
    Debug::printlnFeature(DebugFeature::WEB,"Setting up OTA updates...");

    // Set OTA hostname
    ArduinoOTA.setHostname(otaHostname_);

    // Set OTA password if configured
    if (strlen(OTA_PASSWORD) > 0) {
        ArduinoOTA.setPassword(OTA_PASSWORD);
    }

    // OTA callbacks
    ArduinoOTA.onStart([this]() {
        String type;
        if (ArduinoOTA.getCommand() == U_FLASH) {
            type = "sketch";
        } else {  // U_SPIFFS or U_FILESYSTEM
            type = "filesystem";
            // Unmount filesystem before OTA (the event journal stops its file I/O first)
            EventJournal::suspendFs();
            FILESYSTEM.end();
        }
        Debug::printlnFeature(DebugFeature::WEB,"\n[OTA] Starting update: " + type);
        otaInProgress = true;

        // Notify web clients
        sendResponse(true, "OTA update started");
    });

    ArduinoOTA.onEnd([this]() {
        Debug::printlnFeature(DebugFeature::WEB,"\n[OTA] Update complete");
        // ArduinoOTA reboots right after this callback: journal + flush first.
        EventJournal::flushNow(ArduinoOTA.getCommand() == U_FLASH ? "ota" : "ota_fs");
        otaInProgress = false;
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        static unsigned int lastPercent = 0;
        unsigned int percent = (progress / (total / 100));
        if (percent != lastPercent && percent % 10 == 0) {
            Debug::printfFeature(DebugFeature::WEB,"[OTA] Progress: %u%%\n", percent);
            lastPercent = percent;
        }
    });

    ArduinoOTA.onError([this](ota_error_t error) {
        Debug::printfFeature(DebugFeature::WEB,"[OTA] Error[%u]: ", error);
        String errorMsg;
        if (error == OTA_AUTH_ERROR) errorMsg = "Auth Failed";
        else if (error == OTA_BEGIN_ERROR) errorMsg = "Begin Failed";
        else if (error == OTA_CONNECT_ERROR) errorMsg = "Connect Failed";
        else if (error == OTA_RECEIVE_ERROR) errorMsg = "Receive Failed";
        else if (error == OTA_END_ERROR) errorMsg = "End Failed";
        else errorMsg = "Unknown Error";

        Debug::printlnFeature(DebugFeature::WEB,errorMsg);
        otaInProgress = false;

        // Notify web clients
        sendResponse(false, "OTA failed: " + errorMsg);
    });

    ArduinoOTA.begin();
    Debug::printfFeature(DebugFeature::WEB,"  ✓ OTA configured (hostname: %s)\n", otaHostname_);
}

void WebPortal::setupDNS() {
    Debug::printlnFeature(DebugFeature::WEB,"Setting up DNS server for captive portal...");

    // Start DNS server on port 53, redirect all requests to AP IP
    // This makes the captive portal work by catching all DNS queries
    dnsServer.start(53, "*", WiFi.softAPIP());

    Debug::printlnFeature(DebugFeature::WEB,"  ✓ DNS server started (captive portal enabled)");
}

bool WebPortal::mountFilesystem() {
    Debug::printlnFeature(DebugFeature::WEB,"Mounting LittleFS filesystem...");

    if (!FILESYSTEM.begin(false)) {  // false = don't format on fail
        Debug::printlnFeature(DebugFeature::WEB,"  ✗ LittleFS mount failed");
        Debug::printlnFeature(DebugFeature::WEB,"  ! Run 'pio run -t uploadfs' to upload filesystem");
        return false;
    }

    Debug::printlnFeature(DebugFeature::WEB,"  ✓ LittleFS mounted");

    // Web page: the build packs /index.html.gz (tools/fs_gzip.py); an older image may hold
    // the plain /index.html. Both are served by the library (design D5/D6).
    if (FILESYSTEM.exists("/index.html.gz")) {
        File f = FILESYSTEM.open("/index.html.gz", "r");
        Debug::printfFeature(DebugFeature::WEB,"  ✓ Web page: /index.html.gz (%u B, gzip)\n",
                             f ? (unsigned)f.size() : 0u);
        if (f) f.close();
    } else if (FILESYSTEM.exists("/index.html")) {
        File f = FILESYSTEM.open("/index.html", "r");
        Debug::printfFeature(DebugFeature::WEB,"  ✓ Web page: /index.html (%u B)\n",
                             f ? (unsigned)f.size() : 0u);
        if (f) f.close();
    } else {
        Debug::printlnFeature(DebugFeature::WEB,"  ⚠ Web page not found (/index.html.gz or /index.html) — run 'pio run -t uploadfs'");
    }

    return true;
}

// ============================================================================
// PRIVATE METHODS - WEBSOCKET HANDLERS
// ============================================================================

void WebPortal::onWebSocketEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                                  AwsEventType type, void* arg, uint8_t* data, size_t len) {
    switch (type) {
        case WS_EVT_CONNECT:
            Debug::printfFeature(DebugFeature::WEB,"[WebSocket] Client #%     connected from %s\n",
                         client->id(), client->remoteIP().toString().c_str());
            // Full queue drops the message for this client instead of closing it (design D2)
            client->setCloseClientOnQueueFull(false);
            lastActivityTime = millis();
            break;

        case WS_EVT_DISCONNECT:
            Debug::printfFeature(DebugFeature::WEB,"[WebSocket] Client #%u disconnected\n", client->id());
            // If this was the controlling client, clear command
            currentCommand.hasCommand = false;
            break;

        case WS_EVT_DATA: {
            AwsFrameInfo* info = (AwsFrameInfo*)arg;
            if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
                // Complete text frame received
                if (parseWebCommand(data, len)) {
                    lastCommandTime = millis();
                    lastActivityTime = millis();
                    Debug::printfFeature(DebugFeature::WEB,"[WebSocket] Command received: %s\n", currentCommand.cmd.c_str());
                } else {
                    Debug::printlnFeature(DebugFeature::WEB,"[WebSocket] Failed to parse command");
                    sendResponse(false, "Invalid command format");
                }
            }
            break;
        }

        case WS_EVT_PONG:
        case WS_EVT_ERROR:
            break;
    }
}

bool WebPortal::parseWebCommand(uint8_t* data, size_t len) {
    // Parse JSON command
    StaticJsonDocument<256> doc;
    DeserializationError error = deserializeJson(doc, data, len);

    if (error) {
        Debug::printfFeature(DebugFeature::WEB,"[WebSocket] JSON parse error: %s\n", error.c_str());
        return false;
    }

    // Extract command fields
    if (!doc.containsKey("cmd")) {
        return false;
    }

    currentCommand.cmd = doc["cmd"].as<String>();
    currentCommand.hasCommand = true;

    // Extract primary value (optional — some commands carry no value)
    currentCommand.strValue = "";
    currentCommand.floatValue = 0.0f;
    currentCommand.boolValue = false;
    currentCommand.relay = doc["relay"] | 0;   // set_relay_test relay number; 0 if absent
    // brake_test time in ms; a fractional value is rounded, 0 if absent
    currentCommand.ms = doc["ms"].is<float>() ? (int32_t)lroundf(doc["ms"].as<float>()) : 0;
    if (doc.containsKey("value")) {
        if (doc["value"].is<bool>()) {
            currentCommand.boolValue = doc["value"].as<bool>();
        } else if (doc["value"].is<const char*>()) {
            currentCommand.strValue = doc["value"].as<String>();
        } else if (doc["value"].is<float>() || doc["value"].is<int>()) {
            currentCommand.floatValue = doc["value"].as<float>();
        }
    }

    // Optional secondary string (e.g. gear name alongside a float value)
    if (doc.containsKey("strValue")) {
        currentCommand.strValue = doc["strValue"].as<String>();
    }

    return true;
}

// ============================================================================
// PRIVATE METHODS - JSON FORMATTING
// ============================================================================

String WebPortal::createTelemetryJSON(const Telemetry& telemetry) {
    // Capacity headroom: ~80 top-level fields (incl. 4 steering-VESC fields, 20 steering
    // angle-sensor / mode fields (steer_mode: one more slot, static token stored by pointer;
    // steer_sensor_inv: one bool slot, ~25 B of JSON), wheel_lock_fitted, the relay_test bitfield, the
    // 5 rail / board-I/O fields, the 17 hall-speed / limiter / distance fields (incl. speed_limit_floor /
    // speed_limit_sat / speed_limit_sat_held: 3 slots + one ~4 B copied string; speed_pulse_total: one
    // more slot, key stored by pointer, ~30 B of JSON; speed_limit_slew since 1.5.12: one slot + a
    // ~6 B copied string; boost_enabled since 1.5.13: one bool slot, ~21 B of JSON;
    // throttle_open_slew since 1.5.16: one integer slot, key stored by pointer, ~25 B of JSON;
    // the park correction since 1.5.18: 9 top-level slots (steer_park_enabled / _d1..3 / _t1..3 /
    // _tol / _max) + the nested steer_park_last object (1 slot + 5 member slots), keys by
    // pointer, two copied strings (tol ~4 B, residual ~6 B), ≈ 15 slots × 16 B ≈ 250 B of memory
    // and ≈ 270 B of JSON) and the
    // 4 steering speed-scaling fields, steer_vin / steer_vin_low / ecu_voltage_low,
    // wifi_ssid / wifi_ip) + a 16-element
    // array + the nested probe / po / bm / dtc / gearDefaults objects, plus copied
    // String values. Sized to 4096 to leave room for the transient `probe` object (only present
    // while probe results are fresh). 4608 since 1.5.6: each answered candidate PID also
    // carries its whole reply frame ("frm", ~31 B copied string) and the list grew to 11 PIDs.
    // 8192 since 1.5.7: the transient `sniff` object (CAN sniffer) adds up to 32 rows of
    // 5 slots + a 17 B copied data string (~115 B each, ~3.8 KB) and can coexist with `probe`.
    // 9216 since 1.5.18: counted at 16 B per slot (ESP32), the worst case — CAN connected, `probe`
    // with all 11 PIDs answered (frm + dec) and a full 32-row `sniff` — is ≈ 438 slots (7008 B)
    // + ≈ 1.23 KB of copied strings ≈ 8.24 KB with the park fields (≈ 7.99 KB without them), i.e.
    // only ≈ 200 B of headroom at 8192 before and none after; 9216 restores ≈ 1 KB. The steady
    // state (no probe / sniff) is ≈ 2.2 KB.
    // Brake tuning since 1.5.23: brake_travel_ms / brake_hold_pwm / brake_released, 3 scalar
    // slots (keys by pointer, ≈ 48 B of memory, ≈ 60 B of JSON; brake_pct already existed) —
    // worst case ≈ 8.29 KB, still ≈ 0.9 KB of headroom at 9216 (size unchanged).
    // Relay board selection since 1.5.24: relay_board / _addr / _cfg / _reboot / _error, 5 scalar
    // slots (keys by pointer, token values static strings by pointer, nothing copied; ≈ 80 B of
    // memory, ≤ 130 B of JSON) — worst case ≈ 8.37 KB, ≈ 0.85 KB under 9216 (size unchanged).
    // 1.6.9 (Relay_v2 TCA9554): no new field — only new static token values ("tca9554",
    // "kind_unknown"), stored by pointer, so the document memory is unchanged and the JSON grows
    // by at most a few bytes ("kind_unknown" is shorter than "multiple_xl9535").
    // Pre-crank delay since 1.5.33: crank_dwell_ms, 1 scalar slot (key by pointer, ≈ 16 B of
    // memory, ≈ 22 B of JSON) — worst case ≈ 8.39 KB, ≈ 0.83 KB under 9216 (size unchanged).
    // Speed governor since 1.5.35: gov_en / gov_state / gov_sp / gov_out / gov_sat / gov_kp /
    // gov_ki / gov_acc / gov_dec / gov_launch, 10 scalar slots (keys by pointer, gov_state a
    // static token by pointer; 6 copied number strings ≈ 28 B) ≈ 10 × 16 + 28 ≈ 0.19 KB of memory,
    // ≈ 170 B of JSON — worst case ≈ 8.39 + 0.19 ≈ 8.58 KB, ≈ 0.64 KB under 9216 (size unchanged).
    // Starter time limit since 1.5.36: crank_max_ms, 1 scalar slot (key by pointer, ≈ 16 B of
    // memory, ≈ 22 B of JSON) — worst case ≈ 8.58 + 0.02 ≈ 8.60 KB, ≈ 0.62 KB under 9216 (size
    // unchanged).
    // CAN task health since 1.5.38: can_int / can_rx_drop / can_rx_ovr / can_rx_hwm / can_tx_fail /
    // can_busy_max_us, 6 scalar slots (keys by pointer, can_int a static token by pointer, nothing
    // copied; ≈ 96 B of memory, ≈ 110 B of JSON) — worst case ≈ 8.60 + 0.10 ≈ 8.70 KB, ≈ 0.52 KB
    // under 9216 (size unchanged).
    // Headlight washer since 1.6.3: washer_fitted / washer_on / washer_left_ms / washer_pulse_ms,
    // 4 scalar slots (keys by pointer, nothing copied; ≈ 64 B of memory, ≈ 80 B of JSON) — worst
    // case ≈ 8.70 + 0.06 ≈ 8.77 KB, ≈ 0.45 KB under 9216 (size unchanged).
    // Remote-control status since 1.6.4: rc_remote / rc_chancount / rc_fresh / rc_rate / rc_age /
    // ap_armed, 6 scalar slots (keys by pointer, nothing copied; ≈ 96 B of memory, ≈ 110 B of
    // JSON) — worst case ≈ 8.77 + 0.10 ≈ 8.87 KB, ≈ 0.35 KB under 9216 (size unchanged).
    // Remote channel raw values since 1.6.5 (update-remote-status-card): rc_ch, an 8-element array
    // of uint16 (1 member slot + 8 element slots, nothing copied; ≈ 144 B of memory, ≤ 51 B of
    // JSON) — worst case ≈ 8.87 + 0.14 ≈ 9.01 KB, only ≈ 0.21 KB under 9216, so the document grows
    // to 10240 (the size aztec already uses; +1 KB of static RAM) — ≈ 1.23 KB of headroom.
    // Brake motor current since 1.6.10 (add-brake-current-contact-control, stage 1): brake_is_mv /
    // brake_is_pk / brake_is_ok / brake_rec, 4 scalar slots (keys by pointer, nothing copied; ≈ 64 B
    // of memory, ≈ 75 B of JSON) — worst case ≈ 9.01 + 0.06 ≈ 9.07 KB, ≈ 1.17 KB under 10240 (size
    // unchanged). The stroke trace is never in telemetry (GET /api/brake/trace).
    // Static (single caller: the main-loop broadcast) so the larger document is off the stack.
    static StaticJsonDocument<10240> doc;
    doc.clear();

    doc["timestamp"] = telemetry.timestamp;
    doc["gear"] = telemetry.gear;
    doc["hall_position"] = telemetry.hall_position;
    doc["brake_pct"] = telemetry.brake_pct;             // position estimate, 0-100 %
    doc["brake_travel_ms"] = telemetry.brake_travel_ms; // ms
    doc["brake_hold_pwm"] = telemetry.brake_hold_pwm;   // 0-100, 0 = no hold push
    doc["brake_released"] = telemetry.brake_released;   // In5 endstop
    doc["brake_is_mv"] = telemetry.brake_is_mv;         // brake motor current, node mV (-1 = invalid)
    doc["brake_is_pk"] = telemetry.brake_is_pk;         // peak since the previous frame, mV
    doc["brake_is_ok"] = telemetry.brake_is_ok;         // current sense valid
    doc["brake_rec"] = telemetry.brake_rec;             // stroke recorder state 0-3
    doc["throttle_us"] = telemetry.throttle_us;
    doc["throttle_idle_us"] = telemetry.throttle_idle_us;
    doc["throttle_full_us"] = telemetry.throttle_full_us;
    doc["throttle_calibrating"] = telemetry.throttle_calibrating;
    doc["steering_pct"] = telemetry.steering_pct;
    // Steering angle sensor (Bosch LWS on CAN): degrees, firmware sign (+ = right).
    // Unset / invalid values are JSON null — never NaN, never a sentinel number.
    // ((const char*)nullptr is ArduinoJson 6's way to store a null.)
    if (telemetry.steer_angle_valid) doc["steer_angle"] = serialized(String(telemetry.steer_angle, 1));
    else                             doc["steer_angle"] = (const char*)nullptr;
    if (telemetry.steer_rate_valid)  doc["steer_rate"] = (int32_t)telemetry.steer_rate;
    else                             doc["steer_rate"] = (const char*)nullptr;
    if (telemetry.steer_left_set)    doc["steer_left"] = serialized(String(telemetry.steer_left, 1));
    else                             doc["steer_left"] = (const char*)nullptr;
    if (telemetry.steer_right_set)   doc["steer_right"] = serialized(String(telemetry.steer_right, 1));
    else                             doc["steer_right"] = (const char*)nullptr;
    if (telemetry.steer_lws_seen) {
        doc["steer_lws_ok"] = telemetry.steer_lws_ok;
        doc["steer_lws_cal"] = telemetry.steer_lws_cal;
        doc["steer_lws_adj"] = telemetry.steer_lws_adj;
        doc["steer_lws_fault_code"] = telemetry.steer_lws_fault_code;
    } else {
        doc["steer_lws_ok"] = (const char*)nullptr;
        doc["steer_lws_cal"] = (const char*)nullptr;
        doc["steer_lws_adj"] = (const char*)nullptr;
        doc["steer_lws_fault_code"] = (const char*)nullptr;
    }
    doc["steer_sensor_fault"] = telemetry.steer_sensor_fault;   // static token, stored by pointer
    doc["steer_mode"] = telemetry.steer_mode;                   // position | rate | blocked, static token
    doc["steer_sensor_ok"] = telemetry.steer_sensor_ok;
    doc["steer_calibrated"] = telemetry.steer_calibrated;
    doc["steer_range_warning"] = telemetry.steer_range_warning;
    doc["steer_sensor_inv"] = telemetry.steer_sensor_inv;   // always a bool (RAM copy of NVS `inv`)
    doc["steer_lws_fps"] = telemetry.steer_lws_fps;
    doc["steer_lws_crc_err"] = telemetry.steer_lws_crc_err;
    doc["steer_lws_cnt_err"] = telemetry.steer_lws_cnt_err;
    doc["steer_lws_miss"] = telemetry.steer_lws_miss;
    doc["steer_zero_state"] = telemetry.steer_zero_state;       // static token
    if (telemetry.steer_zero_error) doc["steer_zero_error"] = telemetry.steer_zero_error;   // static token
    else                            doc["steer_zero_error"] = (const char*)nullptr;
    doc["steer_motor_current"] = telemetry.steer_motor_current;
    doc["steer_fet_temp"] = telemetry.steer_fet_temp;
    doc["steer_vesc_fault"] = telemetry.steer_vesc_fault;
    doc["steer_driver_ok"] = telemetry.steer_driver_ok;
    // VESC input voltage (V) + low flag; the UI ignores both while steer_driver_ok is false.
    doc["steer_vin"] = serialized(String(isfinite(telemetry.steer_vin) ? telemetry.steer_vin : 0.0f, 1));
    doc["steer_vin_low"] = telemetry.steer_vin_low;
    // Steering park correction: settings (the card fills from these) + the last result (RAM only).
    // Keys are literals (stored by pointer); tokens are static strings (by pointer).
    doc["steer_park_enabled"] = telemetry.steer_park_enabled;
    doc["steer_park_d1"] = telemetry.steer_park_d[0];
    doc["steer_park_d2"] = telemetry.steer_park_d[1];
    doc["steer_park_d3"] = telemetry.steer_park_d[2];
    doc["steer_park_t1"] = telemetry.steer_park_t[0];
    doc["steer_park_t2"] = telemetry.steer_park_t[1];
    doc["steer_park_t3"] = telemetry.steer_park_t[2];
    doc["steer_park_tol"] = serialized(String(telemetry.steer_park_tol, 1));
    doc["steer_park_max"] = telemetry.steer_park_max;
    {
        JsonObject parkLast = doc.createNestedObject("steer_park_last");
        parkLast["outcome"] = telemetry.steer_park_last_outcome;
        parkLast["pulses"] = telemetry.steer_park_last_pulses;
        const bool none = strcmp(telemetry.steer_park_last_outcome, "none") == 0;
        if (none) parkLast["residual"] = (const char*)nullptr;
        else      parkLast["residual"] = serialized(String(telemetry.steer_park_last_residual, 2));
        parkLast["duty"] = telemetry.steer_park_last_duty;
        parkLast["ms"] = telemetry.steer_park_last_ms;
    }
    doc["input_source"] = telemetry.input_source;
    doc["mav_active"] = telemetry.mav_active;
    doc["web_control"] = telemetry.web_control;

    // Hall speed sensor — deliberately OUTSIDE the CAN-connected block: speed is a
    // separate physical source with its own health, so it must display whenever the
    // sensor is live regardless of `can_status`.
    // THE PRESENTATION EDGE: the firmware carries m/s, the UI speaks km/h. These two
    // multiplications are the only place a road speed changes unit on the way out.
    doc["vehicle_speed"] = serialized(String(telemetry.vehicle_speed_ms * MS_TO_KMH, 1));
    doc["speed_valid"] = telemetry.speed_valid;
    doc["speed_ppr"] = telemetry.speed_ppr;
    // Running pulse total since boot (uint32, plain integer): the page measures ppr from its delta.
    doc["speed_pulse_total"] = telemetry.speed_pulse_total;
    doc["speed_circ_mm"] = serialized(String(telemetry.speed_circ_mm, 0));
    // The enforced ceiling, from the autopilot's SPEED_MAX alone. 0 = no limit.
    doc["speed_limit_kmh"] = serialized(String(telemetry.speed_limit_ms * MS_TO_KMH, 1));
    doc["speed_limit_ceil"] = serialized(String(telemetry.speed_limit_ceil, 0));
    doc["speed_limit_floor"] = serialized(String(telemetry.speed_limit_floor, 1));
    doc["speed_limit_slew"] = serialized(String(telemetry.speed_limit_slew, 1));
    doc["throttle_open_slew"] = telemetry.throttle_open_slew;   // %/s, 0 = opening limit off
    doc["speed_limit_sat"] = telemetry.speed_limit_sat;
    doc["speed_limit_sat_held"] = telemetry.speed_limit_sat_held;
    // Speed governor (change add-speed-governor). gov_state is a static token stored by pointer;
    // the setpoint is km/h at this presentation edge like every road speed.
    doc["gov_en"] = telemetry.gov_en;
    doc["gov_state"] = telemetry.gov_state ? telemetry.gov_state : "off";
    doc["gov_sp"] = serialized(String(telemetry.gov_sp_ms * MS_TO_KMH, 1));
    doc["gov_out"] = (int)lroundf(telemetry.gov_out);
    doc["gov_sat"] = telemetry.gov_sat;
    doc["gov_kp"] = serialized(String(telemetry.gov_kp, 2));
    doc["gov_ki"] = serialized(String(telemetry.gov_ki, 2));
    doc["gov_acc"] = serialized(String(telemetry.gov_acc, 1));
    doc["gov_dec"] = serialized(String(telemetry.gov_dec, 1));
    doc["gov_launch"] = serialized(String(telemetry.gov_launch, 1));
    // Steering speed scaling. These four stay in m/s, NOT km/h: the base is the same quantity
    // as the autopilot's MOT_SPD_SCA_BASE, which the operator sets in m/s in the ground station,
    // and a unit change here would make the two impossible to compare. 1.00 = not scaling.
    doc["steer_scale"] = serialized(String(telemetry.steer_scale, 2));
    doc["steer_sca_base"] = serialized(String(telemetry.steer_sca_base_ms, 2));
    doc["steer_sca_src"] = telemetry.steer_sca_src;   // 0 = none, 1 = local, 2 = autopilot
    doc["steer_test_speed"] = serialized(String(telemetry.steer_test_speed_ms, 2));
    // Distance counters, in km to 3 decimals. Emitted UNCONDITIONALLY — independent of CAN
    // status, MAVLink status and speed_valid: a recorded distance is not invalidated by a bus
    // going quiet or by the sensor going unhealthy. Display only; there is no reset command.
    // serialized() bypasses ArduinoJson's own NaN handling, so a non-finite float would emit a
    // bare `nan` token and break the WHOLE document for the browser's JSON.parse — the counters
    // are integers scaled by 1e-6 and cannot be non-finite, but the guard costs nothing.
    doc["odo_km"] = serialized(String(isfinite(telemetry.odo_km) ? telemetry.odo_km : 0.0f, 3));
    doc["trip_km"] = serialized(String(isfinite(telemetry.trip_km) ? telemetry.trip_km : 0.0f, 3));
    // Engine hour meter, in hours to 2 decimals. Emitted UNCONDITIONALLY and deliberately
    // OUTSIDE the CAN block below: accumulated running time is not invalidated by the bus
    // going quiet — it merely stops growing. Display only; there is no reset command here —
    // the trip hours are zeroed by the SAME GCS trip reset that clears the trip distance.
    doc["engine_hours"] = serialized(String(isfinite(telemetry.engine_hours) ? telemetry.engine_hours : 0.0f, 2));
    doc["engine_trip_hours"] = serialized(String(isfinite(telemetry.engine_trip_hours) ? telemetry.engine_trip_hours : 0.0f, 2));

    // CAN bus vehicle data
    if (telemetry.can_status == "connected") {
        doc["engine_rpm"] = telemetry.engine_rpm;
        doc["coolant_temp"] = telemetry.coolant_temp;
        doc["oil_temp"] = telemetry.oil_temp;
        doc["throttle_position"] = telemetry.throttle_position;
        doc["fuel_level"] = telemetry.fuel_level;
        doc["map_kpa"] = telemetry.map_kpa;
        doc["ecu_voltage"] = serialized(String(telemetry.module_voltage_mv / 1000.0f, 2));
        doc["ecu_voltage_low"] = telemetry.ecu_voltage_low;
        doc["intake_temp"] = telemetry.intake_temp;
        doc["engine_load"] = telemetry.engine_load;
    }
    doc["can_status"] = telemetry.can_status;

    // MAVLink command channel + link data
    JsonArray mavChannels = doc.createNestedArray("mav_channels");
    for (int i = 0; i < 16; i++) {
        mavChannels.add(telemetry.mav_channels[i]);
    }
    doc["mav_cmd_rate"] = telemetry.mav_cmd_rate;
    doc["mav_link_age"] = telemetry.mav_link_age;
    doc["mav_heartbeat_age"] = telemetry.mav_heartbeat_age;

    // Remote-control input state (RC_CHANNELS) — status line in "MAVLink Command Channels"
    doc["rc_remote"] = telemetry.rc_remote;         // 0 none, 1 pulse (DS-650), 2 level (TX12)
    doc["rc_chancount"] = telemetry.rc_chancount;
    doc["rc_fresh"] = telemetry.rc_fresh;
    doc["rc_rate"] = telemetry.rc_rate;
    doc["rc_age"] = telemetry.rc_age;
    doc["ap_armed"] = telemetry.ap_armed;           // 1 armed, 0 disarmed, -1 unknown
    JsonArray rcCh = doc.createNestedArray("rc_ch");  // CH3 4 5 6 9 10 11 12 raw µs, 0 = absent
    for (uint8_t i = 0; i < RC_TELEMETRY_CHANNEL_COUNT; i++) {
        rcCh.add(telemetry.rc_ch[i]);
    }

    // Gear switching state
    doc["gear_switching"] = telemetry.gear_switching;

    // Ignition and lighting state
    doc["ignition_state"] = telemetry.ignition_state;
    doc["is_cranking"] = telemetry.is_cranking;
    doc["crank_dwell_ms"] = telemetry.crank_dwell_ms;   // pre-crank dwell in use, ms
    doc["crank_max_ms"] = telemetry.crank_max_ms;       // starter time limit in use, ms
    doc["front_light_on"] = telemetry.front_light_on;
    doc["wheel_lock_on"] = telemetry.wheel_lock_on;
    doc["wheel_lock_fitted"] = telemetry.wheel_lock_fitted;   // false on aztec → UI shows "not fitted"
    doc["relay_test"] = telemetry.relay_test;   // web relay test, bit0 = Relay_1 … bit7 = Relay_8
    doc["washer_fitted"] = telemetry.washer_fitted;     // headlight washer fitted switch
    doc["washer_on"] = telemetry.washer_on;             // pulse running (Relay_8)
    doc["washer_left_ms"] = telemetry.washer_left_ms;   // remaining pulse time, ms
    doc["washer_pulse_ms"] = telemetry.washer_pulse_ms; // length of the next wash, ms

    // 24V boost rail + board I/O health — emitted unconditionally (independent of
    // CAN / MAVLink status) so a failing expander is always visible.
    doc["rail_24v"] = serialized(String(telemetry.rail_24v, 1));
    doc["boost_on"] = telemetry.boost_on;
    doc["rail_low"] = telemetry.rail_low;
    doc["io_input_fault"] = telemetry.io_input_fault;
    doc["io_raw"] = telemetry.io_raw;
    doc["io_relay_fault"] = telemetry.io_relay_fault;
    // Relay board selection: tokens are static strings (stored by pointer); the address is
    // null while no board is active, the error null while there is none.
    doc["relay_board"] = telemetry.relay_board;
    if (telemetry.relay_board_addr != 0) doc["relay_board_addr"] = telemetry.relay_board_addr;
    else                                 doc["relay_board_addr"] = (const char*)nullptr;
    doc["relay_board_cfg"] = telemetry.relay_board_cfg;
    doc["relay_board_reboot"] = telemetry.relay_board_reboot;
    if (telemetry.relay_board_error) doc["relay_board_error"] = telemetry.relay_board_error;
    else                             doc["relay_board_error"] = (const char*)nullptr;

    // Link recovery session totals + event journal size (-1 = flash writes on but impossible)
    doc["vesc_resync"] = telemetry.vesc_resync;
    doc["can_reinit"] = telemetry.can_reinit;
    // CAN task health (session values), independent of can_status; absent without the task
    if (telemetry.can_int != nullptr) {
        doc["can_int"] = telemetry.can_int;
        doc["can_rx_drop"] = telemetry.can_rx_drop;
        doc["can_rx_ovr"] = telemetry.can_rx_ovr;
        doc["can_rx_hwm"] = telemetry.can_rx_hwm;
        doc["can_tx_fail"] = telemetry.can_tx_fail;
        doc["can_busy_max_us"] = telemetry.can_busy_max_us;
    }
    doc["i2c_unlock"] = telemetry.i2c_unlock;
    doc["journal_bytes"] = telemetry.journal_bytes;   // writes off: RAM tail bytes
    doc["journal_fs"] = telemetry.journal_fs;         // journal flash-write switch

    // Firmware version and target board
    doc["firmware_version"] = telemetry.firmware_version;
    doc["board"] = telemetry.board;
    // Network identity (static AP constants); both stored by pointer — `telemetry` outlives doc.
    doc["wifi_ssid"] = telemetry.wifi_ssid;
    doc["wifi_ip"] = (const char*)telemetry.wifi_ip;

    // Gear default positions
    JsonObject gearDefaults = doc.createNestedObject("gear_defaults");
    gearDefaults["R"] = telemetry.gear_default_r;
    gearDefaults["N"] = telemetry.gear_default_n;
    gearDefaults["L"] = telemetry.gear_default_l;
    gearDefaults["H"] = telemetry.gear_default_h;

    doc["boost_target_rpm"] = telemetry.boost_target_rpm;
    doc["boost_enabled"] = telemetry.boost_enabled;

    // ECU capability probe results — emitted only while running or freshly completed.
    if (telemetry.probe_present) {
        const CANController::ProbeResults& p = telemetry.probe;
        JsonObject probe = doc.createNestedObject("probe");
        probe["running"] = p.running;
        probe["complete"] = p.complete;
        probe["status"] = p.status;
        probe["trunc"] = p.multiFrameTruncated;

        static const char hex[] = "0123456789ABCDEF";
        static const uint8_t groupPids[4] = {0x00, 0x20, 0x40, 0x60};

        JsonArray bitmaps = probe.createNestedArray("bitmaps");
        for (uint8_t g = 0; g < 4; g++) {
            if (!p.bitmaps[g].queried) continue;
            JsonObject bm = bitmaps.createNestedObject();
            bm["g"] = groupPids[g];
            bm["ans"] = p.bitmaps[g].answered;
            char raw[9];
            for (uint8_t j = 0; j < 4; j++) {
                raw[j * 2]     = hex[(p.bitmaps[g].raw[j] >> 4) & 0x0F];
                raw[j * 2 + 1] = hex[p.bitmaps[g].raw[j] & 0x0F];
            }
            raw[8] = '\0';
            bm["raw"] = raw;
        }

        JsonArray pids = probe.createNestedArray("pids");
        for (uint8_t i = 0; i < CANController::PROBE_CANDIDATE_COUNT; i++) {
            const CANController::ProbePidResult& pr = p.pids[i];
            JsonObject po = pids.createNestedObject();
            po["pid"] = pr.pid;
            po["sup"] = pr.supportedByBitmap;
            po["ans"] = pr.answered;
            char raw[9];
            for (uint8_t j = 0; j < pr.rawLen && j < 4; j++) {
                raw[j * 2]     = hex[(pr.raw[j] >> 4) & 0x0F];
                raw[j * 2 + 1] = hex[pr.raw[j] & 0x0F];
            }
            raw[pr.rawLen * 2] = '\0';
            po["raw"] = raw;
            if (pr.answered) {
                // Whole reply frame: "7E8 [8] 04 41 0C 12 34 00 00 00"
                char frm[32];
                snprintf(frm, sizeof(frm), "%03X [%u] %02X %02X %02X %02X %02X %02X %02X %02X",
                         pr.rxId, pr.rxDlc,
                         pr.rxFrame[0], pr.rxFrame[1], pr.rxFrame[2], pr.rxFrame[3],
                         pr.rxFrame[4], pr.rxFrame[5], pr.rxFrame[6], pr.rxFrame[7]);
                po["frm"] = frm;
            }
            if (pr.hasDecoded) {
                po["dec"] = pr.decoded;
            }
        }

        JsonObject dtc = probe.createNestedObject("dtc");
        dtc["q"] = p.dtc.queried;
        dtc["ans"] = p.dtc.answered;
        dtc["n"] = p.dtc.count;
        JsonArray codes = dtc.createNestedArray("codes");
        const char letters[4] = {'P', 'C', 'B', 'U'};
        for (uint8_t k = 0; k < p.dtc.codeCount; k++) {
            uint8_t hi = (p.dtc.codes[k] >> 8) & 0xFF;
            uint8_t lo = p.dtc.codes[k] & 0xFF;
            char code[6];
            code[0] = letters[(hi >> 6) & 0x03];
            code[1] = hex[(hi >> 4) & 0x03];
            code[2] = hex[hi & 0x0F];
            code[3] = hex[(lo >> 4) & 0x0F];
            code[4] = hex[lo & 0x0F];
            code[5] = '\0';
            codes.add(code);
        }
    }

    // CAN sniffer results — emitted only while running or freshly completed.
    if (telemetry.sniff != nullptr) {
        const CANController::SniffResults& sn = *telemetry.sniff;
        static const char hexd[] = "0123456789ABCDEF";
        JsonObject so = doc.createNestedObject("sniff");
        so["run"] = sn.running;
        so["done"] = sn.complete;
        so["win"] = sn.windowMs;
        so["el"] = sn.running ? (uint32_t)(millis() - sn.startedAtMs) : sn.windowMs;
        so["fr"] = sn.frames;
        so["ovf"] = sn.overflows;
        so["xid"] = sn.overflowIds;
        so["xsat"] = sn.overflowIdsSaturated;
        so["rfail"] = sn.restoreFailed;
        so["ofail"] = sn.openFailed;       // the CAN task could not open the filters
        so["qdrop"] = sn.queueDrops;       // frames dropped from the full receive queue
        JsonArray ids = so.createNestedArray("ids");
        for (uint8_t i = 0; i < sn.idCount; i++) {
            const CANController::SniffEntry& e = sn.entries[i];
            JsonObject r = ids.createNestedObject();
            r["id"] = e.id;
            r["x"] = e.ext ? 1 : 0;
            r["n"] = e.count;
            char d[17];   // DLC bytes as hex, no separators ("0441" + ...)
            uint8_t k = 0;
            for (uint8_t j = 0; j < e.dlc && j < 8; j++) {
                d[k++] = hexd[(e.data[j] >> 4) & 0x0F];
                d[k++] = hexd[e.data[j] & 0x0F];
            }
            d[k] = '\0';
            r["d"] = d;
            r["c"] = e.changed;
        }
    }

    if (doc.overflowed()) {
        Debug::printlnFeature(DebugFeature::WEB, "[WEB] WARNING: telemetry JSON overflowed — increase capacity");
    }

    String json;
    serializeJson(doc, json);

    // Capacity/size high-water mark. Logged only when a new peak is reached (not on
    // every 5 Hz broadcast), so both the steady state and the larger probe-present
    // peak are reported exactly once each.
    static size_t peakUsage = 0;
    if (doc.memoryUsage() > peakUsage) {
        peakUsage = doc.memoryUsage();
        Debug::printfFeature(DebugFeature::WEB,
            "[WEB] telemetry JSON peak: mem=%u/%u bytes, serialized=%u bytes%s%s\n",
            (unsigned)peakUsage, (unsigned)doc.capacity(), (unsigned)json.length(),
            telemetry.probe_present ? " (probe present)" : "",
            telemetry.sniff != nullptr ? " (sniff present)" : "");
    }

    return json;
}

String WebPortal::createResponseJSON(bool success, const String& message) {
    StaticJsonDocument<256> doc;

    doc["success"] = success;
    doc["message"] = message;

    String json;
    serializeJson(doc, json);
    return json;
}
