#include "lua_ble_hrm.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <cstring>

extern "C" {
    #include "lua.h"
    #include "lualib.h"
    #include "lauxlib.h"
}

// ============================================================================
// Internal state
// ============================================================================

static bool              s_connected = false;
static NimBLEClient    *s_pClient   = nullptr;
static NimBLERemoteCharacteristic *s_pHrmChar = nullptr;
static NimBLERemoteCharacteristic *s_pLocChar = nullptr;
static QueueHandle_t     s_hrm_queue = nullptr;
static lua_State        *s_lua_state = nullptr;
static int               s_lua_data_ref = LUA_NOREF;
static char              s_sensor_location[16] = "unknown";

// HRM Service and Characteristic UUIDs
static const NimBLEUUID HRM_SERVICE_UUID((uint16_t)0x180D);
static const NimBLEUUID HRM_MEASUREMENT_UUID((uint16_t)0x2A37);
static const NimBLEUUID BODY_SENSOR_LOC_UUID((uint16_t)0x2A38);

// Body sensor location lookup
static const char* SENSOR_LOCATIONS[] = {
    "other", "chest", "wrist", "finger", "hand", "ear_lobe", "foot"
};
static const int NUM_SENSOR_LOCATIONS = sizeof(SENSOR_LOCATIONS) / sizeof(SENSOR_LOCATIONS[0]);

// ============================================================================
// HRM Measurement Parser
// ============================================================================

static void parse_hrm_measurement(const uint8_t *data, size_t len, ble_hrm_data_t *out) {
    memset(out, 0, sizeof(ble_hrm_data_t));
    if (data == nullptr || len < 2) return;

    uint8_t flags = data[0];
    size_t offset = 1;

    // BPM: 8-bit or 16-bit
    if (flags & 0x01) {
        // 16-bit BPM
        if (offset + 2 > len) return;
        out->bpm = data[offset] | (data[offset + 1] << 8);
        offset += 2;
    } else {
        // 8-bit BPM
        if (offset + 1 > len) return;
        out->bpm = data[offset];
        offset += 1;
    }

    // Sensor contact
    out->contact_supported = (flags & 0x02) != 0;
    out->contact_detected  = (flags & 0x06) == 0x06;

    // Energy expended (optional)
    if (flags & 0x08) {
        if (offset + 2 <= len) {
            out->energy_expended = data[offset] | (data[offset + 1] << 8);
            out->has_energy = true;
            offset += 2;
        }
    }

    // RR intervals (optional)
    if (flags & 0x10) {
        out->rr_count = 0;
        while (offset + 2 <= len && out->rr_count < BLE_HRM_MAX_RR) {
            uint16_t rr_raw = data[offset] | (data[offset + 1] << 8);
            out->rr_intervals[out->rr_count] = rr_raw / 1024.0f;
            out->rr_count++;
            offset += 2;
        }
    }
}

// ============================================================================
// NimBLE Notification Callback (runs in NimBLE host task)
// ============================================================================

static void hrm_notify_cb(NimBLERemoteCharacteristic *pChar, uint8_t *pData, size_t length, bool isNotify) {
    if (pData == nullptr || length < 2) return;
    if (s_hrm_queue == nullptr) {
        Serial.println("[HRM] notify: queue not ready, dropping");
        return;
    }

    ble_hrm_data_t measurement;
    parse_hrm_measurement(pData, length, &measurement);

    Serial.printf("[HRM] notify: bpm=%d contact=%d rr_count=%d\n",
                  measurement.bpm, measurement.contact_detected, measurement.rr_count);

    if (xQueueSend(s_hrm_queue, &measurement, 0) != pdTRUE) {
        Serial.println("[HRM] notify: queue full, dropping");
    }
}

// ============================================================================
// NimBLE Client Callbacks
// ============================================================================

class HrmClientCallbacks : public NimBLEClientCallbacks {
    void onDisconnect(NimBLEClient *pClient) override {
        Serial.println("[HRM] Disconnected");
        s_connected = false;
        s_pHrmChar = nullptr;
        s_pLocChar = nullptr;
    }
};

static HrmClientCallbacks s_clientCallbacks;

// ============================================================================
// C API — Scan
// ============================================================================

int ble_hrm_scan_c(uint32_t duration_sec, ble_hrm_scan_result_t *results, int max_results) {
    if (results == nullptr || max_results <= 0) return 0;

    NimBLEScan *pScan = NimBLEDevice::getScan();
    if (pScan == nullptr) {
        Serial.println("[HRM] Failed to get scan instance");
        return 0;
    }

    pScan->setActiveScan(true);
    pScan->setInterval(100);
    pScan->setWindow(99);

    Serial.printf("[HRM] Scanning for %d seconds...\n", duration_sec);
    NimBLEScanResults scanResults = pScan->start(duration_sec, false);

    int count = 0;
    for (int i = 0; i < scanResults.getCount() && count < max_results; i++) {
        NimBLEAdvertisedDevice device = scanResults.getDevice(i);

        // Filter for Heart Rate Service UUID
        if (device.isAdvertisingService(HRM_SERVICE_UUID)) {
            ble_hrm_scan_result_t *r = &results[count];

            // Copy name
            std::string name = device.getName();
            strncpy(r->name, name.c_str(), sizeof(r->name) - 1);
            r->name[sizeof(r->name) - 1] = '\0';

            // Copy MAC
            strncpy(r->mac, device.getAddress().toString().c_str(), sizeof(r->mac) - 1);
            r->mac[sizeof(r->mac) - 1] = '\0';

            // Convert MAC to uppercase
            for (int j = 0; r->mac[j]; j++) {
                if (r->mac[j] >= 'a' && r->mac[j] <= 'f') {
                    r->mac[j] -= 32;
                }
            }

            r->rssi = device.getRSSI();
            count++;

            Serial.printf("[HRM] Found: %s [%s] RSSI=%d\n", r->name, r->mac, r->rssi);
        }
    }

    pScan->clearResults();
    Serial.printf("[HRM] Scan complete, found %d HRM device(s)\n", count);
    return count;
}

// ============================================================================
// C API — Connection
// ============================================================================

bool ble_hrm_connect_c(const char *mac_str) {
    if (mac_str == nullptr) return false;

    // Disconnect existing connection first
    if (s_connected) {
        ble_hrm_disconnect_c();
    }

    // Create client
    s_pClient = NimBLEDevice::createClient();
    if (s_pClient == nullptr) {
        Serial.println("[HRM] Failed to create client");
        return false;
    }

    s_pClient->setClientCallbacks(&s_clientCallbacks, false);
    s_pClient->setConnectionParams(12, 12, 0, 150);
    s_pClient->setConnectTimeout(10);

    Serial.printf("[HRM] Connecting to %s...\n", mac_str);

    NimBLEAddress addr(mac_str);
    if (!s_pClient->connect(addr)) {
        Serial.println("[HRM] Connection failed");
        NimBLEDevice::deleteClient(s_pClient);
        s_pClient = nullptr;
        return false;
    }

    Serial.println("[HRM] Connected, discovering services...");

    // Get HRM service
    NimBLERemoteService *pService = s_pClient->getService(HRM_SERVICE_UUID);
    if (pService == nullptr) {
        Serial.println("[HRM] Heart Rate Service not found");
        s_pClient->disconnect();
        NimBLEDevice::deleteClient(s_pClient);
        s_pClient = nullptr;
        return false;
    }

    // Get Heart Rate Measurement characteristic
    s_pHrmChar = pService->getCharacteristic(HRM_MEASUREMENT_UUID);
    if (s_pHrmChar == nullptr) {
        Serial.println("[HRM] HR Measurement characteristic not found");
        s_pClient->disconnect();
        NimBLEDevice::deleteClient(s_pClient);
        s_pClient = nullptr;
        return false;
    }

    // Create FreeRTOS queue BEFORE subscribing (notifications fire immediately)
    if (s_hrm_queue == nullptr) {
        s_hrm_queue = xQueueCreate(BLE_HRM_QUEUE_SIZE, sizeof(ble_hrm_data_t));
        if (s_hrm_queue == nullptr) {
            Serial.println("[HRM] Failed to create queue");
            s_pClient->disconnect();
            NimBLEDevice::deleteClient(s_pClient);
            s_pClient = nullptr;
            s_pHrmChar = nullptr;
            return false;
        }
    }

    // Subscribe to notifications
    if (!s_pHrmChar->subscribe(true, hrm_notify_cb)) {
        Serial.println("[HRM] Failed to subscribe to HR notifications");
        s_pClient->disconnect();
        NimBLEDevice::deleteClient(s_pClient);
        s_pClient = nullptr;
        s_pHrmChar = nullptr;
        return false;
    }

    Serial.println("[HRM] Subscribed to HR notifications");

    // Read body sensor location (optional, don't fail if missing)
    s_pLocChar = pService->getCharacteristic(BODY_SENSOR_LOC_UUID);
    if (s_pLocChar != nullptr && s_pLocChar->canRead()) {
        NimBLEAttValue val = s_pLocChar->readValue();
        if (val.length() >= 1) {
            uint8_t loc = val[0];
            if (loc < NUM_SENSOR_LOCATIONS) {
                strncpy(s_sensor_location, SENSOR_LOCATIONS[loc], sizeof(s_sensor_location) - 1);
            } else {
                strncpy(s_sensor_location, "unknown", sizeof(s_sensor_location) - 1);
            }
        }
    } else {
        strncpy(s_sensor_location, "unknown", sizeof(s_sensor_location) - 1);
    }
    s_sensor_location[sizeof(s_sensor_location) - 1] = '\0';

    s_connected = true;
    Serial.printf("[HRM] Ready! Sensor location: %s\n", s_sensor_location);
    return true;
}

void ble_hrm_disconnect_c(void) {
    if (s_pHrmChar != nullptr) {
        s_pHrmChar->unsubscribe();
        s_pHrmChar = nullptr;
    }
    s_pLocChar = nullptr;

    if (s_pClient != nullptr) {
        if (s_pClient->isConnected()) {
            s_pClient->disconnect();
        }
        NimBLEDevice::deleteClient(s_pClient);
        s_pClient = nullptr;
    }

    // Drain and delete queue
    if (s_hrm_queue != nullptr) {
        ble_hrm_data_t dummy;
        while (xQueueReceive(s_hrm_queue, &dummy, 0) == pdTRUE) {}
        vQueueDelete(s_hrm_queue);
        s_hrm_queue = nullptr;
    }

    s_connected = false;
    strncpy(s_sensor_location, "unknown", sizeof(s_sensor_location) - 1);
    s_sensor_location[sizeof(s_sensor_location) - 1] = '\0';

    Serial.println("[HRM] Disconnected");
}

bool ble_hrm_is_connected_c(void) {
    return s_connected && s_pClient != nullptr && s_pClient->isConnected();
}

// ============================================================================
// C API — Data
// ============================================================================

bool ble_hrm_read_c(ble_hrm_data_t *out) {
    if (out == nullptr || s_hrm_queue == nullptr) return false;
    return (xQueueReceive(s_hrm_queue, out, 0) == pdTRUE);
}

void ble_hrm_poll_c(void) {
    if (s_hrm_queue == nullptr || s_lua_state == nullptr) return;

    ble_hrm_data_t data;
    while (xQueueReceive(s_hrm_queue, &data, 0) == pdTRUE) {
        if (s_lua_data_ref != LUA_NOREF) {
            lua_rawgeti(s_lua_state, LUA_REGISTRYINDEX, s_lua_data_ref);

            // Push bpm
            lua_pushinteger(s_lua_state, data.bpm);

            // Push contact
            lua_pushboolean(s_lua_state, data.contact_detected);

            // Push RR intervals table
            lua_createtable(s_lua_state, data.rr_count, 0);
            for (int i = 0; i < data.rr_count; i++) {
                lua_pushnumber(s_lua_state, data.rr_intervals[i]);
                lua_rawseti(s_lua_state, -2, i + 1);
            }

            if (lua_pcall(s_lua_state, 3, 0, 0) != LUA_OK) {
                Serial.printf("[HRM] Lua callback error: %s\n",
                              lua_tostring(s_lua_state, -1));
                lua_pop(s_lua_state, 1);
            }
        }
    }
}

// ============================================================================
// C API — Info
// ============================================================================

const char* ble_hrm_get_sensor_location_c(void) {
    return s_sensor_location;
}

// ============================================================================
// Lua Wrappers
// ============================================================================

// hrm.scan(duration_sec) -> table of {name, mac, rssi}
static int l_scan(lua_State *L) {
    uint32_t duration = (uint32_t)luaL_optinteger(L, 1, 5);

    static const int MAX_SCAN_RESULTS = 16;
    ble_hrm_scan_result_t results[MAX_SCAN_RESULTS];

    int count = ble_hrm_scan_c(duration, results, MAX_SCAN_RESULTS);

    lua_createtable(L, count, 0);
    for (int i = 0; i < count; i++) {
        lua_createtable(L, 0, 3);

        lua_pushstring(L, results[i].name);
        lua_setfield(L, -2, "name");

        lua_pushstring(L, results[i].mac);
        lua_setfield(L, -2, "mac");

        lua_pushinteger(L, results[i].rssi);
        lua_setfield(L, -2, "rssi");

        lua_rawseti(L, -2, i + 1);
    }

    return 1;
}

// hrm.connect(mac) -> bool
static int l_connect(lua_State *L) {
    const char *mac_str = luaL_checkstring(L, 1);
    lua_pushboolean(L, ble_hrm_connect_c(mac_str));
    return 1;
}

// hrm.disconnect()
static int l_disconnect(lua_State *L) {
    ble_hrm_disconnect_c();
    return 0;
}

// hrm.is_connected() -> bool
static int l_is_connected(lua_State *L) {
    lua_pushboolean(L, ble_hrm_is_connected_c());
    return 1;
}

// hrm.read() -> {bpm, contact, rr={...}} or nil
static int l_read(lua_State *L) {
    ble_hrm_data_t data;
    if (!ble_hrm_read_c(&data)) {
        lua_pushnil(L);
        return 1;
    }

    lua_createtable(L, 0, 3);

    lua_pushinteger(L, data.bpm);
    lua_setfield(L, -2, "bpm");

    lua_pushboolean(L, data.contact_detected);
    lua_setfield(L, -2, "contact");

    // RR intervals
    lua_createtable(L, data.rr_count, 0);
    for (int i = 0; i < data.rr_count; i++) {
        lua_pushnumber(L, data.rr_intervals[i]);
        lua_rawseti(L, -2, i + 1);
    }
    lua_setfield(L, -2, "rr");

    return 1;
}

// hrm.on_data(function(bpm, contact, rr) end)
static int l_on_data(lua_State *L) {
    // Release previous ref
    if (s_lua_data_ref != LUA_NOREF) {
        luaL_unref(L, LUA_REGISTRYINDEX, s_lua_data_ref);
        s_lua_data_ref = LUA_NOREF;
    }

    if (lua_isfunction(L, 1)) {
        lua_pushvalue(L, 1);
        s_lua_data_ref = luaL_ref(L, LUA_REGISTRYINDEX);
    }
    return 0;
}

// hrm.poll()
static int l_poll(lua_State *L) {
    ble_hrm_poll_c();
    return 0;
}

// hrm.get_sensor_location() -> string
static int l_get_sensor_location(lua_State *L) {
    lua_pushstring(L, ble_hrm_get_sensor_location_c());
    return 1;
}

// ============================================================================
// Lua function table
// ============================================================================

static const luaL_Reg hrm_functions[] = {
    {"scan",                l_scan},
    {"connect",             l_connect},
    {"disconnect",          l_disconnect},
    {"is_connected",        l_is_connected},
    {"read",                l_read},
    {"on_data",             l_on_data},
    {"poll",                l_poll},
    {"get_sensor_location", l_get_sensor_location},
    {NULL, NULL}
};

// ============================================================================
// Module registration
// ============================================================================

int luaopen_ble_hrm(lua_State *L, const char *module_name) {
    s_lua_state = L;

    luaL_newlib(L, hrm_functions);
    lua_setglobal(L, module_name);

    Serial.printf("[HRM] Lua module registered as '%s'\n", module_name);
    return 0;
}
