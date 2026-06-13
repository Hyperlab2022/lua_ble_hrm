#include "lua_ble_hrm.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <cstring>
#include <cctype>

extern "C" {
    #include "lua.h"
    #include "lualib.h"
    #include "lauxlib.h"
}

// ============================================================================
// Internal state
// ============================================================================

static bool              s_connected = false;
static uint8_t           s_connected_addr_type = BLE_HRM_ADDR_TYPE_AUTO;
static NimBLEClient    *s_pClient   = nullptr;
static NimBLERemoteCharacteristic *s_pHrmChar = nullptr;
static NimBLERemoteCharacteristic *s_pLocChar = nullptr;
static QueueHandle_t     s_hrm_queue = nullptr;
static lua_State        *s_lua_state = nullptr;
static int               s_lua_data_ref = LUA_NOREF;
static char              s_sensor_location[16] = "unknown";

// Async operation state
static int               s_lua_scan_cb_ref    = LUA_NOREF;
static int               s_lua_connect_cb_ref = LUA_NOREF;
static QueueHandle_t     s_async_queue        = nullptr;

#define ASYNC_QUEUE_SIZE  4
#define ASYNC_EVT_SCAN_DONE    1
#define ASYNC_EVT_CONNECT_DONE 2

static ble_hrm_scan_result_t s_async_scan_results[BLE_HRM_SCAN_RESULT_LIMIT];
static int                   s_async_scan_count   = 0;
static bool                  s_async_connect_ok   = false;

static ble_hrm_scan_result_t s_known_devices[BLE_HRM_SCAN_RESULT_LIMIT];
static uint8_t               s_known_addr_types[BLE_HRM_SCAN_RESULT_LIMIT];
static int                   s_known_device_count = 0;

struct hrm_async_conn_t {
    char mac[18];
    uint8_t addr_type;
};

static void push_lua_scan_result(lua_State *L, const ble_hrm_scan_result_t& result);

// HRM Service and Characteristic UUIDs
static const NimBLEUUID HRM_SERVICE_UUID((uint16_t)0x180D);
static const NimBLEUUID HRM_MEASUREMENT_UUID((uint16_t)0x2A37);
static const NimBLEUUID BODY_SENSOR_LOC_UUID((uint16_t)0x2A38);

// Body sensor location lookup
static const char* SENSOR_LOCATIONS[] = {
    "other", "chest", "wrist", "finger", "hand", "ear_lobe", "foot"
};
static const int NUM_SENSOR_LOCATIONS = sizeof(SENSOR_LOCATIONS) / sizeof(SENSOR_LOCATIONS[0]);

static void uppercase_mac(char *mac) {
    for (int i = 0; mac && mac[i]; i++) {
        mac[i] = (char)toupper((unsigned char)mac[i]);
    }
}

static uint8_t normalize_peer_addr_type(uint8_t type) {
    switch (type) {
        case BLE_ADDR_PUBLIC:
        case BLE_ADDR_PUBLIC_ID:
            return BLE_ADDR_PUBLIC;
        case BLE_ADDR_RANDOM:
        case BLE_ADDR_RANDOM_ID:
            return BLE_ADDR_RANDOM;
        default:
            return BLE_HRM_ADDR_TYPE_AUTO;
    }
}

static void remember_device_type(const char *mac, uint8_t type) {
    if (!mac || !mac[0]) return;

    for (int i = 0; i < s_known_device_count; i++) {
        if (strcmp(s_known_devices[i].mac, mac) == 0) {
            s_known_addr_types[i] = type;
            return;
        }
    }

    if (s_known_device_count >= BLE_HRM_SCAN_RESULT_LIMIT) return;
    strncpy(s_known_devices[s_known_device_count].mac, mac,
            sizeof(s_known_devices[s_known_device_count].mac) - 1);
    s_known_devices[s_known_device_count].mac[sizeof(s_known_devices[s_known_device_count].mac) - 1] = '\0';
    s_known_addr_types[s_known_device_count] = type;
    s_known_device_count++;
}

static uint8_t get_known_device_type(const char *mac) {
    if (!mac) return BLE_HRM_ADDR_TYPE_AUTO;
    char normalized[18];
    strncpy(normalized, mac, sizeof(normalized) - 1);
    normalized[sizeof(normalized) - 1] = '\0';
    uppercase_mac(normalized);

    for (int i = 0; i < s_known_device_count; i++) {
        if (strcmp(s_known_devices[i].mac, normalized) == 0) {
            return s_known_addr_types[i];
        }
    }
    return BLE_HRM_ADDR_TYPE_AUTO;
}

static void copy_scan_result(ble_hrm_scan_result_t *r, const NimBLEAdvertisedDevice *device) {
    std::string name = device->getName();
    strncpy(r->name, name.c_str(), sizeof(r->name) - 1);
    r->name[sizeof(r->name) - 1] = '\0';

    strncpy(r->mac, device->getAddress().toString().c_str(), sizeof(r->mac) - 1);
    r->mac[sizeof(r->mac) - 1] = '\0';
    uppercase_mac(r->mac);

    r->addr_type = normalize_peer_addr_type(device->getAddress().getType());
    remember_device_type(r->mac, r->addr_type);

    r->rssi = device->getRSSI();
    r->is_hrm = device->isAdvertisingService(HRM_SERVICE_UUID);
}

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
    void onDisconnect(NimBLEClient *pClient, int reason) override {
        Serial.printf("[HRM] Disconnected, reason=%d\n", reason);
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
    pScan->setMaxResults(0xFF);

    uint32_t duration_ms = duration_sec * 1000;
    Serial.printf("[HRM] Scanning for %d seconds...\n", duration_sec);
    NimBLEScanResults scanResults = pScan->getResults(duration_ms, false);

    int count = 0;
    int hrm_count = 0;

    for (int pass = 0; pass < 2 && count < max_results; pass++) {
        bool want_hrm = (pass == 0);
        for (int i = 0; i < scanResults.getCount() && count < max_results; i++) {
            const NimBLEAdvertisedDevice *device = scanResults.getDevice(i);
            if (!device) continue;
            if (device->isAdvertisingService(HRM_SERVICE_UUID) != want_hrm) continue;

            ble_hrm_scan_result_t *r = &results[count];
            copy_scan_result(r, device);
            if (r->is_hrm) hrm_count++;
            count++;

            Serial.printf("[HRM] Found: %s [%s] RSSI=%d type=%d hrm=%d\n",
                          r->name, r->mac, r->rssi, r->addr_type, r->is_hrm);
        }
    }

    pScan->clearResults();
    Serial.printf("[HRM] Scan complete, found %d HRM / %d BLE device(s)\n", hrm_count, count);
    return count;
}

// ============================================================================
// C API — Connection
// ============================================================================

static bool hrm_try_connect(NimBLEClient *pClient, const char *mac_str, uint8_t addr_type) {
    uint8_t normalized_arg = normalize_peer_addr_type(addr_type);
    uint8_t cached_type = (normalized_arg == BLE_HRM_ADDR_TYPE_AUTO)
                        ? get_known_device_type(mac_str)
                        : normalized_arg;

    if (cached_type != BLE_HRM_ADDR_TYPE_AUTO) {
        NimBLEAddress addr(std::string(mac_str), cached_type);
        Serial.printf("[HRM] connect: address type %d\n", cached_type);
        if (pClient->connect(addr)) {
            s_connected_addr_type = cached_type;
            return true;
        }

        if (normalized_arg != BLE_HRM_ADDR_TYPE_AUTO) {
            return false;
        }
    }

    Serial.println("[HRM] connect: trying address type PUBLIC");
    NimBLEAddress pub(std::string(mac_str), BLE_ADDR_PUBLIC);
    if (pClient->connect(pub)) {
        s_connected_addr_type = BLE_ADDR_PUBLIC;
        return true;
    }

    Serial.println("[HRM] connect: trying address type RANDOM");
    NimBLEAddress rnd(std::string(mac_str), BLE_ADDR_RANDOM);
    if (pClient->connect(rnd)) {
        s_connected_addr_type = BLE_ADDR_RANDOM;
        return true;
    }

    return false;
}

bool ble_hrm_connect_c(const char *mac_str, uint8_t addr_type) {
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
    s_pClient->setConnectTimeout(10 * 1000);

    Serial.printf("[HRM] Connecting to %s...\n", mac_str);

    if (!hrm_try_connect(s_pClient, mac_str, addr_type)) {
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

uint8_t ble_hrm_get_addr_type_c(void) {
    return s_connected_addr_type;
}

// ============================================================================
// C API — Async Scan & Connect
// ============================================================================

static void scan_async_task(void *param) {
    uint32_t duration = (uint32_t)(uintptr_t)param;
    s_async_scan_count = ble_hrm_scan_c(duration, s_async_scan_results, BLE_HRM_SCAN_RESULT_LIMIT);

    uint8_t evt = ASYNC_EVT_SCAN_DONE;
    xQueueSend(s_async_queue, &evt, portMAX_DELAY);
    vTaskDelete(NULL);
}

bool ble_hrm_scan_async_c(uint32_t duration_sec) {
    if (s_async_queue == nullptr) {
        s_async_queue = xQueueCreate(ASYNC_QUEUE_SIZE, sizeof(uint8_t));
        if (s_async_queue == nullptr) return false;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        scan_async_task, "hrm_scan", 4096,
        (void*)(uintptr_t)duration_sec, 5, NULL, 0);
    return (ok == pdPASS);
}

static void connect_async_task(void *param) {
    hrm_async_conn_t *args = (hrm_async_conn_t*)param;
    s_async_connect_ok = ble_hrm_connect_c(args->mac, args->addr_type);

    uint8_t evt = ASYNC_EVT_CONNECT_DONE;
    xQueueSend(s_async_queue, &evt, portMAX_DELAY);
    free(args);
    vTaskDelete(NULL);
}

bool ble_hrm_connect_async_c(const char *mac_str, uint8_t addr_type) {
    if (mac_str == nullptr) return false;

    if (s_async_queue == nullptr) {
        s_async_queue = xQueueCreate(ASYNC_QUEUE_SIZE, sizeof(uint8_t));
        if (s_async_queue == nullptr) return false;
    }

    hrm_async_conn_t *args = (hrm_async_conn_t*)calloc(1, sizeof(hrm_async_conn_t));
    if (args == nullptr) return false;
    strncpy(args->mac, mac_str, sizeof(args->mac) - 1);
    args->mac[sizeof(args->mac) - 1] = '\0';
    args->addr_type = addr_type;

    BaseType_t ok = xTaskCreatePinnedToCore(
        connect_async_task, "hrm_conn", 4096,
        args, 5, NULL, 0);
    if (ok != pdPASS) {
        free(args);
        return false;
    }
    return true;
}

// ============================================================================
// C API — Data
// ============================================================================

bool ble_hrm_read_c(ble_hrm_data_t *out) {
    if (out == nullptr || s_hrm_queue == nullptr) return false;
    return (xQueueReceive(s_hrm_queue, out, 0) == pdTRUE);
}

void ble_hrm_poll_c(void) {
    if (s_lua_state == nullptr) return;

    // --- Drain HRM data queue (on_data callbacks) ---
    if (s_hrm_queue != nullptr) {
        ble_hrm_data_t data;
        while (xQueueReceive(s_hrm_queue, &data, 0) == pdTRUE) {
            if (s_lua_data_ref != LUA_NOREF) {
                lua_rawgeti(s_lua_state, LUA_REGISTRYINDEX, s_lua_data_ref);

                lua_pushinteger(s_lua_state, data.bpm);
                lua_pushboolean(s_lua_state, data.contact_detected);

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

    // --- Drain async operation results ---
    if (s_async_queue != nullptr) {
        uint8_t evt;
        while (xQueueReceive(s_async_queue, &evt, 0) == pdTRUE) {
            if (evt == ASYNC_EVT_SCAN_DONE && s_lua_scan_cb_ref != LUA_NOREF) {
                lua_rawgeti(s_lua_state, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);

                // Lua API exposes only HRM devices; non-HRM scan results are
                // kept internal for debug logs/address-type cache.
                lua_createtable(s_lua_state, s_async_scan_count, 0);
                int lua_index = 1;
                for (int i = 0; i < s_async_scan_count; i++) {
                    if (!s_async_scan_results[i].is_hrm) continue;
                    push_lua_scan_result(s_lua_state, s_async_scan_results[i]);
                    lua_rawseti(s_lua_state, -2, lua_index++);
                }

                if (lua_pcall(s_lua_state, 1, 0, 0) != LUA_OK) {
                    Serial.printf("[HRM] scan_async callback error: %s\n",
                                  lua_tostring(s_lua_state, -1));
                    lua_pop(s_lua_state, 1);
                }

                // One-shot: release callback ref
                luaL_unref(s_lua_state, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);
                s_lua_scan_cb_ref = LUA_NOREF;

            } else if (evt == ASYNC_EVT_CONNECT_DONE && s_lua_connect_cb_ref != LUA_NOREF) {
                lua_rawgeti(s_lua_state, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
                lua_pushboolean(s_lua_state, s_async_connect_ok);

                if (lua_pcall(s_lua_state, 1, 0, 0) != LUA_OK) {
                    Serial.printf("[HRM] connect_async callback error: %s\n",
                                  lua_tostring(s_lua_state, -1));
                    lua_pop(s_lua_state, 1);
                }

                // One-shot: release callback ref
                luaL_unref(s_lua_state, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
                s_lua_connect_cb_ref = LUA_NOREF;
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

static void push_lua_scan_result(lua_State *L, const ble_hrm_scan_result_t& result) {
    lua_createtable(L, 0, 5);

    lua_pushstring(L, result.name);
    lua_setfield(L, -2, "name");

    lua_pushstring(L, result.mac);
    lua_setfield(L, -2, "mac");

    lua_pushinteger(L, result.rssi);
    lua_setfield(L, -2, "rssi");

    lua_pushinteger(L, result.addr_type);
    lua_setfield(L, -2, "addr_type");

    lua_pushboolean(L, result.is_hrm);
    lua_setfield(L, -2, "is_hrm");
}

// hrm.scan(duration_sec [, callback]) -> table (blocking) | bool (async)
static int l_scan(lua_State *L) {
    uint32_t duration = (uint32_t)luaL_optinteger(L, 1, 5);

    // Async mode: callback provided
    if (lua_isfunction(L, 2)) {
        if (s_lua_scan_cb_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);
        }
        lua_pushvalue(L, 2);
        s_lua_scan_cb_ref = luaL_ref(L, LUA_REGISTRYINDEX);

        bool ok = ble_hrm_scan_async_c(duration);
        if (!ok) {
            luaL_unref(L, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);
            s_lua_scan_cb_ref = LUA_NOREF;
        }
        lua_pushboolean(L, ok);
        return 1;
    }

    // Blocking mode: no callback
    static const int MAX_SCAN_RESULTS = BLE_HRM_SCAN_RESULT_LIMIT;
    ble_hrm_scan_result_t results[MAX_SCAN_RESULTS];

    int count = ble_hrm_scan_c(duration, results, MAX_SCAN_RESULTS);

    lua_createtable(L, count, 0);
    int lua_index = 1;
    for (int i = 0; i < count; i++) {
        if (!results[i].is_hrm) continue;
        push_lua_scan_result(L, results[i]);
        lua_rawseti(L, -2, lua_index++);
    }

    return 1;
}

// hrm.connect(mac [, addr_type] [, callback]) -> bool
static int l_connect(lua_State *L) {
    const char *mac_str = luaL_checkstring(L, 1);
    uint8_t addr_type = BLE_HRM_ADDR_TYPE_AUTO;
    int cb_index = 0;

    if (lua_isnumber(L, 2)) {
        addr_type = (uint8_t)lua_tointeger(L, 2);
        if (lua_isfunction(L, 3)) cb_index = 3;
    } else if (lua_isfunction(L, 2)) {
        cb_index = 2;
    }

    // Async mode: callback provided
    if (cb_index != 0) {
        if (s_lua_connect_cb_ref != LUA_NOREF) {
            luaL_unref(L, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
        }
        lua_pushvalue(L, cb_index);
        s_lua_connect_cb_ref = luaL_ref(L, LUA_REGISTRYINDEX);

        bool ok = ble_hrm_connect_async_c(mac_str, addr_type);
        if (!ok) {
            luaL_unref(L, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
            s_lua_connect_cb_ref = LUA_NOREF;
        }
        lua_pushboolean(L, ok);
        return 1;
    }

    // Blocking mode: no callback
    lua_pushboolean(L, ble_hrm_connect_c(mac_str, addr_type));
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

// hrm.scan_async(duration, callback)
static int l_scan_async(lua_State *L) {
    uint32_t duration = (uint32_t)luaL_optinteger(L, 1, 5);
    luaL_checktype(L, 2, LUA_TFUNCTION);

    // Release previous ref if any
    if (s_lua_scan_cb_ref != LUA_NOREF) {
        luaL_unref(L, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);
    }
    lua_pushvalue(L, 2);
    s_lua_scan_cb_ref = luaL_ref(L, LUA_REGISTRYINDEX);

    bool ok = ble_hrm_scan_async_c(duration);
    if (!ok) {
        luaL_unref(L, LUA_REGISTRYINDEX, s_lua_scan_cb_ref);
        s_lua_scan_cb_ref = LUA_NOREF;
    }
    lua_pushboolean(L, ok);
    return 1;
}

// hrm.connect_async(mac [, addr_type], callback)
static int l_connect_async(lua_State *L) {
    const char *mac_str = luaL_checkstring(L, 1);
    uint8_t addr_type = BLE_HRM_ADDR_TYPE_AUTO;
    int cb_index = 2;
    if (lua_isnumber(L, 2)) {
        addr_type = (uint8_t)lua_tointeger(L, 2);
        cb_index = 3;
    }
    luaL_checktype(L, cb_index, LUA_TFUNCTION);

    // Release previous ref if any
    if (s_lua_connect_cb_ref != LUA_NOREF) {
        luaL_unref(L, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
    }
    lua_pushvalue(L, cb_index);
    s_lua_connect_cb_ref = luaL_ref(L, LUA_REGISTRYINDEX);

    bool ok = ble_hrm_connect_async_c(mac_str, addr_type);
    if (!ok) {
        luaL_unref(L, LUA_REGISTRYINDEX, s_lua_connect_cb_ref);
        s_lua_connect_cb_ref = LUA_NOREF;
    }
    lua_pushboolean(L, ok);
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

// hrm.get_addr_type() -> integer
static int l_get_addr_type(lua_State *L) {
    lua_pushinteger(L, ble_hrm_get_addr_type_c());
    return 1;
}

// ============================================================================
// Lua function table
// ============================================================================

static const luaL_Reg hrm_functions[] = {
    {"scan",                l_scan},
    {"scan_async",          l_scan_async},
    {"connect",             l_connect},
    {"connect_async",       l_connect_async},
    {"disconnect",          l_disconnect},
    {"is_connected",        l_is_connected},
    {"read",                l_read},
    {"on_data",             l_on_data},
    {"poll",                l_poll},
    {"get_sensor_location", l_get_sensor_location},
    {"get_addr_type",       l_get_addr_type},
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
