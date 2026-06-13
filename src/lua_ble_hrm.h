#ifndef LUA_BLE_HRM_H
#define LUA_BLE_HRM_H

#include <Arduino.h>

// Forward declaration for Lua
struct lua_State;

// Max RR intervals per measurement (BLE spec allows variable, 8 is generous)
#define BLE_HRM_MAX_RR 8

// Queue depth for HRM measurements
#define BLE_HRM_QUEUE_SIZE 16

// Sentinel address type meaning "unknown": connect tries cached scan type when
// available, then public, then random.
#define BLE_HRM_ADDR_TYPE_AUTO 0xFF

// Max devices returned to Lua from a scan.
#define BLE_HRM_SCAN_RESULT_LIMIT 64

// ============================================================================
// Data Types
// ============================================================================

typedef struct {
    uint16_t bpm;
    bool     contact_supported;
    bool     contact_detected;
    uint16_t energy_expended;
    bool     has_energy;
    uint8_t  rr_count;
    float    rr_intervals[BLE_HRM_MAX_RR];  // seconds
} ble_hrm_data_t;

typedef struct {
    char name[32];
    char mac[18];   // "AA:BB:CC:DD:EE:FF\0"
    int  rssi;
    uint8_t addr_type;  // BLE peer address type from scan (0=public, 1=random)
    bool is_hrm;    // true when the advertisement includes HRM service 0x180D
} ble_hrm_scan_result_t;

// ============================================================================
// C API — Scan
// ============================================================================
int  ble_hrm_scan_c(uint32_t duration_sec, ble_hrm_scan_result_t *results, int max_results);

// ============================================================================
// C API — Connection
// ============================================================================
bool ble_hrm_connect_c(const char *mac_str, uint8_t addr_type = BLE_HRM_ADDR_TYPE_AUTO);
void ble_hrm_disconnect_c(void);
bool ble_hrm_is_connected_c(void);
uint8_t ble_hrm_get_addr_type_c(void);

// ============================================================================
// C API — Async Scan & Connect
// ============================================================================
bool ble_hrm_scan_async_c(uint32_t duration_sec);
bool ble_hrm_connect_async_c(const char *mac_str, uint8_t addr_type = BLE_HRM_ADDR_TYPE_AUTO);

// ============================================================================
// C API — Data
// ============================================================================
bool ble_hrm_read_c(ble_hrm_data_t *out);   // non-blocking dequeue
void ble_hrm_poll_c(void);                   // drain queue, fire Lua callbacks (+ async results)

// ============================================================================
// C API — Info
// ============================================================================
const char* ble_hrm_get_sensor_location_c(void);

// ============================================================================
// Lua Module Registration
// ============================================================================
int luaopen_ble_hrm(lua_State *L, const char *module_name);

#endif // LUA_BLE_HRM_H
