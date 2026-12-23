#pragma once

// ValenceHub -- the Valence composition root on the P4: catalog, clock, rng,
// delegate, the Hub itself, and the one task that pumps it
// Constraints:
// - THE HUB IS SINGLE-TASK BY CONTRACT (T5). Every valence::Hub method is
//   called from the hub task and nowhere else; there is no mutex and none is
//   wanted. Transports marshal their own callbacks across (ValenceWsPort).
// - The Hub and the Catalog32 live in PSRAM via placement-new (T2): a ~22 KB
//   catalog plus the hub's session/retained storage in .bss would eat the
//   internal heap the network stack allocates from. TASK STACKS STAY
//   INTERNAL: PSRAM is unreachable while the flash cache is off.
// - CONSTRUCTION ORDER IS LOAD-BEARING: catalog, clock and rng must all exist
//   and be final before the Hub constructor runs -- it encodes the catalog and
//   draws boot_id from the rng right there.
// - NOTHING HERE OWNS MOTION. The delegate submits intents and reads
//   motionCensus(); the arbiter owns every gate, the window clamp and the
//   limit set (architecture.md section 2). hubBegin() therefore runs AFTER
//   motionBegin(): the boot publish of every motion STATE channel reads the
//   census, and a hub that came up first would seed them from a dead struct.
// See: Valence SPEC.md §6, §8, §9; ValenceCatalog.h

#include <cstdint>

#include "LinkMode.h"
#include "valence/hub/hub.hpp"

namespace valence {

// The hub task's stack, in bytes, and the ONE home for that number (C-1): the
// create site and main.cpp's high-water watch table both read it here, so the
// reported total can never drift from the allocated one.
//
// RAISED 8,192 -> 16,384 ON A MEASUREMENT, not on taste. Under the val-091.9
// workload (a Phosphor session live, one full probe run, a motion bench cycle)
// the deepest free was 1,840 B of 8,192 -- 22 % headroom [verified 2026-09-21
// -- uxTaskGetStackHighWaterMark, COM15]. The deep path is a client's catalog
// BLOB transfer, and it GREW when val-091.11 advertised the motion plane: that
// same path now chunks a bigger blob. T21 forbids sizing DOWN without a mark
// and this is the other direction: 16 KB is the motion task's size, internal,
// and it costs 8,192 B of internal heap.
inline constexpr uint32_t kHubTaskStackBytes = 16384;

// Brings up logging, the catalog, the hub and the hub task. Returns false if
// any of that failed; the caller reports and carries on (the bench emitters
// are independent of the hub). `route`: this boot's (LinkMode.h
// decideBoot()); config mode runs no WS listener and no discovery, and BLE
// GATT only there. `autoEntry`: a missed boot-time join may reboot into
// config mode.
bool hubBegin(linkmode::Boot route, bool autoEntry);

// What the previous boot asked of this one, read once and cleared. app_main,
// after nvs_flash_init() and before the radios start.
linkmode::Next hubTakeNext();
// The stored radios setting is off (StoredState.h), read straight from NVS
// before the hub exists; a missing or rejected blob reads as on. app_main,
// after nvs_flash_init().
bool hubStoredRadiosOff();

// The station holds an address (true) or lost it (false). main.cpp's WiFi
// event handler, on the event loop task; the hub task reads it (LinkMode.h).
void hubSetStationUp(bool up);

// The status pixel's network look (linkmode::NetLook), any task.
linkmode::NetLook hubNetLook();

// The composed hub, or nullptr before hubBegin() succeeds. For the boot report
// and the census line only -- never a door for another task to call into.
valence::Hub* hub();

// Census numbers for the 5 s liveness line, read from any task.
struct HubCensus {
    // LIVE and PARKED are counted apart on purpose. A parked session is
    // RFC-042 working as designed -- slot retained, transport gone, waiting for
    // a reattach -- and a total that folds the two together reads exactly like
    // a session leak. Distinguishing them is what makes val-091.15's class
    // visible from the console instead of inferable.
    uint32_t sessions = 0;   // LIVE: occupied and not STALE
    uint32_t parked = 0;     // RFC-042 STALE, holding no socket
    uint32_t ticks = 0;
    uint32_t wsFrames = 0;
    uint32_t wsDrops = 0;
    // Client sockets held by each esp_http_server instance. Against the budget
    // in sdkconfig.defaults (CONFIG_LWIP_MAX_SOCKETS) these are the two numbers
    // that say whether the table is about to refuse new connections.
    uint32_t wsSockets = 0;
    uint32_t uiSockets = 0;
    // Hub task stack high-water HEADROOM in bytes, 0 before the task exists.
    // T21: a mark only knows the paths that have run, so it is a floor on this
    // boot's workload, never a sizing number on its own.
    uint32_t stackFree = 0;
    // Stream samples that arrived after their time, since boot. Liveness and
    // /diag only: a client reads it once Valence RFC-109 gives it a role.
    uint32_t lateSamples = 0;
};
HubCensus hubCensus();

// The runtime flash writes still to land, for /diag: ValenceDevice.h's
// kPersistConfig and kPersistPresets, then these. Any task; the hub task
// refreshes it every tick.
inline constexpr uint8_t kSaveTrust = 0x04;   // the trust ledger or the pgest clear
inline constexpr uint8_t kSaveNets  = 0x08;   // the saved-network list
uint8_t hubSavesPending();
// Hub task only: this tick holds its flash writes, for an OTA transfer or
// because motion runs (motionFlashOk(), bd val-y3da).
bool hubFlashHeld();

// The PAIR control's look (ValenceDevice.h PairLook), any task; 0 before the
// hub is up.
uint8_t hubPairLook();

// Link RSSI for the 0x0006 hub-status snapshot, in dBm; 0 means "no reading".
// IT IS PUSHED IN, NOT PULLED, AND THAT IS THE WHOLE POINT: the radio is on
// the C6, so esp_wifi_sta_get_ap_info() is an esp_hosted RPC, MEASURED at
// 151,008 us on this board [verified 2026-09-20 -- boot log, first call timed
// with esp_timer]. On a 5 ms tick that is a thirty-tick stall every second,
// which is the instrument manufacturing the fault it is meant to observe
// (.claude/rules/memory-budget.md T27). The caller is main.cpp's
// 5 s liveness loop, a task with nothing to starve.
void hubSetLinkRssi(int8_t rssi);

// Any task, any time (esp_hosted's transport-failure event, main.cpp's radio
// watch): the C6 is dead or no longer answers. The hub task brakes motion to
// rest, then restarts without GOODBYEs (they would go out over the dead link).
// Never latches ESTOP.
void hubRadioLinkLost();

namespace selfcheck { struct LedgerBoot; }
// The trust ledger as hubBegin() loaded it, for the boot self-check
// (SelfCheck.h judgeTrustLedger). app_main only, after hubBegin(): written
// once there, on the same task, so it needs no lock. hubUp false until the
// load ran.
selfcheck::LedgerBoot hubLedgerBoot();

}  // namespace valence
