// ValenceHub -- composition root for the Valence hub on the P4
// Constraints:
// - See ValenceHub.h for the single-task, PSRAM and construction-order rules.
// - Every static_assert below pins ValenceCatalog.h's hand-mirrored defaults
//   to valence_config.h and kinetic2::Config. The catalog is library-only and
//   includes neither; this TU sees all three, so it is where the mirror is
//   nailed.
// - The delegate and every retained STATE publisher are ValenceDevice, which
//   is hardware-free so the host twin (sim/neutrino) runs it verbatim. What
//   stays here is what only the P4 has: NVS, PSRAM, esp_netif, the task.
// - PERSISTED STATE IS FIVE NVS BLOBS in namespace "valence", one per concern
//   ("nets", the saved-network list, is ValenceProvisioning.cpp's, written
//   by NetworkDesk on the hub task when the list changes); the other four:
//   "cfg" (StoredState.h: 0x1000, 0x1030 and 0x1120-0x1122 with cfg_gen,
//   stored::kConfigBlobBytes),
//   "presets" (PatternPresetStore: the 24 slots with their generation,
//   2,119 B), "trust" (the §12.3 trust ledger, tokens included, at most
//   trust_ledger_max_bytes) and "pgest" (the power-cycle gesture counter,
//   1 B); TrustStore.h owns the last two. The device owns what the bytes
//   mean; this file owns only the byte IO. "cfg" and "presets" load BEFORE
//   the first retained push, so a subscriber's first snapshot is the stored
//   truth and never a default a later load overwrites; "trust" loads before
//   the WS port starts, so no HELLO is ever judged against an empty ledger.
//   Adoption never becomes an intent, an ECHO or a cfg_gen bump.
// - NVS WRITES RUN ON THE HUB TASK (T5: never in a transport callback), each
//   DEBOUNCED by ValenceDevice's kCfgPersistDebounceMs of quiet, and are HELD
//   while an OTA transfer is in flight (otaInFlight()) or motion runs
//   (motionFlashOk(), bd val-y3da: a write stops a moving carriage), then
//   flushed at the first rest; the one exception is a planned reboot, which
//   writes everything pending, the image buy included, at once (rebootNow()).
//   A held write is RAM only: a power loss before rest loses it. Wear
//   arithmetic, 4 KB page = 126 entries of 32 B: "cfg" costs ~5 entries a write (blob index,
//   data header, 3 data), so ~25 writes fill a page and cost one sector erase;
//   at the 2 s floor that is one erase per ~50 s, and the 100,000-cycle floor
//   is ~58 days of tuning without pause on ONE page, before NVS wear-levels
//   across its five. "presets" costs ~69 entries, ~1.8 writes a page, but a save
//   is a deliberate operator act, not a stream. A slider drag is one write.
//   "trust" is written only when its bytes change (grants, approvals,
//   revocations, a roster label), at most once per 2 s; "pgest" once at boot
//   (app_main, before the hub task exists) and once when uptime passes
//   pairing_gesture_max_uptime_ms (hub task).
// See: Valence SPEC.md §4.2, §6.3, §9.1, §9.3, §12.3; ValenceDevice.h,
// TrustStore.h

#include "ValenceHub.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <span>
#include <optional>

#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <new>
#include <nvs.h>

#include "LinkMode.h"
#include "ValenceBle.h"
#include "ValenceCatalog.h"
#include "ValenceDevice.h"
#include "ValenceDiscovery.h"
#include "ValenceEstopDatagram.h"
#include "geiger/geiger.h"
#include "TrustStore.h"
#include "ValencePlatform.h"
#include "ValenceProvisioning.h"
#include "ValenceSerialPort.h"
#include "ValenceUiToken.h"
#include "ValenceWsPort.h"
#include "system/ValenceHttp.h"
#include "system/ValenceTcpTally.h"
#include "system/SelfCheck.h"
#include "system/ValenceOta.h"
#include "valence_config.h"
#include "kinetic2/types.hpp"

namespace valence {

// ---- anti-drift guards: catalog mirror vs valence_config.h -------------------
static_assert(factory::window_min  == 0.0f,                        "catalog window_min drifted");
static_assert(factory::window_max  == DEFAULT_MAX_RAIL_MM,         "catalog window_max drifted");
static_assert(factory::jog_speed   == DEFAULT_JOG_MAX_SPEED_MM_S,  "catalog jog_speed drifted");
static_assert(factory::jog_accel   == DEFAULT_JOG_ACCEL_MM_S2,     "catalog jog_accel drifted");
static_assert(factory::input_speed == DEFAULT_MAX_SPEED_MM_S,      "catalog input_speed drifted");
static_assert(factory::input_accel == DEFAULT_ACCEL_MM_S2,         "catalog input_accel drifted");
static_assert(factory::input_jerk  == DEFAULT_INPUT_MAX_JERK_MM_S3,"catalog input_jerk drifted");
static_assert(factory::max_rail    == DEFAULT_MAX_RAIL_MM,         "catalog max_rail drifted");
static_assert(factory::home_speed  == DEFAULT_HOME_SPEED_MM_S,     "catalog home_speed drifted");
static_assert(ceiling::rail_min    == MIN_RAIL_MM,                 "catalog rail floor drifted");
static_assert(ceiling::rail_mm     == MAX_RAIL_MM,                 "catalog rail ceiling drifted");
static_assert(ceiling::home_speed_min == MIN_HOME_SPEED_MM_S,      "catalog home_speed floor drifted");
static_assert(ceiling::speed_max   == MAX_SPEED_MM_S,              "catalog speed ceiling drifted");
static_assert(ceiling::accel_max   == MAX_ACCEL_MM_S2,             "catalog accel ceiling drifted");
static_assert(ceiling::jerk_max    == MAX_JERK_MM_S3,              "catalog jerk ceiling drifted");
static_assert(ceiling::osc_max_hz  == OSC_MAX_HZ,                  "catalog osc_max_hz drifted");
static_assert(ceiling::osc_amp_mm  == OSC_MAX_AMPLITUDE_MM,        "catalog osc amplitude ceiling drifted");
static_assert(factory::smoothness   == kinetic2::Config{}.smoothness,   "catalog smoothness drifted");
static_assert(factory::handle_floor == kinetic2::Config{}.handle_floor, "catalog handle_floor drifted");
static_assert(factory::trim_max     == kinetic2::Config{}.trim_max,     "catalog trim_max drifted");
static_assert(factory::react_ms * 1000.0f == float(kinetic2::Config{}.react_us), "catalog react_ms drifted");

namespace {

constexpr const char* kTag = "hub";

// The Valence socket. 82 on every machine in this ecosystem; /uitoken rides
// plain HTTP on 80 regardless (see ValenceUiToken.h).
constexpr uint16_t kWsPort = 82;

// ---- NVS persistence -----------------------------------------------------------
// Byte IO only. What a blob holds, its version and its validation belong to
// the device (StoredState.h, PatternPresetStore); this side never parses one.

constexpr const char* kNvsNamespace  = "valence";
constexpr const char* kNvsCfgKey     = "cfg";
constexpr const char* kNvsPresetsKey = "presets";

// The larger blob sizes the one scratch both share; they are never live at
// the same time (boot loads, then hub-task writes, one after the other).
constexpr size_t kBlobScratchBytes = PatternPresetStore::kBlobBytes;
static_assert(stored::kConfigBlobBytes <= kBlobScratchBytes, "cfg blob outgrew the scratch");

// Absent covers a namespace or key never written; Failed is every other
// error, including a blob larger than the scratch, and is logged HERE because
// the IDF error dies with this frame. A wrong-size blob that fits comes back
// as-is: rejecting it is the decoder's job, and it does.
KeyLoad loadKey(const char* key, std::span<std::byte> scratch) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return {};
    size_t len = scratch.size();
    if (err == ESP_OK) {
        err = nvs_get_blob(h, key, scratch.data(), &len);
        nvs_close(h);
    }
    if (err == ESP_ERR_NVS_NOT_FOUND) return {};
    if (err == ESP_OK) return {KeyLoadStatus::Loaded, scratch.first(len)};
    GLOGW(kTag, "stored %s unreadable: %s (read buffer %u B)", key, esp_err_to_name(err),
          unsigned(scratch.size()));
    return {KeyLoadStatus::Failed, {}};
}

// The stored bytes, or an empty span for absent, unreadable or too large.
std::span<const std::byte> loadBlob(const char* key, std::span<std::byte> scratch) {
    return loadKey(key, scratch).bytes;
}

// Hub task only (T5), except TrustStore::boot()'s counter write on app_main
// before the hub task exists. nvs_commit() blocks on the flash write; the
// debounce is what keeps that off the tick more than once per interval.
// `blob` may sit in PSRAM: esp_flash_write bounces a non-DRAM source through
// a 32 B stack buffer (esp_flash_api.c, direct_write), so the cache-off
// window never reads it.
bool saveBlob(const char* key, std::span<const std::byte> blob) {
    if (blob.empty()) {
        GLOGW(kTag, "persist %s: encode failed, nothing written", key);
        return false;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        GLOGW(kTag, "persist %s: could not open settings storage", key);
        return false;
    }
    // The write is TIMED because it is a flash write on the hub task: this
    // number is what says whether the debounce is enough, and an unmeasured
    // blocking call on a 5 ms tick is exactly the assumption that has cost
    // this project family a session before (memory-budget.md T27).
    const int64_t t0 = esp_timer_get_time();
    esp_err_t err = nvs_set_blob(h, key, blob.data(), blob.size());
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    const uint32_t us = uint32_t(esp_timer_get_time() - t0);
    if (err != ESP_OK) GLOGW(kTag, "persist %s failed: %s", key, esp_err_to_name(err));
    else GLOGI(kTag, "persisted %s, %u B, %lu us", key, unsigned(blob.size()),
               static_cast<unsigned long>(us));
    return err == ESP_OK;
}

// TrustStore's storage seam over the same namespace. Stateless.
class NvsKeyStore final : public IKeyStore {
public:
    KeyLoad load(const char* key, std::span<std::byte> scratch) override { return loadKey(key, scratch); }
    bool save(const char* key, std::span<const std::byte> bytes) override { return saveBlob(key, bytes); }
};

NvsKeyStore g_nvs;

// ---- the PSRAM-resident box --------------------------------------------------
// MEMBER ORDER IS CONSTRUCTION ORDER AND IT IS LOAD-BEARING: the catalog, the
// clock, the rng and the device (the delegate) must all be final before the
// Hub is built,
// because the Hub constructor encodes the catalog and draws boot_id from the
// rng right there. The Hub sits in a std::optional so the catalog can be
// FILLED between the two -- an init-list construction could not.
// The WS port rides along in PSRAM for its RX rings (5 slots x 32 x 512 B =
// 82 KB): the producer is the httpd TASK, never an ISR, so external memory is
// legal here. Do not move ISR-reachable state here by analogy.
struct HubBox {
    valence::Catalog32 catalog{};
    // Persist scratch. PSRAM is legal for it: see saveBlob().
    std::array<std::byte, kBlobScratchBytes> blobScratch{};
    EspClock clock{};
    EspRandom rng{};
    ValenceDevice device{};
    std::optional<valence::Hub> hub{};
    ValenceWsPort port{};
    // The serial binding's rings and scratch, ~8 KB; hub task only, nothing
    // ISR-reachable (the driver's rings are its own, internal).
    ValenceSerialPort serial{};
    // SPEC 13.4 BLE GATT: the port over ble::pipe(), and this boot's route
    // (LinkMode.h). Hub task only; the pipe's cross-task half is its own.
    ValenceLinkPort blePort{};
    linkmode::Policy mode{};
    // The saved-network list (RFC-116); hub task only once the task runs.
    std::optional<NetworkDesk> nets{};
    // Built after the hub it reads; hub task only.
    std::optional<Provisioning> desk{};
    // SPEC 13.8: one UDP socket and the reply template. Hub task only.
    ValenceDiscoveryPort discovery{};
    ValenceUiTokenMinter minter{};
    // Two ledger-sized buffers (encode scratch and the last stored bytes);
    // hub task only after boot.
    TrustStore trust{};
};

HubBox* g_box = nullptr;
BleFramePipe* g_blePipe = nullptr;
// The event loop task writes it, the hub task reads it.
std::atomic<bool> g_stationUp{false};
// hubRadioLinkLost(): set from esp_hosted's event task or app_main, read by the hub task.
std::atomic<bool> g_radioLost{false};
std::atomic<uint8_t> g_netLook{uint8_t(linkmode::NetLook::joining)};
// hubBegin()'s word, then hub task only: the WS listener runs.
bool g_wsUp = false;
// Config mode's commit reboot after a join's ECHO (SPEC 13.4.1, 13.9): due at
// this hub-ms, 0 = none. The delay lets the ECHO leave first.
constexpr uint32_t kCommitRebootMs = 1500;
uint32_t g_configRebootAtMs = 0;
TaskHandle_t g_hubTask = nullptr;
uint32_t g_ticks = 0;
uint32_t g_lastEndpointMs = 0;
uint32_t g_endpointIpv4 = 0;   // esp_netif's network order; 0 = no address
esp_netif_t* g_staNetif = nullptr;   // hub task; created before the hub, never destroyed
// kPersist* bits tick() reported due that no write has landed for yet. Hub
// task only.
uint8_t g_persistDue = 0;
// This tick holds its flash writes (hubFlashHeld()). Hub task only.
bool g_flashHeld = false;
// hubSavesPending()'s copy, refreshed by the hub task every tick.
std::atomic<uint8_t> g_savesPending{0};
// Written once by hubBegin(), read by the self-check: app_main, one task.
selfcheck::LedgerBoot g_ledgerBoot{};

// Hub task only. cfg_gen is read HERE, at write time, by which point
// Hub::update() has already applied this tick's bump (SPEC 4.2).
void persistDue() {
    std::span<std::byte> scratch(g_box->blobScratch);
    if (g_persistDue & kPersistConfig)
        saveBlob(kNvsCfgKey, scratch.first(g_box->device.encodeConfigBlob(scratch, g_box->hub->cfgGen())));
    if (g_persistDue & kPersistPresets)
        saveBlob(kNvsPresetsKey, scratch.first(g_box->device.encodePresetsBlob(scratch)));
    g_persistDue = 0;
}

// Refreshes hubSavesPending() and logs a hold as it begins and ends. Hub task.
uint32_t g_holdSinceMs = 0;   // 0 = no hold logged
void noteSavesPending(uint32_t nowMs) {
    uint8_t s = uint8_t(g_persistDue | g_box->device.pendingPersist());
    if (g_box->trust.pending(nowMs)) s |= kSaveTrust;
    if (g_box->nets->persistPending()) s |= kSaveNets;
    g_savesPending.store(s, std::memory_order_relaxed);
    const bool holding = (g_flashHeld && s != 0) || otaBuyHeld();
    if (holding && g_holdSinceMs == 0) {
        g_holdSinceMs = std::max<uint32_t>(nowMs, 1);
        GLOGI(kTag, "flash writes held: saved in RAM, written at rest");
    } else if (!holding && g_holdSinceMs != 0) {
        GLOGI(kTag, "flash writes resumed after %lu ms",
              static_cast<unsigned long>(nowMs - g_holdSinceMs));
        g_holdSinceMs = 0;
    }
}

// WELCOME keys 46/47 (RFC-046): the hub's own reachable endpoint. 0/0 omits
// both from the wire, so a client that connected before DHCP finished simply
// gets no hint; every later WELCOME-shaped message picks up the real value.
// Polled on the hub task because setEndpoint() is a Hub call and the hub is
// single-task.
// SPEC 13.4.1: with no WS listener (config mode) both stay 0 even when the
// station holds an address.
// The lookup runs on lwIP's task, which blocks for good once a dead C6 fills
// esp_hosted's send queue: it runs until it finds the station,
// then never again. The address read is a plain memory read.
void refreshEndpoint() {
    if (!g_wsUp) return;
    if (g_staNetif == nullptr) g_staNetif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (g_staNetif == nullptr) return;
    esp_netif_ip_info_t ip{};
    if (esp_netif_get_ip_info(g_staNetif, &ip) != ESP_OK) return;
    if (ip.ip.addr == g_endpointIpv4) return;
    g_endpointIpv4 = ip.ip.addr;
    // esp_netif stores the address in network byte order; WELCOME key 47 is a
    // plain u32 host value, so swap once here rather than at every reader.
    g_box->hub->setEndpoint(kWsPort, __builtin_bswap32(ip.ip.addr));
}

// RFC-048: a durable cross-boot identity for WELCOME identity key 5. 0 means
// "never set" and the key is omitted, which a conforming client tolerates but
// cannot use to recognize this machine again -- so it is minted once from the
// hardware RNG and kept in NVS.
uint64_t loadOrMintInstanceId() {
    nvs_handle_t h;
    if (nvs_open("valence", NVS_READWRITE, &h) != ESP_OK) return 0;
    uint64_t id = 0;
    if (nvs_get_u64(h, "hub_iid", &id) != ESP_OK || id == 0) {
        do {
            id = (uint64_t(esp_random()) << 32) | esp_random();
        } while (id == 0);
        nvs_set_u64(h, "hub_iid", id);
        nvs_commit(h);
        GLOGI(kTag, "created hub_instance_id %08lx%08lx",
              static_cast<unsigned long>(id >> 32), static_cast<unsigned long>(id & 0xFFFFFFFFu));
    }
    nvs_close(h);
    return id;
}

// The one-shot word to the next boot (LinkMode.h Next), NVS "valence"/"next",
// one byte. Absent reads as none.
constexpr const char* kNvsNextKey = "next";

void saveNext(linkmode::Next next) {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        GLOGW(kTag, "next-boot flag not written: storage open failed");
        return;
    }
    esp_err_t err = nvs_set_u8(h, kNvsNextKey, uint8_t(next));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) GLOGW(kTag, "next-boot flag not written: %s", esp_err_to_name(err));
}

// A planned reboot: a HOME hold (val-091.26) once the device has braked and
// latched ESTOP (its power cut), the config-mode gesture, or the hub's own
// policy (SPEC 13.4.1). Every pending blob written now, `next` for the next
// boot, the GOODBYEs, the restart. Hub task, and its LAST act: the flush
// blocks on NVS and the delay lets the GOODBYEs and the log line leave over
// the C6, which is acceptable here and nowhere else because nothing on this
// task runs after it. Held writes of an OTA in flight are written too: the
// transfer dies with the boot anyway. `radioUp` false (the C6 link is dead)
// skips the WebSocket and BLE GOODBYEs: a send there can block on the link.
[[noreturn]] void rebootNow(uint32_t nowMs, const char* why, linkmode::Next next, bool radioUp = true) {
    if (next != linkmode::Next::none) saveNext(next);
    g_persistDue |= g_box->device.takePendingPersist();
    if (g_persistDue != 0) persistDue();
    if (g_box->trust.flush(g_box->hub->pairing(), g_nvs, nowMs) & kTrustLedgerFailed)
        GLOGW(kTag, "paired-device list change not saved before the reboot");
    otaBuy(false, true);
    if (radioUp) {
        g_box->port.goodbyeAll(NackCode::REBOOTING);
        g_box->blePort.goodbye(NackCode::REBOOTING);
    } else {
        // esp_restart() runs this IDF hook on this task: an RPC to the C6, whose
        // reply timeout is as long as the task watchdog's window.
        (void)esp_unregister_shutdown_handler(reinterpret_cast<shutdown_handler_t>(esp_wifi_stop));
    }
    g_box->serial.goodbye(NackCode::REBOOTING);
    GLOGW(kTag, "rebooting: %s", why);
    geiger::drainToSinks();
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

// Live sessions (parked ones do not hold a boot), and whether a ready one
// holds configure (the hub tiers the cable's configure, SPEC 12.2). Hub task.
struct SessionsNow {
    bool any = false;
    bool configure = false;
};
SessionsNow sessionsNow() {
    SessionsNow n;
    for (size_t i = 0;; ++i) {
        const valence::HubSession* s = g_box->hub->sessionBySlot(i);
        if (s == nullptr) break;
        if (!s->occupied() || s->state == valence::HubSessionState::STALE) continue;
        n.any = true;
        if (s->ready && s->role == AccessLevel::configure) n.configure = true;
    }
    return n;
}

// SPEC 13.1, 13.4, 13.4.1: the advertisement (GATT in config mode only), the
// presence term of the provisioning gate, the network look, and the policy and
// commit reboots, none while a motion source runs or a join is in flight. Hub
// task.
void serviceLinkMode(uint32_t nowMs, bool motion) {
    linkmode::Policy& m = g_box->mode;
    const bool up = g_stationUp.load(std::memory_order_acquire);
    m.tick(up && g_wsUp && g_endpointIpv4 != 0, nowMs);
    m.noteMotion(motion);
    if (const uint32_t s = g_box->device.takePresenceApproval()) g_box->desk->presenceApproved(s, nowMs);
    if (m.advertising()) {
        ble::bringUp(VALENCE_HUB_NAME, m.configMode());
        ble::setAdvertising(m.advertisingNow(), m.advFlags(g_box->hub->pairingWindowOpen()), __builtin_bswap32(g_endpointIpv4),
                            kWsPort);
    }
    g_netLook.store(uint8_t(m.look()), std::memory_order_relaxed);
    // A join answered live in config mode commits by rebooting once its ECHO
    // left; a failed one answered NACK and reboots nothing (SPEC 13.9).
    if (const std::optional<uint32_t> in = g_box->desk->takeCommitReboot()) {
        g_box->device.enableRadios();
        g_configRebootAtMs = nowMs + std::max<uint32_t>(*in, 1);
        GLOGW(kTag, "config mode: joined and saved, rebooting into normal mode in %lu ms",
              static_cast<unsigned long>(*in));
    }
    if (motion || g_box->desk->busy()) return;
    if (g_configRebootAtMs != 0 && int32_t(nowMs - g_configRebootAtMs) >= 0)
        rebootNow(nowMs, "leaving config mode", linkmode::Next::none);
    if (g_configRebootAtMs != 0) return;
    const SessionsNow s = sessionsNow();
    switch (m.rebootWanted(s.any, s.configure, up)) {
        case linkmode::Next::config_join_failed:
            rebootNow(nowMs, "no network within the join window: into config mode",
                      linkmode::Next::config_join_failed);
        case linkmode::Next::skip_auto:
            rebootNow(nowMs, "the saved network is back: out of config mode", linkmode::Next::skip_auto);
        default:
            break;
    }
}

// This boot's catalog (SPEC 8.6: fixed per boot). Config mode serves the
// provisioning catalog (SPEC 13.4.1), copied out of a full one built in PSRAM
// for the copy and freed after it: the copy's labels are the builder's
// literals, never the scratch's.
bool buildBootCatalog(Catalog32& out, bool provisioning) {
    if (!provisioning) return buildValenceCatalog(out, boardFeatures());
    void* mem = heap_caps_malloc(sizeof(Catalog32), MALLOC_CAP_SPIRAM);
    if (mem == nullptr) return false;
    auto* full = new (mem) Catalog32();
    const bool ok = buildValenceCatalog(*full, boardFeatures()) && buildProvisioningCatalog(out, *full);
    full->~Catalog32();
    heap_caps_free(mem);
    return ok;
}

// ---- tick phase watchdog -----------------------------------------------------
// Names what made a hub tick late: every session waits on this one task, so a
// tick over kSlowTickUs is a stall for all of them (bd val-ni0).
constexpr int64_t kSlowTickUs = 50000;

struct PhaseClock {
    int64_t start = 0;
    int64_t last = 0;
    int64_t worstUs = 0;
    const char* worst = "none";

    void begin() {
        start = last = esp_timer_get_time();
        worstUs = 0;
        worst = "none";
    }
    void mark(const char* phase) {
        const int64_t now = esp_timer_get_time();
        if (now - last > worstUs) {
            worstUs = now - last;
            worst = phase;
        }
        last = now;
    }
};

// ---- the hub task ------------------------------------------------------------
// CORE 1. The LP core renders motion's edges, so HP core 1 carries no
// emitter; core 0 runs app_main and the esp_hosted SDIO
// service that the whole network path depends on. Keeping the hub's 5 ms tick
// and its bounded socket writes off the core that services the radio bridge is
// the same separation the S3 makes between comms and real time, drawn where
// this silicon actually puts the work.
void hubTask(void*) {
    // SUBSCRIBED TO THE TASK WATCHDOG, AND THAT IS THE OTHER HALF OF OTA
    // ROLLBACK (val-091.16). A new image is PENDING_VERIFY until the liveness
    // loop buys it, and the bootloader only reverts an unbought image on a
    // RESET -- which a hung task does not produce by itself. With
    // ESP_TASK_WDT_PANIC this loop going quiet IS that reset. Non-fatal if the
    // subscribe fails: an unwatched hub still runs.
    if (esp_task_wdt_add(nullptr) != ESP_OK)
        GLOGW(kTag, "watchdog setup failed: a hung hub will not reset itself");
    TickType_t last = xTaskGetTickCount();
    PhaseClock phase;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
        esp_task_wdt_reset();
        ++g_ticks;
        phase.begin();
        const uint32_t nowMs = uint32_t(esp_timer_get_time() / 1000);

        // Port first: it performs the deferred attach/detach and re-arms the
        // per-tick BLOB pacing budget that update() is about to spend.
        // Read once: the desk's join gate and the saved list's scan gate.
        const MotionCensus mo = motionCensus();
        const bool motion = motionRuns(mo);
        const bool ota = otaInFlight();
        g_flashHeld = ota || !motionFlashOk(mo);
        g_box->desk->setMotionRuns(motion);
        g_box->port.loop(nowMs);
        phase.mark("ws.loop");
        g_box->serial.loop(nowMs);
        phase.mark("serial.loop");
        g_blePipe->setNow(nowMs);
        g_box->blePort.loop(nowMs);
        phase.mark("ble.loop");
        g_box->hub->update(g_box->clock.nowUs());
        phase.mark("hub.update");
        // After update(): a join that finished answers on this same tick.
        g_box->desk->tick();
        g_box->nets->tick(nowMs, motion);
        phase.mark("desk.tick");

        // The device half: deferred latch clear, the motion plane's STATE, the
        // 0x1000 republish and the hub-status line. It says which debounced
        // writes are due; the writes themselves are NVS and so live here.
        // HELD, never dropped, while an update is writing the other app slot:
        // the machine is idle with motor power off (ValenceOta.h), and an NVS
        // commit (now and then a sector erase) has no business interleaving
        // with that transfer. A
        // successful update reboots before the hold drains, so a change made
        // DURING an update does not survive it; one made before it does.
        if (g_radioLost.load(std::memory_order_acquire)) g_box->device.beginRadioReboot(nowMs);
        g_persistDue |= g_box->device.tick(nowMs);
        phase.mark("device.tick");
        if (g_box->device.rebootDue()) {
            if (g_box->device.rebootForRadio())
                rebootNow(nowMs, "radio module not responding", linkmode::Next::none, false);
            if (g_box->device.rebootIntoConfig())
                rebootNow(nowMs, "config-mode gesture", linkmode::Next::config_gesture);
            rebootNow(nowMs, "HOME hold", linkmode::Next::none, !g_radioLost.load(std::memory_order_acquire));
        }
        if (g_persistDue != 0 && !g_flashHeld) persistDue();
        phase.mark("persistDue");
        // nowMs is uptime, which is also the §12.3 gesture's clock.
        const uint8_t trust = g_box->trust.tick(g_box->hub->pairing(), g_nvs, nowMs, g_flashHeld);
        phase.mark("trust.tick");
        if (!g_flashHeld) otaBuy(false, true);   // a live image's buy held for rest
        noteSavesPending(nowMs);
        if (trust & kTrustLedgerFailed)
            GLOGW_EVERY_MS(30000, kTag, "trust ledger not persisted: retrying every %lu ms",
                           static_cast<unsigned long>(kLedgerWriteMinIntervalMs));
        if (trust & kTrustGestureFailed)
            GLOGW(kTag, "pairing gesture counter not cleared: this boot may count as short");
        if (uint32_t(nowMs - g_lastEndpointMs) >= 1000u) {
            g_lastEndpointMs = nowMs;
            refreshEndpoint();
        }
        phase.mark("refreshEndpoint");
        serviceLinkMode(nowMs, motion);
        phase.mark("linkMode");
        // Here and nowhere else: a reply reads the hub's etag and window (T5).
        g_box->discovery.poll(*g_box->hub, nowMs);
        phase.mark("discovery.poll");

        uint8_t sendSlot = 0xFF;
        const uint32_t worstSendUs = g_box->port.takeWorstSendUs(sendSlot);
        if (phase.last - phase.start > kSlowTickUs) {
            GLOGW_EVERY_MS(1000, kTag, "slow tick %lu ms: worst phase %s %lu ms, slowest ws send %lu us (slot %u)",
                           static_cast<unsigned long>((phase.last - phase.start) / 1000), phase.worst,
                           static_cast<unsigned long>(phase.worstUs / 1000),
                           static_cast<unsigned long>(worstSendUs), unsigned(sendSlot));
        }
        geiger::drainToSinks();
    }
}

}  // namespace

// ---- public surface ----------------------------------------------------------

// ValenceDevice's platform seam (ValenceDevice.h). esp_timer is the clock the
// motion engine plans against, which is what makes it the right one here.
uint64_t deviceNowUs() { return uint64_t(esp_timer_get_time()); }
uint32_t deviceFreeHeapBytes() { return uint32_t(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)); }

valence::Hub* hub() { return (g_box && g_box->hub) ? &*g_box->hub : nullptr; }

selfcheck::LedgerBoot hubLedgerBoot() { return g_ledgerBoot; }

uint8_t hubSavesPending() { return g_savesPending.load(std::memory_order_relaxed); }

bool hubFlashHeld() { return g_flashHeld; }

bool hubStoredRadiosOff() {
    std::array<std::byte, stored::kConfigBlobBytes> buf{};
    const std::span<const std::byte> blob = loadBlob(kNvsCfgKey, buf);
    StoredConfig c;
    MotionTuning t = motionDefaultTuning();
    StoredModes m;
    uint16_t gen = 0;
    return !blob.empty() && stored::decodeConfig(blob, t, c, t, m, gen) && !m.radios;
}

linkmode::Next hubTakeNext() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) return linkmode::Next::none;
    uint8_t v = 0;
    const bool had = nvs_get_u8(h, kNvsNextKey, &v) == ESP_OK;
    if (had && nvs_erase_key(h, kNvsNextKey) == ESP_OK) nvs_commit(h);
    nvs_close(h);
    return v <= uint8_t(linkmode::Next::skip_auto) ? linkmode::Next(v) : linkmode::Next::none;
}

void hubSetLinkRssi(int8_t rssi) {
    if (g_box) g_box->device.setLinkRssi(rssi);
}

void hubRadioLinkLost() { g_radioLost.store(true, std::memory_order_release); }

HubCensus hubCensus() {
    HubCensus c{};
    if (!g_box || !g_box->hub) return c;
    for (size_t i = 0;; ++i) {
        const valence::HubSession* s = g_box->hub->sessionBySlot(i);
        if (s == nullptr) break;
        if (!s->occupied()) continue;
        if (s->state == valence::HubSessionState::STALE) ++c.parked;
        else ++c.sessions;
    }
    c.ticks = g_ticks;
    c.wsFrames = g_box->port.framesRx();
    c.wsDrops = g_box->port.drops();
    c.wsSockets = uint32_t(g_box->port.openSockets());
    c.uiSockets = uint32_t(http80Sockets());
    c.stackFree = g_hubTask ? uint32_t(uxTaskGetStackHighWaterMark(g_hubTask)) : 0;
    c.lateSamples = g_box->device.lateSamples();
    return c;
}

uint8_t hubPairLook() { return g_box ? uint8_t(g_box->device.pairLook()) : 0; }

void hubSetStationUp(bool up) { g_stationUp.store(up, std::memory_order_release); }
linkmode::NetLook hubNetLook() { return linkmode::NetLook(g_netLook.load(std::memory_order_relaxed)); }

bool hubBegin(linkmode::Boot route, bool autoEntry) {
    geiger::logBegin();

    // PSRAM, via placement-new (T2). The catalog alone is ~22 KB of pooled
    // field storage and the hub carries the session table and the retained
    // store; in .bss that is internal RAM the network stack allocates from at
    // runtime. The TASK STACK below stays internal on purpose.
    void* mem = heap_caps_malloc(sizeof(HubBox), MALLOC_CAP_SPIRAM);
    if (mem == nullptr) {
        GLOGE(kTag, "could not reserve %u bytes of external RAM for the hub", unsigned(sizeof(HubBox)));
        geiger::drainToSinks();
        return false;
    }
    g_box = new (mem) HubBox();
    g_box->minter.begin();
    g_box->device.bindTokenGate(&g_box->minter);

    if (!buildBootCatalog(g_box->catalog, linkmode::isConfig(route))) {
        GLOGE(kTag, "catalog build overflowed a memory pool");
        geiger::drainToSinks();
        return false;
    }

    // BEFORE the Hub exists, so the device is already holding stored truth
    // when the retained pushes below seed the channels. A load that ran after
    // the first publish would make the first snapshot a lie any subscriber has
    // already adopted. A rejected blob is logged and the factory values stand.
    std::span<std::byte> scratch(g_box->blobScratch);
    uint16_t storedGen = 0;
    bool haveStored = false;
    std::span<const std::byte> blob = loadBlob(kNvsCfgKey, scratch);
    if (!blob.empty()) {
        const auto adopted = g_box->device.adoptConfigBlob(blob, storedGen);
        haveStored = adopted.has_value();
        if (!haveStored)
            GLOGW(kTag, "stored config rejected: %s (%u B), factory values in use",
                  stored::configRejectName(adopted.error()), unsigned(blob.size()));
    }
    blob = loadBlob(kNvsPresetsKey, scratch);
    if (!blob.empty()) {
        if (g_box->device.adoptPresetsBlob(blob)) GLOGI(kTag, "pattern presets loaded from storage");
        else GLOGW(kTag, "stored presets rejected (header, version, size or name), presets start empty");
    }

    // The arbiter's window and ceilings ARE the stored config: pushed before
    // the hub exists so the first 0x1000 snapshot and the machine agree.
    g_box->device.pushConfigToMotion(WindowPost::adopt);

    g_box->hub.emplace(g_box->catalog, g_box->clock, g_box->rng, g_box->device);
    // cfg_gen survives the reboot with the values it belongs to (§4.2). The
    // library exposes advance-only (bumpConfigGeneration), which is correct for
    // its RFC-011 job, so the restore walks the u16 up to the stored value; it
    // terminates by wrapping and costs one increment per step, nothing more.
    if (haveStored) {
        while (g_box->hub->cfgGen() != storedGen) g_box->hub->bumpConfigGeneration();
        GLOGI(kTag, "config loaded from storage, cfg_gen=%u", unsigned(storedGen));
    }
    if (g_box->hub->catalogEncodedBytes() == 0) {
        GLOGE(kTag, "catalog encoded to 0 bytes: it did not fit the hub buffer (%u B)",
              unsigned(valence::Hub::catalogScratchCapacity()));
        geiger::drainToSinks();
        return false;
    }
    g_box->hub->setIdentity(VALENCE_PRODUCT, FIRMWARE_MAJOR_MINOR, VALENCE_HUB_NAME);
    // SPEC 11.2: ESTOP opens the motor switch on this board (motionEstop()),
    // so an ESTOP is a category 0 stop that loses home.
    g_box->hub->setEstopCutsPower(true);
    // RFC-121: WELCOME identity says config mode; a boot mode, set before sessions.
    g_box->hub->setConfigMode(linkmode::isConfig(route));
    g_box->hub->setHubInstanceId(loadOrMintInstanceId());
    g_box->device.setRoute(route);
    refreshEndpoint();

    // EVERY advertised STATE gets its truthful at-rest value before the first
    // client can subscribe (ValenceDevice.cpp's file header says why).
    g_box->device.attach(*g_box->hub, g_box->catalog);
    // RFC-053: ESTOP datagrams share the §13.8 port. The hub they latch is
    // bound and the port offers every datagram here first, both before that
    // port's first poll; the reply's datagram_estop bit reads the same switch.
    estopDatagramBind(&*g_box->hub);
    g_box->discovery.setDatagramHook(&estopDatagramHook);
    g_box->discovery.setReplyFlagsHook(&estopDatagramReplyFlags);

    // SPEC §12.3: the ledger before the WS port starts, so no HELLO is judged
    // against an empty one, and the boot's half of the power-cycle gesture.
    const TrustBoot tb = g_box->trust.boot(g_box->hub->pairing(), g_nvs,
                                           esp_reset_reason() == ESP_RST_POWERON);
    g_ledgerBoot.hubUp = true;
    g_ledgerBoot.loaded = tb.ledgerLoaded;
    g_ledgerBoot.rejected = tb.ledgerRejected;
    g_ledgerBoot.paired = unsigned(tb.paired);
    if (tb.ledgerRejected)
        GLOGE(kTag, "stored paired-device list unreadable or rejected: no pairings; "
                    "the power-cycle gesture opens pairing");
    else GLOGI(kTag, "paired devices: %u%s", unsigned(tb.paired), tb.ledgerLoaded ? "" : " (none stored)");
    if (!tb.counterSaved) GLOGW(kTag, "pairing gesture counter not saved: this boot does not count");
    if (route == linkmode::Boot::config_gesture) {
        // SPEC 12.3 config-mode exception, the gesture entry only: the
        // window's grant is configure whether or not configure tokens exist;
        // the press re-opens it.
        g_box->hub->setPresenceDefaultRole(AccessLevel::configure);
        g_box->hub->openPresenceWindow();
        GLOGW(kTag, "CONFIG MODE (gesture): BLE + USB serial, no WebSocket; "
                    "pairing open %lu s, first knock gets configure",
              static_cast<unsigned long>(limits::pairing_window_default_s));
    } else if (route == linkmode::Boot::config_policy && !tb.claimable) {
        // SPEC 12.3: policy config mode opens no window at boot; a PAIR press
        // approves the one configure ask instead.
        GLOGW(kTag, "CONFIG MODE (policy): BLE + USB serial, no WebSocket; "
                    "a PAIR press approves one configure request");
    } else if (tb.openWindow()) {
        g_box->hub->openPresenceWindow();
        if (tb.claimable)
            GLOGW(kTag, "pairing open for %lu s: unclaimed, the first knock gets configure",
                  static_cast<unsigned long>(limits::pairing_window_default_s));
        else
            GLOGW(kTag, "pairing open for %lu s: power-cycle gesture (%u short boots)",
                  static_cast<unsigned long>(limits::pairing_window_default_s), unsigned(tb.shortBoots));
    }

    auto etag = g_box->hub->catalogEtag();
    GLOGI(kTag, "catalog: %u entries, %u B encoded (scratch %u B)",
          unsigned(g_box->catalog.count), unsigned(g_box->hub->catalogEncodedBytes()),
          unsigned(valence::Hub::catalogScratchCapacity()));
    const CatalogHeadroom room = catalogHeadroom(g_box->catalog, g_box->hub->catalogEncodedBytes());
    GLOGI(kTag, "accessory headroom: %u accessories; free %u entries, %u layout, %u schema, %u safe, %lu B",
          unsigned(room.accessories), unsigned(room.entries), unsigned(room.layout),
          unsigned(room.schema), unsigned(room.safe), static_cast<unsigned long>(room.bytes));
    GLOGI(kTag, "catalog etag: %02x%02x%02x%02x%02x%02x%02x%02x",
          unsigned(etag[0]), unsigned(etag[1]), unsigned(etag[2]), unsigned(etag[3]),
          unsigned(etag[4]), unsigned(etag[5]), unsigned(etag[6]), unsigned(etag[7]));
    GLOGI(kTag, "hub memory %u B in PSRAM, boot_id=%08lx, %s",
          unsigned(sizeof(HubBox)), static_cast<unsigned long>(g_box->hub->bootId()),
          FIRMWARE_VERSION);

    // The saved-network list, the provisioning desk and the USB serial
    // binding, before the hub task that pumps them. Non-fatal: without the
    // pipe the hub still serves WS, and without the station (wifi_up failed)
    // every wifi_join answers `station down`.
    g_box->nets.emplace(stationNets());
    g_box->nets->adopt(stationBootList());
    g_box->nets->attach(*g_box->hub);
    g_box->device.bindNetworks(&*g_box->nets);
    g_box->desk.emplace(*g_box->hub, g_box->catalog.find(channels::provisioning), provisioningStation(),
                        *g_box->nets, kWsPort);
    if (linkmode::isConfig(route)) g_box->desk->setCommitReboot(kCommitRebootMs);
    g_box->desk->setRadiosOff(route == linkmode::Boot::radios_off);
    if (ISerialPipe* usb = usbSerialPipeBegin()) g_box->serial.begin(*g_box->hub, *usb, &*g_box->desk);
    g_blePipe = &ble::pipe();
    g_box->blePort.begin(*g_box->hub, *g_blePipe, &*g_box->desk, "ble", false);
    g_box->mode.boot(route, autoEntry, uint32_t(esp_timer_get_time() / 1000));
    GLOGW(kTag, "route: %s", linkmode::bootName(route));

    tcpTallyWatch(kWsPort);
    // SPEC 13.1, 13.4.1: no WebSocket listener and no discovery in config
    // mode or without radios.
    const bool ws = route == linkmode::Boot::normal;
    if (ws && !g_box->port.begin(&*g_box->hub, kWsPort)) {
        GLOGE(kTag, "WebSocket port failed to start on :%u", unsigned(kWsPort));
        geiger::drainToSinks();
        return false;
    }
    g_wsUp = ws;
    // Non-fatal: a hub with no /uitoken still serves every watch-tier client
    // and every paired one. Losing the mint costs the browser onramp, not the
    // machine.
    if (!g_box->minter.attachRoutes()) GLOGW(kTag, "browser access token unavailable (/uitoken): browser access is off");
    // Non-fatal: a typed address always works (SPEC 13.7). After the WS port,
    // so no reply names an endpoint that is not listening.
    if (ws) g_box->discovery.begin(uint16_t(udp_discovery::port), VALENCE_HUB_NAME, FIRMWARE_MAJOR_MINOR, kWsPort);

    // Stack: internal by construction (plain xTaskCreatePinnedToCore). The size
    // and the measurement that set it live on kHubTaskStackBytes in ValenceHub.h.
    if (xTaskCreatePinnedToCore(hubTask, "ValenceHub", kHubTaskStackBytes, nullptr, 5,
                                &g_hubTask, 1) != pdPASS) {
        GLOGE(kTag, "hub task create failed");
        geiger::drainToSinks();
        return false;
    }
    geiger::drainToSinks();
    return true;
}

}  // namespace valence