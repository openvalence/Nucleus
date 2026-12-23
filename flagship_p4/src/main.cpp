// flagship_p4 -- Nucleus bring-up on the OSSM Flagship: silicon report, the
// LP core quadrature emitter, and the network up through the C6
// Constraints:
// - BENCH FIRMWARE, not the product. Pure ESP-IDF on purpose: the ULP binary
//   reaches the final link only in an IDF project (platformio.ini header).
// - Every pin is a BoardPins.h name. The LP core drives QUAD_A/QUAD_B
//   (ulp/lp_quad.c); nothing in this file drives a board net.
// - The LP core clock is MEASURED, never assumed. kLpCyclesPerEdge is exact,
//   so scope edges/s times kLpCyclesPerEdge IS the LP clock.
// - WiFi is esp_wifi_remote over esp_hosted: the esp_wifi_* calls below run on
//   the C6. Pins and bus live in sdkconfig.defaults. The saved networks and
//   every join, reconnects included, are the Station task's
//   (hub/ValenceProvisioning.cpp); secrets.h only seeds slot 0 on first boot.
// - On the barnacle (CONFIG_NUCLEUS_BOARD_BARNACLE) PAIR is S2 on the R+D
//   board, read through the helper link, and the Flagship's private power
//   bus is not probed: the R+D board has no part on it.
// See: docs/flagship-board.md section 8, bd val-091

#include <array>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <driver/gpio.h>
#include <esp_chip_info.h>
#include <esp_event.h>
#include <esp_flash.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <esp_hosted.h>
#include <esp_hosted_event.h>
#include <esp_hosted_os_abstraction.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>
#include <sdkconfig.h>
#include <ulp_lp_core.h>
#include "geiger/geiger.h"
#include "hub/ValenceHub.h"
#include "hub/ValenceProvisioning.h"
#include "motion/MotionArbiter.h"
#include "motion/ValenceMotion.h"
#include "patterns/ValencePattern.h"
#include "system/ValenceDiag.h"
#include "system/ValenceOta.h"
#include "system/BoardPins.h"
#include "system/ValenceBoardIo.h"
#include "system/ValenceDbg.h"   // compiled here so the build checks it; called from nowhere by default
#include "system/ValenceDriveLink.h"
#include "system/ValenceFan.h"
#include "system/ValenceGlow.h"
#include "system/ValenceLogBridge.h"
#include "system/ValenceMotorSwitch.h"
#include "system/ValencePower.h"
#include "system/ValenceSelfCheck.h"
#ifdef CONFIG_NUCLEUS_BOARD_BARNACLE
#include "system/BarnacleLink.h"
#endif
#include "ulp_main.h"

// ---- LP core emitter steering ---------------------------------------------------

// Cycles per edge handed to the LP core, EXACT: f_LP = scope edges/s * this.
// 4003 is PRIME on purpose: the poll loop is 5 cycles and 4000 would land every
// edge on the same phase and hide that quantization (measured, val-091 / sd-1bi.3).
static constexpr uint32_t kLpCyclesPerEdge = 4003;

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[]   asm("_binary_ulp_main_bin_end");

// ---- network -------------------------------------------------------------------

static volatile bool g_got_ip = false;
// Any network to try at boot: provisioned or compiled in (LinkMode.h).
static bool g_have_credentials = false;
static bool g_hosted_ok = false;   // the C6 answered over SDIO; app_main only
static char g_ip[16] = "-";
// Event-loop task only, except g_wifi_drops, which the liveness line reads.
// A drop is losing a link that had an address; a failed rejoin is not one.
static std::atomic<uint32_t> g_wifi_drops{0};
static int64_t g_wifi_down_us = 0;   // esp_timer at the last drop, 0 while up

static const char* wifi_reason_name(uint8_t r) {
    switch (r) {
        case WIFI_REASON_AUTH_EXPIRE:            return "auth expired";
        case WIFI_REASON_ASSOC_LEAVE:            return "left";
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: return "4-way handshake timeout";
        case WIFI_REASON_BEACON_TIMEOUT:         return "beacon timeout";
        case WIFI_REASON_NO_AP_FOUND:            return "no AP found";
        case WIFI_REASON_AUTH_FAIL:              return "auth failed";
        case WIFI_REASON_HANDSHAKE_TIMEOUT:      return "handshake timeout";
        case WIFI_REASON_CONNECTION_FAIL:        return "connection failed";
        case WIFI_REASON_ROAMING:                return "roaming";
        default:                                 return "802.11 reason";
    }
}

// Logs only: the Station task reconnects (hub/ValenceProvisioning.cpp).
static void wifi_event(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const auto* d = static_cast<const wifi_event_sta_disconnected_t*>(data);
        if (g_got_ip) {
            g_wifi_down_us = esp_timer_get_time();
            const uint32_t n = g_wifi_drops.load(std::memory_order_relaxed) + 1;
            g_wifi_drops.store(n, std::memory_order_relaxed);
            GLOGW("wifi", "connection lost (drop #%lu): %s (%u), rssi %d dBm", static_cast<unsigned long>(n),
                  wifi_reason_name(d->reason), unsigned(d->reason), int(d->rssi));
        } else {
            GLOGW_EVERY_MS(5000, "wifi", "join failed: %s (%u)", wifi_reason_name(d->reason), unsigned(d->reason));
        }
        g_got_ip = false; strcpy(g_ip, "-");
        valence::hubSetStationUp(false);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        auto* e = static_cast<ip_event_got_ip_t*>(data);
        snprintf(g_ip, sizeof g_ip, IPSTR, IP2STR(&e->ip_info.ip));
        g_got_ip = true;
        valence::hubSetStationUp(true);
        if (g_wifi_down_us != 0) {
            GLOGW("wifi", "back after %lu ms (drop #%lu), ip %s",
                  static_cast<unsigned long>((esp_timer_get_time() - g_wifi_down_us) / 1000),
                  static_cast<unsigned long>(g_wifi_drops.load(std::memory_order_relaxed)), g_ip);
            g_wifi_down_us = 0;
        } else {
            // The C6's own answer after the join: anything but 0 (WIFI_PS_NONE)
            // is the AP holding inbound frames to a beacon.
            wifi_ps_type_t ps = WIFI_PS_MIN_MODEM;
            const esp_err_t pe = esp_wifi_get_ps(&ps);
            GLOGI("wifi", "joined, ip %s, power save mode %d (query result: %s)", g_ip, int(ps), esp_err_to_name(pe));
        }
    }
}

static bool nvs_up() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); err = nvs_flash_init();
    }
    if (err != ESP_OK) printf("nvs_flash_init: %s\n", esp_err_to_name(err));
    return err == ESP_OK;
}

// esp_hosted's buffers: internal RAM first, PSRAM when no internal block fits.
// A refused SDIO receive buffer ends the C6 link for good: sdio_read_task has
// already cleared the C6's interrupt and waits for one that never comes (bd
// val-fxcb). Do not use CONFIG_ESP_HOSTED_MEMPOOL_PREFER_SPIRAM instead: it
// moves every buffer, and the steer's late ticks rose with it.
// Any task, never an ISR.
static void* (*s_hostedAlloc)(size_t, size_t) = nullptr;

static void* hostedAlloc(size_t size, size_t align) {
    void* p = s_hostedAlloc(size, align);
    if (p != nullptr) return p;
    p = heap_caps_aligned_alloc(align, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (p != nullptr)
        GLOGI_EVERY_MS(60000, "health", "radio buffer placed in external memory: no free internal block of %u bytes",
                       unsigned(size));
    return p;
}

// `joinSaved` false: the station joins only for a wifi_join (LinkMode.h).
// `radios` false (the radios-off route): the C6 is connected, so the self
// check still sees it, and the saved list is loaded, but WiFi never starts
// and BLE never comes up.
static bool wifi_up(bool joinSaved, bool radios) {
    esp_err_t err;
    if ((err = esp_netif_init()) != ESP_OK)                  { printf("esp_netif_init: %s\n", esp_err_to_name(err)); return false; }
    if ((err = esp_event_loop_create_default()) != ESP_OK)   { printf("event loop create failed: %s\n", esp_err_to_name(err)); return false; }
    esp_netif_create_default_wifi_sta();

    // esp_hosted 2.x does not self-start under esp_wifi_init: bring the SDIO
    // transport up, connect to the slave, and read its firmware version. That
    // version line is the evidence the C6 carries the hosted slave image.
    // Before the transport starts: with RESTART_ON_FAILURE off
    // (sdkconfig.defaults) this event is the only word that the link died.
    esp_event_handler_register(
        ESP_HOSTED_EVENT, ESP_HOSTED_EVENT_TRANSPORT_FAILURE,
        [](void*, esp_event_base_t, int32_t, void*) { valence::hubRadioLinkLost(); }, nullptr);
    s_hostedAlloc = g_h.funcs->_h_malloc_align;
    g_h.funcs->_h_malloc_align = hostedAlloc;
    const int64_t t0 = esp_timer_get_time();
    int rc = esp_hosted_init();
    printf("C6 link init: %d in %.0f ms\n", rc, (esp_timer_get_time() - t0) / 1000.0);
    if (rc != 0) return false;
    rc = esp_hosted_connect_to_slave();
    printf("C6 link connect: %d at %.0f ms\n", rc, (esp_timer_get_time() - t0) / 1000.0);
    if (rc != 0) return false;
    esp_hosted_coprocessor_fwver_t ver = {};
    rc = esp_hosted_get_coprocessor_fwversion(&ver);
    printf("C6 firmware: rc=%d version %u.%u.%u\n", rc, unsigned(ver.major1), unsigned(ver.minor1), unsigned(ver.patch1));
    g_hosted_ok = (rc == 0);

    // The saved list (RFC-116) and the task that joins from it, before the
    // start whose STA_START event wakes that task. No SSID is ever printed.
    if (!valence::stationBegin(joinSaved)) return false;
    printf("saved networks: %u\n", unsigned(valence::stationBootList().count()));
    g_have_credentials = valence::stationBootList().count() > 0;
    if (!radios) {
        printf("Wi-Fi and BLE off (stored setting): USB serial only\n");
        return true;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    printf("Wi-Fi init on the C6: %s at %.0f ms\n",
           esp_err_to_name(err), (esp_timer_get_time() - t0) / 1000.0);
    if (err != ESP_OK) return false;

    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event, nullptr);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event, nullptr);

    if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK)        { printf("set_mode: %s\n", esp_err_to_name(err)); return false; }
    if ((err = esp_wifi_start()) != ESP_OK)                        { printf("wifi_start: %s\n", esp_err_to_name(err)); return false; }

    // POWER SAVE OFF, and this is a LATENCY constraint, not a preference. The
    // IDF default is WIFI_PS_MIN_MODEM: the station sleeps between DTIM
    // beacons and the AP HOLDS INBOUND FRAMES until the next wake, so every
    // client-to-hub motion sample waits out a beacon interval it did not have
    // to. Both retired boards disabled it for the same reason.
    // NON-FATAL on failure -- this is an esp_hosted RPC to the C6, and a hub
    // that streams with extra latency still beats one that refuses to boot --
    // but LOUD, because a silent revert to PS_MIN_MODEM reads as a motion-path
    // problem and gets hunted there. Measured both ways on the bench; the
    // numbers live on bd val-091.11.
    if ((err = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK)
        GLOGW("wifi", "Wi-Fi power save off failed: %s, inbound frames wait for DTIM", esp_err_to_name(err));
    return true;
}

// PAIR (active low, BoardPins.h) read low on every one of 5 samples over 40 ms.
static bool pairHeldAtBoot() {
#ifdef CONFIG_NUCLEUS_BOARD_BARNACLE
    return valence::barnaclePairHeldAtBoot();
#else
    gpio_config_t io{};
    io.pin_bit_mask = 1ULL << BOARD_GPIO_BTN_PAIR;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    if (gpio_config(&io) != ESP_OK) return false;
    for (int i = 0; i < 5; ++i) {
        if (i) vTaskDelay(pdMS_TO_TICKS(10));
        if (gpio_get_level(gpio_num_t(BOARD_GPIO_BTN_PAIR)) != 0) return false;
    }
    return true;
#endif
}

// ---- LP core -----------------------------------------------------------------

static bool start_lp_core() {
    esp_err_t err = ulp_lp_core_load_binary(ulp_main_bin_start,
                                            size_t(ulp_main_bin_end - ulp_main_bin_start));
    if (err != ESP_OK) { printf("LP core load failed: %s\n", esp_err_to_name(err)); return false; }

    // Steer BEFORE run so the first edge is already on cadence. The LP core
    // parks on step == 0, so ordering is a nicety, not a race.
    // THIS CONSTANT RATE IS THE PRE-MOTION LIVENESS PROOF ONLY, and it lasts
    // ONE LEASE: the lease length is read once at the LP core's start, and
    // this one renewal lapses kLeaseUs later (~40 edges at this rate, into an
    // unpowered drive), with the fence still open. motionBegin() takes the
    // wheel a few seconds later; from then on the arbiter is the sole writer
    // of every one of these words (ValenceMotion.cpp).
    ulp_g_step_q8      = kLpCyclesPerEdge << 8;
    ulp_g_dir          = 1;
    ulp_g_lease_cycles = valence::kLeaseCycles;
    ulp_g_lease        = 1;

    ulp_lp_core_cfg_t cfg = {};
    cfg.wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_HP_CPU;   // start once, never sleep
    err = ulp_lp_core_run(&cfg);
    if (err != ESP_OK) { printf("LP core start failed: %s\n", esp_err_to_name(err)); return false; }
    return true;
}

// ---- reporting ---------------------------------------------------------------

static void report() {
    esp_chip_info_t info{};
    esp_chip_info(&info);
    uint32_t flash_bytes = 0;
    esp_flash_get_size(nullptr, &flash_bytes);

    printf("\n=== flagship_p4: Nucleus bench, ESP32-P4, pure ESP-IDF ===\n");
    printf("chip         : model %d, %d cores, revision %d\n", int(info.model), info.cores, info.revision);
    printf("cpu (config) : %d MHz\n", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    printf("flash        : %lu MB\n", static_cast<unsigned long>(flash_bytes / (1024u * 1024u)));
    printf("internal heap: %u free\n", unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
    printf("psram        : %u total, %u free\n",
           unsigned(heap_caps_get_total_size(MALLOC_CAP_SPIRAM)),
           unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
    printf("IDF          : %s\n", esp_get_idf_version());
}

static void report_lp() {
    printf("\n--- LP core quadrature (ulp/lp_quad.c), 40 MHz XTAL ---\n");
    printf("pins         : A=LPG%d  B=LPG%d (QUAD_A, QUAD_B)\n", BOARD_GPIO_QUAD_A, BOARD_GPIO_QUAD_B);
    printf("cycles/edge  : %lu exact for one %lu us lease  ->  f_LP = scope edges/s x %lu\n",
           static_cast<unsigned long>(kLpCyclesPerEdge), static_cast<unsigned long>(valence::kLeaseUs),
           static_cast<unsigned long>(kLpCyclesPerEdge));
    printf("LP image     : %u bytes embedded (reserve-sized; real program ~2.4 KB per size on ulp_main.elf)\n",
           unsigned(ulp_main_bin_end - ulp_main_bin_start));
}

// ---- stack high-water census ---------------------------------------------------

// T21: a high-water mark only knows the paths it has actually walked, so this
// prints ONLY a task that went DEEPER than the last line printed for it.
// Silence means "no new worst case", never "not measured", and a bench boot
// that never ran the workload is not evidence for any stack size.
// Sizes are the ones the create sites pass; app_main's comes from Kconfig.
namespace {
struct StackWatch {
    const char* name;
    uint32_t total;                   // bytes the task was created with
    uint32_t worst_free = UINT32_MAX; // deepest reported so far, bytes remaining
};
StackWatch g_stacks[] = {
    {"ValenceHub",  valence::kHubTaskStackBytes},
    {"Motion",   valence::kMotionTaskStackBytes},   // the steer
    {"Planner",  valence::kMotionTaskStackBytes},
    {"Pattern",  valence::kPatternTaskStackBytes},
    {"app_main", uint32_t(CONFIG_ESP_MAIN_TASK_STACK_SIZE)},
    {"MotorSw",  valence::kMotorSwitchTaskStackBytes},
    {"BoardIo",  valence::kBoardIoTaskStackBytes},
    {"DriveLnk", valence::kDriveLinkTaskStackBytes},
};
void note_stack(size_t i, uint32_t free_bytes) {
    if (free_bytes == 0 || free_bytes >= g_stacks[i].worst_free) return;
    g_stacks[i].worst_free = free_bytes;
    printf("[stack] %-8s deeper: %lu B free of %lu  (%.0f%% headroom)\n",
           g_stacks[i].name,
           static_cast<unsigned long>(free_bytes),
           static_cast<unsigned long>(g_stacks[i].total),
           100.0 * double(free_bytes) / double(g_stacks[i].total));
}
}  // namespace

// ---- entry -------------------------------------------------------------------

extern "C" void app_main() {
    // BEFORE ANYTHING, the delay included: motor power stays off until the
    // self-check proves the board (val-091.21). The 100k pull-downs hold the
    // switch off through reset; this makes it an actively driven low.
    valence::selfCheckHoldMotorOff();
    // RS485 DE and /RE float near 1.65 V until driven (Hardware hw-3jk): DE
    // low before anything else, so the transceiver never drives the bus unasked.
    valence::driveLinkHoldIdle();

    // USB-Serial/JTAG needs a moment to re-enumerate after flash; print into
    // the void otherwise. Same courtesy the IDF LP example extends.
    vTaskDelay(pdMS_TO_TICKS(1000));
    report();

    // FIRST, so the archive holds the boot itself. It needs only PSRAM, and
    // the boot sequence is precisely the history a bench console loses.
    const bool diag_ok = valence::diagBegin();
    if (!diag_ok) printf("--- diagnostics archive FAILED to allocate ---\n");

    // The motor current monitor, before motion: its latched ALERT can hold the
    // motor switch open. Non-fatal; a bare stamp has no part fitted.
#ifndef CONFIG_NUCLEUS_BOARD_BARNACLE
    valence::powerBegin();
#endif

    // The motor switch's host, state off, BEFORE the self-check: the table's
    // motor-rail entries read its state, and the switch needs the power
    // monitor above for its ALERT re-arm and MOTOR_V+. It enables nothing
    // until the self-check's verdict below says so.
    if (!valence::motorSwitchBegin()) printf("--- motor switch FAILED to start: motor power stays off ---\n");

    // The status pixel, the fan and the HOME button, early so the boot
    // rainbow covers the rest of the boot. AFTER the motor switch: THERM is
    // sampled on its ADC poll.
    if (!valence::boardIoBegin()) printf("--- board I/O task FAILED: no status pixel, fan off ---\n");

    // DRV_ALM and DRV_RDY from here on, the drive's Modbus probe once motor
    // power settles. AFTER the motor switch: its task reads the switch.
    if (!valence::driveLinkBegin()) printf("--- motor link task FAILED: DRV_ALM not watched ---\n");

    const bool lp_ok = start_lp_core();
    if (lp_ok) report_lp();
    else       printf("\n--- LP core FAILED to start ---\n");

    // SPEC 13.4.1: PAIR held at boot (held through the second above) is the
    // config-mode gesture for this boot. Sampled before BoardIo's button task
    // reads the pad, which arms only on a release, so the hold fires no
    // gesture there.
    valence::linkmode::BootFacts boot{};
    const bool nvs_ok = nvs_up();
    boot.next = nvs_ok ? valence::hubTakeNext() : valence::linkmode::Next::none;
    boot.pairHeld = pairHeldAtBoot();
    if (boot.pairHeld) printf("\n*** CONFIG MODE: PAIR held at boot ***\n");
    const bool gesture = valence::linkmode::decideBoot(boot) == valence::linkmode::Boot::config_gesture;
    boot.radiosOff = !gesture && nvs_ok && valence::hubStoredRadiosOff();

    printf("\n--- network: the C6 radio, linked over SDIO ---\n");
    const bool wifi_ok = nvs_ok && wifi_up(!gesture, !boot.radiosOff);
    if (!wifi_ok) printf("--- network FAILED to start ---\n");
    boot.haveCredentials = g_have_credentials;
    const valence::linkmode::Boot route = valence::linkmode::decideBoot(boot);

    // The motion path. It TAKES OVER the LP emitter's steering words from
    // start_lp_core()'s constant-rate liveness value and parks it; from here
    // the arbiter is their sole writer.
    // BEFORE the hub, and that order is load-bearing: the hub's boot publish of
    // every motion STATE channel reads motionCensus().
    printf("\n--- motion path (motion control, Kinetic planner, LP core) ---\n");
    const bool motion_ok = valence::motionBegin();
    if (!motion_ok) printf("--- motion path FAILED to start ---\n");

    // The pattern generator: AFTER motion (it gates on motionCensus()) and
    // BEFORE the hub (the hub's boot publish pushes it its first settings).
    // Non-fatal: a machine with no generator still takes streams and moves.
    if (!valence::patternBegin()) printf("--- pattern generator FAILED to start ---\n");

    // The Valence hub. Independent of the emitters above by construction: it
    // owns its own task on core 1 and shares no peripheral with them, so a hub
    // failure must never take the bench firmware down with it. It is now the
    // ONLY source of motion intents on this board.
    printf("\n--- Valence hub ---\n");
    const bool hub_ok = valence::hubBegin(route, boot.next != valence::linkmode::Next::skip_auto);
    if (!hub_ok) printf("--- Valence hub FAILED to start ---\n");

    // The operator surface rides the :80 instance the hub's /uitoken already
    // started, so these come AFTER hubBegin(). Both are non-fatal: a machine
    // that cannot be updated or dumped still runs.
    valence::otaBegin();
    if (diag_ok) valence::diagAttachRoutes();

    // The self-check runs LAST so it can judge everything above, and after the
    // log bridge so its verdict reaches the wire (0x0008) through the hub
    // task's drain. Its verdict is the motor switch's gate: a pass runs the
    // enable sequence now, anything else holds motor power off for the boot.
    if (!valence::logBridgeBegin()) printf("--- log bridge FAILED: log listener table full ---\n");
    valence::SelfCheckFacts facts;
    facts.lpEdges = ulp_g_edges;
    facts.hostLink = g_hosted_ok;
    const bool selfCheckPassed = valence::selfCheckRun(facts);
    valence::motorSwitchSetSelfCheck(selfCheckPassed);
    valence::glowSetSelfCheck(selfCheckPassed);
    printf("\n");

    // Liveness line every 5 s.
    // NO f_LP ESTIMATE HERE ANY MORE. It divided the LP core's mcycle stamps by
    // wall time, which only reads as a clock while the emitter runs at ONE known
    // rate; steered by the motion path it printed 4.71 to 109 MHz for a 40.00 MHz
    // crystal. The LP clock is MEASURED and its home is
    // .claude/rules/motion-control.md; an instrument that lies is worse than one
    // that is absent.
    // The RSSI RPC measured 151 ms; one past a second is the C6 struggling.
    constexpr int64_t kRssiRpcSlowUs = 1000000;
    uint32_t n = 0;
    uint32_t lastTicks = 0;
    bool haveTicks = false;
    std::array<uint32_t, 6> lastArb{};
    bool haveArb = false;
    valence::linkmode::RadioWatch radioWatch;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        ++n;
        if (n % 12 == 0) valence::selfCheckRemind();   // once a minute
        valence::selfCheckDriveLink();
        const valence::SelfCheckSummary sc = valence::selfCheckSummary();
        const valence::HubCensus census = valence::hubCensus();
        // THE BUY (val-091.16). THREE conditions, and the third is the one that
        // is easy to leave out: hubBegin() returning true says the hub was
        // BUILT, not that its task is still alive, so an image whose hub hangs
        // after startup would otherwise buy itself out of the rollback that
        // exists for it. Requiring the tick counter to ADVANCE BETWEEN TWO
        // observations is the cheap liveness proof, and it lands one interval
        // later than the task watchdog's own window -- so a hung hub resets
        // first and the bootloader restores its pair.
        // The radios-off route never has an address; ticking is its proof.
        // A live image buys at its first rest (ValenceOta.h BUY AT REST).
        const valence::MotionCensus mo = valence::motionCensus();
        valence::otaBuy(hub_ok && (g_got_ip || route == valence::linkmode::Boot::radios_off) && haveTicks &&
                            census.ticks > lastTicks,
                        valence::motionFlashOk(mo));
        lastTicks = census.ticks;
        haveTicks = true;
        // The hub-status channel's RSSI, pushed from HERE and not read on the
        // hub task: the radio is on the C6, so this call is an esp_hosted RPC
        // measured at 151 ms, which on a 5 ms tick is the instrument breaking
        // the thing it measures. This loop has nothing to starve.
        int rssi = 0;   // dBm, 0 = no reading
        bool c6Answered = false;
        if (wifi_ok && g_got_ip) {
            wifi_ap_record_t ap{};
            const int64_t rpc0 = esp_timer_get_time();
            const esp_err_t rpc = esp_wifi_sta_get_ap_info(&ap);
            if (rpc == ESP_OK) {
                c6Answered = true;
                rssi = ap.rssi;
                valence::hubSetLinkRssi(ap.rssi);
                valence::stationSetLinkRssi(ap.rssi);
            }
            // A crash-ring breadcrumb when the C6 stops answering. Constant text
            // per cause, so a long outage holds one ring slot (CrashRing.h).
            if (rpc != ESP_OK)
                GLOGW_EVERY_MS(60000, "health", "RSSI read over esp_hosted failed: %s", esp_err_to_name(rpc));
            else if (esp_timer_get_time() - rpc0 > kRssiRpcSlowUs)
                GLOGW_EVERY_MS(60000, "health", "RSSI read over esp_hosted took over %lu ms",
                               static_cast<unsigned long>(kRssiRpcSlowUs / 1000));
        }
        // Judged only while joined: a lost network drops g_got_ip, a dead C6
        // sends no event and leaves it set. Do not probe with another RPC:
        // esp_hosted hands a late reply to the next caller unchecked, and one
        // of another type panics this read (bd val-fxcb).
        if (radioWatch.round(c6Answered || !(wifi_ok && g_got_ip))) valence::hubRadioLinkLost();
        const unsigned int_free = unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        const unsigned int_max = unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        const unsigned int_min = unsigned(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
        const unsigned psram_free = unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        const unsigned long drops = g_wifi_drops.load(std::memory_order_relaxed);
        // The archive's copy of the link and heap headroom: the printf line
        // below reaches the console only. Under kMsgBytes (geiger_core.hpp).
        GLOGI("health", "rssi=%d int=%u/%u min=%u psram=%u drops=%lu stream_late=%lu", rssi, int_free, int_max,
              int_min, psram_free, drops, static_cast<unsigned long>(census.lateSamples));
        // maxblock, not free, is the number that decides anything: a serve or a
        // DMA descriptor needs ONE contiguous block, and a fragmented heap
        // reads healthy on free right up to the allocation that fails
        // (.claude/rules/memory-budget.md T21).
        // The arbiter's census in the archive, logged at the first tick and on
        // every change, not every 5 s; the printf line reaches the console only.
        // Two lines: one would pass kMsgBytes (geiger_core.hpp).
        const std::array<uint32_t, 6> arb{mo.arb_mode, mo.arb_transitions, mo.arb_illegal,
                                          mo.window_edits, mo.window_held, mo.glides};
        if (!haveArb || arb != lastArb) {
            GLOGI("motion", "census arb_mode=%s arb_transitions=%lu arb_illegal=%lu",
                  mo.arb_mode < valence::kArbModeNames.size() ? valence::kArbModeNames[mo.arb_mode] : "?",
                  static_cast<unsigned long>(mo.arb_transitions), static_cast<unsigned long>(mo.arb_illegal));
            GLOGI("motion", "census window_edits=%lu window_held=%lu glides=%lu glide_max_mm=%.2f",
                  static_cast<unsigned long>(mo.window_edits), static_cast<unsigned long>(mo.window_held),
                  static_cast<unsigned long>(mo.glides), double(mo.glide_max_mm));
            lastArb = arb;
            haveArb = true;
        }
        note_stack(0, census.stackFree);
        note_stack(1, valence::motionSteerStackFree());
        note_stack(2, mo.stack_free);
        note_stack(3, valence::patternStackFree());
        note_stack(4, uint32_t(uxTaskGetStackHighWaterMark(nullptr)));
        note_stack(5, valence::motorSwitchStackFree());
        note_stack(6, valence::boardIoStackFree());
        note_stack(7, valence::driveLinkStackFree());
        const valence::MotorSwitchStatus msw = valence::motorSwitchStatus();
        const valence::DriveLinkStatus drv = valence::driveLinkStatus();
        const valence::FanStatus fan = valence::fanStatus();
        printf("[flagship_p4] %lus  int_free=%u int_max=%u int_min=%u  psram_free=%u psram_max=%u  "
               "lp=%s  edges=%lu late=%lu catchup=%lu  wifi=%s rssi=%d drops=%lu ip=%s  "
               "hub=%s sess=%lu+%lup socks=%lu/%lu ws=%lu/%lu stream_late=%lu  "
               "mot=%s pos=%.3fmm steps=%+ld resid=%+ld intents=%lu/%lu stack=%lu "
               "faults=%lu stalls=%lu backstops=%lu clamps=%lu lapses=%lu fence=%lu pstalls=%lu lateplans=%lu refused=%lu "
               "hardstops=%lu  selfcheck=%s:%u/%u %s  msw=%s  drv=%s alm=%u rdy=%u  "
               "therm=%.1fC fan=%.0f%%/%.0frpm\n",
               static_cast<unsigned long>(n * 5),
               int_free, int_max, int_min, psram_free,
               unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)),
               lp_ok ? "running" : "down",
               static_cast<unsigned long>(ulp_g_edges),
               static_cast<unsigned long>(ulp_g_late),
               static_cast<unsigned long>(ulp_g_catchup),
               wifi_ok ? (g_got_ip ? "up" : "connecting") : "down",
               rssi, drops, g_ip,
               hub_ok ? "up" : "down",
               static_cast<unsigned long>(census.sessions),
               static_cast<unsigned long>(census.parked),
               static_cast<unsigned long>(census.wsSockets),
               static_cast<unsigned long>(census.uiSockets),
               static_cast<unsigned long>(census.wsFrames),
               static_cast<unsigned long>(census.wsDrops),
               static_cast<unsigned long>(census.lateSamples),
               mo.estop ? "estop" : (mo.busy ? "moving" : (mo.homed ? "idle" : "unhomed")),
               double(mo.position_mm),
               static_cast<long>(mo.steps),
               static_cast<long>(mo.residual_steps),
               static_cast<unsigned long>(mo.intents),
               static_cast<unsigned long>(mo.rejected),
               static_cast<unsigned long>(mo.stack_free),
               static_cast<unsigned long>(mo.emitter_faults),
               static_cast<unsigned long>(mo.stalls),
               static_cast<unsigned long>(mo.backstops),
               static_cast<unsigned long>(mo.wall_clamps),
               static_cast<unsigned long>(mo.lease_lapses),
               static_cast<unsigned long>(mo.fence_hits),
               static_cast<unsigned long>(mo.planner_stalls),
               static_cast<unsigned long>(mo.late_plans),
               static_cast<unsigned long>(mo.plans_refused),
               static_cast<unsigned long>(mo.hard_stops),
               sc.allowed ? "pass" : "held", unsigned(sc.failed), unsigned(sc.skipped), sc.first,
               valence::motorswitch::stateName(msw.state),
               drv.built ? valence::aim::linkStateName(drv.link.state) : "absent",
               unsigned(drv.alarm), unsigned(drv.ready),
               double(fan.celsius), double(fan.duty * 100.0f), double(fan.rpm));
    }
}
