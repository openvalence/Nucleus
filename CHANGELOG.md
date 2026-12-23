# Changelog

Newest first. Each entry has two parts: what you will notice, and what changed in the code. Release images are published as prereleases on the web flasher (https://openvalence.org/flash/); versions are the `FIRMWARE_VERSION` builds (`flagship_p4/src/hub/valence_config.h`), with `-p4hub` on release images and `-p4hub-bench` on bench images.

## 0.1.93 (2026-12-23)

### For users

- **Fixed patterns skipping strokes.** The machine started a stroke while it was still planning it, then sometimes refused the stroke as late and stopped where it was. The log showed "LATE PLAN REFUSED". This happened on the quick strokes of Teasing Pounding. Each stroke now starts a few milliseconds later, after its plan is ready, at the same length and speed.

### Technical

- `MotionArbiter::submitKnots()` starts a generator's stroke one reaction horizon from now, or at the newest knot when that is later and no more than 64 ms from now, at its full duration (val-g4qy). A generator's horizon covers the longer of the average solve and the last one, with no stream-lead cap. Bench P4 (solves 1.2 to 5.2 ms), Teasing Pounding, speed 20, sensation 100, 45 mm strokes, 15 s: 5 refusals logged before, 0 after. Test: `test_motion_arbiter`, solves of 0 to 10 ms.
- Neutrino's `--plan-delay-ms` books its delay as solve time (`MotionArbiter::notePlanCost()`), so the reaction horizon grows as it does on the board.

## 0.1.92 (2026-12-23)

### For users

- **The radio module no longer locks up when memory runs short.** Under heavy network traffic the machine sometimes had no free block of internal memory for incoming data. Wi-Fi and Bluetooth then stopped until a restart. The machine now uses its external memory for that data.
- **The machine notices a radio module that goes silent.** If the radio module stops answering while the machine is on a network, the machine brakes to rest, then restarts, about 30 seconds after the last answer. Before, it could show Wi-Fi as connected and stay unreachable until you restarted it. With an app connected, the watchdog can still reset the machine first, without the brake.
- **A new board opens setup at once.** Earlier release images carried a placeholder network, "your-ssid". A new board saved it as its first network, tried to join it for 60 seconds, then restarted into setup. If the saved list still shows "your-ssid", remove it: in Phosphor, open the Wi-Fi card and select Advanced.
- **A restart for the radio module no longer hangs.** When the radio module (Wi-Fi and Bluetooth) stops responding, the machine brakes to rest, then restarts. Before, that restart hung for about 5 seconds until the watchdog forced a reset.
- **The paired-device count is right after a restart.** The machine reported 0 paired devices after every restart until its list changed, so Phosphor showed the list as empty. A full list also looked empty, so its "BUSY" refusal of a new device had no visible cause. The saved list itself was not lost.
- **An unhomed machine moves only to home.** Jog, RETURN and override are refused with "not homed: home first" until a home cycle completes, and every start is unhomed. Phosphor grays those controls with "Home first". If the machine loses its home under override, override clears once motor power is back and PAUSE holds.
- **Bench images boot unhomed.** Home the bench machine after every boot, as a release machine. Before, a bench image reported itself homed at boot.
- **Streamed position samples play as one smooth pass.** In a 50 Hz test, speed peaked at over twice the sender's. A run of two or more samples now takes at least two sample periods, so the motion follows the sender's speed and runs about one sample period later.
- **A streamed stroke that slows down keeps slowing down.** Its speed could dip between two points, then rise again. A segment slower than both its neighbors still keeps its dip.
- **A firmware crash is kept for later.** The crash record is saved to flash and survives a restart. It needs one USB flash to add the storage for it; an update over the network keeps working without it.
- **A machine in config mode now sends its log.** A connected client gets the last 32 lines, the E-stop cause included. Phosphor does not show that log in setup yet.

### Technical

- `main.cpp` `hostedAlloc()` replaces esp_hosted's `_h_malloc_align`: internal RAM first, PSRAM when no internal block fits (val-fxcb). `sdio_read_task` (esp_hosted 2.12.13) clears the C6's interrupt before it asks for its receive buffer, so one refused buffer left it waiting for an interrupt that never comes. Bench P4, RPC flood plus network load, up to 4 minutes each: without the fallback 4 of 6 runs locked up (stock 2 of 3, this image with the fallback removed 2 of 3), with it 0 of 6, 4 of those on the PSRAM path. `CONFIG_ESP_HOSTED_MEMPOOL_PREFER_SPIRAM` also held (3 of 3) and is not used: it moves every buffer, and the steer's late ticks rose. FIRMWARE_VERSION 0.1.92.
- `linkmode::RadioWatch`: three RSSI reads in a row without an answer while joined call `hubRadioLinkLost()`. SDIO writes to a silent C6 still succeed, so esp_hosted reports no transport failure. A C6 that dies while no network is joined is not noticed. Bench P4: 3 of 4 lockups ended reset=software; the fourth, before the next change, reset=TASK-WDT. Test: `test_config_mode`.
- `refreshEndpoint()` looks the station's netif up until found, then keeps it. The lookup is a call to lwIP's task, which blocks for good once a dead C6 fills esp_hosted's send queue; the hub task made it once a second and starved the task watchdog before the radio watch could brake.
- `secrets.example.h`, the template every release image is built from, holds empty Wi-Fi strings, so `firstBootList()` returns an empty list and `decideBoot()` takes `config_policy` on the first boot (val-o9cd). Before, the placeholder pair passed `checkCredentials()`: `haveCredentials` was true, and the boot waited out `kJoinWindowMs`. The log line for an empty list reads "no valid saved network: add one in Phosphor". `test_valence_device` VD-NET-3 checks the template file itself.
- `rebootNow()` unregisters IDF's `esp_wifi_stop` shutdown hook when the C6 link is dead: `esp_restart()` ran it on the hub task, an RPC to the C6 whose reply timeout (`DEFAULT_RPC_RSP_TIMEOUT`, 5 s) equals the task watchdog's window; esp_hosted's own restart drops it the same way (val-fxcb). Bench P4, C6 held in reset at rest: reset=TASK-WDT without it, reset=software with it. FIRMWARE_VERSION 0.1.90.
- `valence.pin` 5b2514d -> e41b62e: the hub republishes `paired-devices-roster` (0x000D) when the ledger generation moved since the last publish, so the ledger `TrustStore` loads after construction reaches the retained STATE (Valence rfc-hgon; test M4B-50). No catalog bytes. FIRMWARE_VERSION 0.1.89.
- `isProvisioningEntry()` (`ValenceCatalog.h`) adds the log channel 0x0008, iff the full catalog declares it (val-qunh; Valence RFC-126, LANDED 93ce817). The entry is the full catalog's, byte for byte. Provisioning catalog 3,460 B -> 3,542 B (+82 B), etag `91af17263bd1d716` -> `2445f0032ef46900` (T11: catalog membership is wire bytes). The full catalog and its etag do not move. Test: `test_valence_device` VD-PROV-LOG.
- Unhomed admits only the home verb (val-6kgp; Valence RFC-127, LANDED 8ded5ac): `MotionArbiter::accept()` refuses every source while unhomed, Manual included; `returnToPause()` answers `ReturnStart::unhomed`; the planner drops override while unhomed with the power gate open. `ValenceDevice` refuses the jog (0x3100), override and RETURN `NOT_HOMED` 0x0401, detail `not homed: home first`. Tests: `test_motion_arbiter`, `test_arbiter_table`, `test_valence_device` VD-UNHOMED.
- The bench profile's boot-time `forceHome(0)` and its "bench: homed at boot" line leave `MotionTask::begin()` (`ValenceMotion.cpp`), reversing val-mvw4 (operator 2026-11-30): the bench drives a real motor and rail. Motorless testing issues force_home (op 2) once per boot. The same change rides `feat/steps-per-mm` (6ccfbff) and lands here ahead of it.
- `kinetic.pin` 200ea5c -> bcc612b: a sample run's chase takes at least two of its mean sample periods, never past the newest sample's time, and launches at once (kin-41e; a 0.8 Hz 35 mm sine at 50 Hz peaks 175 mm/s against 395 before, lag 19 -> 38 ms); a window past one run's passes renders a passed knot's followers once (kin-4eco, worst garbage solve about halved); the oscillator stage is sine only (kin-itch). Fingerprint unchanged.
- `valence.pin` 1bb7b35 -> 5b2514d: RFC-124 draft, RFC-125 roles, RFC-126, RFC-127; `registry_constants.hpp` changes comments and role constants only, no catalog bytes.
- Core dump to flash (val-uopp): a 64 KB `coredump` partition at 0x820000 and `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH` (ELF). The partition table arrives only by a USB flash on COM15; an image on the old table logs "No core dump partition found!" and runs.

## 0.1.87 (2026-12-01)

### For users

- **Fewer pauses in streamed motion.** The machine sometimes refused a new plan that matched the motion in flight, then braked to a stop. The new plan now joins the motion in flight.
- **The machine brakes before it restarts for the radio module.** When the radio module (Wi-Fi and Bluetooth) stops responding, the machine pauses motion, brakes to rest in at most 2 seconds, then restarts. Connected apps get no restart notice first. Before, it restarted at once, in the middle of a stroke. The E-stop does not latch. The log lines read "radio module not responding".
- **The catalog does not change.** Phosphor keeps its cached copy.

### Technical

- `MotionArbiter::fillStrip()` starts a refill at the clock after the solve rounded up onto the 1 ms grid of the strip in flight; `steerTick()` keeps the strip in flight until a newer strip of the same generation and replan reaches its t0; `handover()` accepts a connector of zero length (`Profile::point()` n == 0 for an exact zero gap). Off the grid, the handover read the old strip's chord between entries, off the plan by up to a dt^2 / 8, as a late plan, and refused it at tight ceilings (bd val-ya6n). `test_motion_arbiter` gains two cases, a refill off the grid and a 60 Hz stream off the grid, which fail without the fix (90 late plans, 6 refused; accel 122,213 against 105,100 mm/s^2, jerk 5.1e7 against 2.12e7 mm/s^3). `motion-control.md` states the grid.
- `CONFIG_ESP_HOSTED_TRANSPORT_RESTART_ON_FAILURE=n`. `main.cpp` registers `ESP_HOSTED_EVENT_TRANSPORT_FAILURE`, which calls `hubRadioLinkLost()`: an atomic flag, set on esp_hosted's event task and read by the hub task (T5). `ValenceDevice::beginRadioReboot()` pauses motion and takes the HOME hold's brake (`kRebootBrakeMs`, 2000 ms), then `rebootNow()` skips the WebSocket and BLE GOODBYEs, whose sends can block on the dead link. No ESTOP (bd val-fxcb; the C6 slave image is the lead cause, val-9u0.1).
- `tools/ota.py` judges a deploy by the slot change, so a redeploy at the same version counts; a lost upload reply is unknown, and the slot check decides.
- FIRMWARE_VERSION 0.1.87; no catalog string changed.

## 0.1.86 (2026-11-02)

### For users

- **Some Phosphor labels read as words again.** The fields read "Curve smoothness", "Forced-home stroke length", "Row 0 signal" to "Row 6 signal", "Secured rows", "Saved rows" and "Slot 0 signal" to "Slot 3 signal". The 0.1.85 release images predate this fix, so 0.1.86 is the first release image with it.
- **The motor power refusal names the cause once.** A move refused after a hardware kill reads "motor power off: tripped by a hardware kill" (was "motor power off: motor power trip"). The motor switch fault lines in the log use the same words. A log filter or script that matches "motor power trip" in those lines needs the new words.
- **The motor power refusal in the log is two lines.** The first line names the refused action and the switch state. The second line names the last motor switch fault. Before, the line was cut at 103 characters and lost the end of the fault name.
- **Phosphor fetches the machine's catalog again once after an update from a 0.1.85 release image.** The new descriptions are part of the catalog, so its version tag changes.

### Technical

- **A build of its own for 45d4d42.** The 0.1.85 release images were built from fa2ef94; 45d4d42 (catalog descs, the restored labels, the etag move) landed after them at the same FIRMWARE_VERSION. 0.1.86 carries both, so one version names one build.
- `MotorSwitch.h faultName(Fault::en_node)` reads "tripped by a hardware kill" (26 B), in the words of `refusalName(Refusal::en_node)`. The INTERLOCK NACK detail is "motor power off: tripped by a hardware kill" (43 B, under the 48 B limit); the FAULTED and latching-ESTOP log lines take the same name. The four "motor power trip:" board monitor lines stay: they name the trip event.
- `ValenceDevice::refuseUnpowered` logs two lines, each rate-limited: "%s refused INTERLOCK: motor power is off (switch %s)" and "%s refused: last motor switch fault: %s". The old single line measured 109 B at its worst ("advanced start", precharging, "MOTOR_V+ lost while on"), past geiger's 103; the new lines measure 73 and 75 B at their worst, 90 and 92 B with the limiter's "(suppressed 999)" suffix.
- `test_valence_device` VD-02 asserts the hardware-kill detail and its length.
- FIRMWARE_VERSION 0.1.86; no catalog string changed since 45d4d42; helper firmware stays v5.

## 0.1.85 (2026-11-02)

### For users

- **Motor power words replace "EN node".** The motor switch lines read "trip line" for the voltage on the line that cuts motor power. The fault and the matching refusal read "motor power trip" and "a hardware kill holds motor power tripped". A log filter or script that matches "EN node" needs the new words.
- **Some Phosphor labels read as words again.** A field without a standard label takes its label from the start of its description. Some showed their raw names or a piece of their description. Now they read "Curve smoothness" (was Smoothness), "Forced-home stroke length" (was Stroke), "Row 0 signal" to "Row 6 signal" (was Rssi0 to Rssi6) and "Secured rows" and "Saved rows" (was "Bit i"). The saved Wi-Fi networks read "Slot 0 signal" to "Slot 3 signal" (was "-128 not heard").
- **Phosphor fetches the machine's catalog again once after this update.** The descriptions are part of the catalog, so its version tag changes.

### Technical

- `MotorSwitch.h` `faultName(Fault::en_node)` and `refusalName(Refusal::en_node)`; the fault name also reaches the INTERLOCK NACK detail (33 B, under the 48 B limit), the refusal name only log lines; four `ValenceMotorSwitch.cpp` log lines (readings, enable refused, pre-charge started, ready), each under 103 bytes with realistic values. Code identifiers (`en_node`, `en_node_v`, `BOARD_GPIO_EN_NODE`) stay; Neutrino shares the header. No test or parser matched the old text.
- Catalog descs (`ValenceCatalog.h`): a role-less field's opening clause is its Phosphor label (`format.js descLabel`, 2 to 3 words, at most 30 characters; `strings.md` interim rule until a per-field label RFC lands). Restored: kinetic-planner smoothness, the home intent's stroke, visible-networks rssi0-6, secured and saved; networks rssi0-3 now name their slot. `tools/kinetic-lab/lab.js` mirrors the smoothness desc.
- FIRMWARE_VERSION 0.1.85; the catalog etag moves (T11: desc bytes changed); helper firmware stays v5.

## 0.1.84 (2026-11-01)

### For users

- **Long log lines no longer lose their ends.** The machine keeps the first 103 characters of each log line. About 25 lines are shorter now or split in two, so the next step and the readings at the end stay visible.
- **One name per thing in log lines and refusals.** "max travel" replaces "rail limit" and "max_rail" (Phosphor labels the setting Max travel), "motor power trip" replaces "EN node trip", "Wi-Fi join" replaces "wifi join", and "J7 thermistor" replaces THERM. Two window lines say "is past max travel" (was "lies past rail limit"). A log filter or script that matches the old words needs the new ones.
- **The catalog does not change.** Phosphor keeps its cached copy.

### Technical

- **The 103-byte message limit** (`kMsgBytes`, `lib/geiger`), now a rule in `.claude/rules/strings.md`. Split into two calls: the helper's rest-current home refusal, update gave-up, legacy helper, update ready, update stopped, update failed, never-heard and link-lost lines, the stray TRIP anomaly, the census (`BarnacleLink.cpp`); PAIR hold demote (`ValenceDevice.cpp`); STREAM ARRIVALS and LATE PLAN REFUSED (`MotionArbiter.cpp`); motor switch FAULTED (`ValenceMotorSwitch.cpp`); the PD contract line (`ValencePdSource.cpp`); the archive boot line (`ValenceDiag.cpp`); the OTA routes line (`ValenceOta.cpp`); the board I/O task start failure (`ValenceBoardIo.cpp`). Shortened in place: helper update started, TRIP disagreement, helper lost during a home cycle, the motion stream lead-cap line, LATE PLAN, the motor alarm at power-on (was DRV_ALM asserted), HOME hold not taken, CONFIG MODE (gesture). Lengths measured with realistic values; a `%s` at its longest source string.
- **Names:** the window NACK detail reads "window past max travel" (22 B); the setup-field list says "max travel" (`StoredState.h kSetupFieldNames`). `ValenceProvisioning` log text says Wi-Fi and WebSocket; the `wifi` tag and `wifi=` keys stay.
- **Not changed:** "override latched: return first" (Valence `hub_impl.hpp` and this firmware): the rewrite "override on" reads no better beside "e-stop latched", so `valence.pin` stays. The three ceiling-override descs stay: their opening clause is Phosphor's label (`format.js descLabel`) and the catalog has no per-field label key (an RFC).
- **References updated:** `test_valence_device` (the homed and window log lines, the window detail), `test_serial_provisioning` (the join line).
- FIRMWARE_VERSION 0.1.84; the catalog etag does not move (no catalog string changed); helper firmware stays v5.

## 0.1.83 (2026-11-01)

### For users

- **Log lines, refusals and setting descriptions use plain words.** About 220 messages name things the way you see them: the motor instead of the drive or servo, the carriage instead of the emitter, a Wi-Fi join instead of `wifi_join`. Every number, unit and next step stays. A log filter or script that matches the old words needs the new ones.
- **Phosphor fetches the machine's catalog again once after this update.** The setting descriptions are part of the catalog, so the catalog's version tag changes.
- **A few Phosphor labels change.** A field without a standard label takes its label from the start of its description: "Requested position" (was "Asked position"), "Oscillations per second" (was "Cycles a second"), "Motion plans computed", "Motor ramp".

### Technical

- **String pass, the operator-approved sweep** (2026-11-01, `.claude/rules/strings.md`): 218 Nucleus rows applied. By kind: 48 catalog `desc` strings (`ValenceCatalog.h`), 130 `GLOG*` lines, 14 boot `printf` lines (`main.cpp`), 13 NACK `detail` strings, 6 HTTP reasons (`ValenceOta.cpp`, status lines unchanged), 5 `snprintf` reasons (self-check rows, the not-a-number detail), 2 `failBoot` labels (`ValencePdSource.cpp`). Format specifiers keep their count and order.
- **T11: the catalog etag moves on purpose.** The `desc` strings are wire bytes; no test or tool pins the firmware catalog's etag.
- **Valence 1bb7b35:** the trial-op refusal reads "use commit or revert" (`hub_impl.hpp` and its `localhub.js` mirror); `valence.pin` 4127e70 -> 1bb7b35.
- **References updated:** `test_valence_device` (the window, preset and home-sensor details, the homed and window log lines), `test_serial_provisioning` (the join log line), `test_barnacle_link`, `test_pd_source`, the `test_crash_ring` fixture, the `tools/kinetic-lab/lab.js` titles, and Neutrino's `SimMotorSwitch.cpp` copies of the motor power ON and pre-charge lines.
- **Skipped (9 rows):** the three ceiling-override descs ("Jerk ceiling override, 0 for automatic" and its speed and acceleration twins): their leading clause is Phosphor's label (`format.js descLabel`), and the verb-first rewrite would drop it to the wire name. "override latched: return first": Valence `hub_impl.hpp` sends the same text for the same INTERLOCK, and the two stay one text. "THERM reads %.1f C": the writer was unsure which sensor THERM names. Four lines that the rewrite pushes past geiger's 103-byte message (`kMsgBytes`), which would cut their last facts: the helper lost during a home cycle, the board I/O task start failure, DRV_ALM asserted at power-up, and motor switch FAULTED. `PdSource.h describe()` takes the log line's wording ("no PD daughterboard at 0x21 (no reply): DC input"), because two rows edited it differently.
- FIRMWARE_VERSION 0.1.83; helper firmware stays v5.

## 0.1.82 (2026-11-01)

### For users

- **Barnacle: the machine keeps the R+D board's helper firmware up to date.** The barnacle image carries helper firmware v5 and installs it over the J8 link by itself, in about 40 s (an estimate, not yet measured). The new helper firmware runs on trial until the machine confirms it; without that confirmation the helper goes back to its old firmware by itself within 30 s. After this, the R+D board needs USB only for recovery.
- **The helper update starts whenever no motion runs, and starting it unhomes the machine.** The E-stop no longer has to be latched first. The log says "the machine is unhomed, so home it again once the update finishes". Motion that starts during the transfer stops the update, the helper keeps its old firmware, and the update starts over once motion stops. A few seconds after the helper restarts it measures its 0 A reading with the machine at rest, and homing works again.
- **Flash helper firmware v5 once over USB.** Helper firmware v4 cannot take updates over J8. Disconnect the wires from J8, flash `barnacle-shim` 0.1.82 over the R+D board's USB-C, reconnect the wires, then flash `nucleus-p4b` 0.1.82. Until then the machine logs that the helper cannot take updates and works as before.
- **A firmware update now also waits for homing and a return to the paused position to finish.** Before, the machine accepted an update during either.

### Technical

- **The helper update** (val-omh3.7, commit 125a3a4, merged 0d02ea4). `lib/barnacle_link`: a frozen update layer (version byte `kUpdateVersion` 0xF0; ident, update_ack, update_begin/data/end/abort/keep; 240-byte chunks with a u16 index and the frame's CRC-16, per-chunk ack and resend; `kVersion` stays 1). `barnacle_update.hpp`: the P4's `UpdateSender`, the helper's `UpdateReceiver` and `TrialGate`, each an explicit enum and transition table, stop-and-wait. `barnacle_shim` v5 (`kShimVersion` 5) writes its spare OTA slot, `esp_ota_end()` checks the image against its appended SHA-256, and it restarts on trial; only the P4's KEEP keeps it, `kTrialMs` (30 s) unkept reverts it, and a hung image resets into the previous one under the task watchdog. `flagship_p4_barnacle` only: `shim_image.py` builds `../barnacle_shim`, checks the image and embeds it (never committed); `BarnacleLink.cpp` runs the sender on the DriveLnk task, no PAIR press. Gate: the pioarduino 55.03.39 core ships `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` and its esp32dev bootloader writes otadata ABORTED and PENDING_VERIFY (objdump). Transfer time is an estimate (about 40 s); not yet run on barnacle hardware.
- **The update's start unhomes; motor power no longer gates it** (operator ruling 2026-11-01). `BarnacleLink.h helperUpdateRefusal(motionRuns, p4UpdateInFlight)`: refused only while `motionRuns()` or `otaInFlight()`; its motion words are `OtaArm.h motionRefusal()`, the motion half of `idleRefusal()`, which is unchanged for the P4's own OTA. Sender table: `waiting x idle -> beginning` acts `SendAct::start` (was `begin`); a resent BEGIN stays `begin`. On `start` the glue calls `motionUnhome()` before BEGIN leaves: `MotionArbiter::unhome()`, the power-loss unhome (`setMotorPowered()`'s body, factored out: clear the queued return, park the emitter, drop homed), one log line. Motion mid-transfer still aborts with ABORT.
- **The helper's 0 A zero after its restart.** `modeFor()` gains `zeroOwed` (the helper reads no current and no motion runs): idle with the gate open, so a helper that restarts after its update takes `CurrentZero` at rest instead of leaving every home refused until the next E-stop latch. A running sample still discards the zero's window.
- **OTA idle rule** (commit 99315c7): `ValenceOta.cpp idleRefusalNow()` reads `motionRuns()` (busy, homing, returning, a step in flight), the definition the helper update and the WiFi scan use; it was `busy || step_q8 != 0`.
- **Tests.** `test_barnacle_update` (37): every start cell is `waiting x idle` and every `begin` is a resend; a lost BEGIN is resent as `begin` with one `start`; each attempt after an abort starts again; `start` and `begin` encode the same frame. `test_barnacle_link` (43): the update gate (motion or the P4's update refuses, power never does), `modeFor()` with `zeroOwed`, a zero taken in that idle. `test_ota_arm` OA-9: `motionRefusal()`.
- FIRMWARE_VERSION 0.1.82; helper firmware stays v5.

## 0.1.81 (2026-11-01)

### For users

- **An update for another board is refused before anything is written.** A Flagship image sent to a barnacle (or a barnacle image to a Flagship) used to install, boot with the wrong pins and read the wrong PAIR button, so only USB could bring it back. The machine now reads the image's board from its first bytes and answers "image is for the barnacle, this machine is a Flagship" (or the reverse); both slots stay as they were. A bench image is a Flagship image.
- **Images built before 0.1.81 no longer install over the network.** They name no board, so the machine answers "image names no board (an older build): flash it over USB". Going back to 0.1.80 or earlier is a USB flash.
- **The PAIR press is spent even when the image is refused:** press again for the next try.
- Phosphor shows each image's board ("Flagship image", "Barnacle image") and says before asking for PAIR when the machine will refuse it.

### Technical

- val-3yls, commit e62cf4c (merged c1046be): `esp_app_desc.version` is `<product>/<git label>` (`nucleus-p4`, `nucleus-p4b`), set in `flagship_p4/CMakeLists.txt` from the env's Kconfig overlay; `ValenceOta.cpp` refuses to build when the sdkconfig names another board. `POST /ota` reads the first 288 B and `OtaArm.h imageFit()` decides before `esp_ota_begin`: 409 for another board or none, 400 for a body that is not an app image (before, that 400 came after the spare slot was erased). `/diag` `git=` carries the product. Suite `test_ota_arm` OA-13..OA-16.
- The first image with the gate must arrive the old way (0.1.80 accepts any image); from then on, every network update is checked.

## 0.1.80 (2026-10-31)

### For users

- **Flagship: the board monitor no longer cuts the input stage at every boot.** Its cut line now starts low and goes high only on a cut: input over 40 V for 10 ms, the shunt past 125 C for 100 ms with no regen, or a commanded cut. Levels are not final.
- **Flagship: motor voltage lost while the motor switch is on is a fault.** MOTOR_V+ under about 16.4 V latches ESTOP like the switch's other local faults (motion-control.md). A sag the drive still runs on never reaches it.
- **Flagship: a USB-only boot no longer drives the LED** while +5V reads more than 0.5 V under +5V_SYS.
- Barnacle and bench: no intended change; `nucleus-p4b` 0.1.79 stands for the barnacle.

### Technical

- The 2026-10-30 Flagship review's firmware fixes (B7, M5, M6, the LED gate, minors), commit 1116bb6: `flagship_ch32v003` PC5 is MON_CUT (low, push-pull, before anything else), PD0 MSW_FLT_T floating; SV_F_MSW_OT; STATUS 37 -> 39 B, SV_LINK_VERSION 2. P4: `boardMonitorWrite()`/`boardMonitorCommand()`, CLEAR_LATCHED in every enable's re-arm, the monitor's faults named on an en_node fault; `Fault::motor_v`; the regen-clamp self-check row may stay SKIPPED until val-091.76; ACC_IO5 -1; PIN_SPARE_A/B removed.
- Not yet run on a Flagship. Bench OTA 2026-10-31 is the first run of these shared paths on silicon.

## 0.1.79 (2026-10-30)

### For users

- **Homing finds the rail whatever max_rail says.** On 0.1.78 a max_rail of 10 mm limited the home's search to 40 mm, so homing failed ("no stall across max_rail") on any longer rail. Each run toward an end now searches up to 2000 mm, the longest rail the machine accepts, and a completed home measures the rail and stores it as max_rail. A search that finds no end fails "no stall within the rail ceiling" after backing off to where it started. At the default 40 mm/s a home that finds nothing can take up to about 107 s.
- **Barnacle: a current spike while running no longer latches ESTOP.** The ruling: an ESTOP comes only from your hand (the client's e-stop, the E-stop button, the HOME hold) or from the Flagship board monitor's critical failure. On the barnacle that now holds; the Flagship's other sources (drive alarm, motor switch faults) await a ruling each. The R+D board's current trip is armed only while homing; a TRIP at any other time writes one "ANOMALY: TRIP while running" line to the log and nothing stops. If the helper goes silent during a home, the home fails and says why ("the R+D board's helper went silent ... check the J8 link, then home again") instead of latching ESTOP.
- **A start refused for setup names what is missing.** "not commissioned (setup fields written 0xb3 of 0xff)" becomes "set in Setup: jog speed, jog accel, input jerk", in the client's refusal and in the log. A completed home already counts as writing max_rail; the field case was missing those three Setup fields, not the rail.
- **The servo setup script's save survives a power cycle.** `tools/aim/aim_program.py` saves the way the site's servo setup tool now does; power-cycle the drive after it, then run it with `--verify`.
- Flash `nucleus-p4b` 0.1.79 (the app image at 0x20000 keeps saved Wi-Fi). The barnacle shim is unchanged: `barnacle-shim` 0.1.78 (helper shim v4) stands.

### Technical

- **kinetic.pin -> aedc319** (Kinetic main: perf/solve-cost, kin-1h7q, kin-4eco; operator 2026-10-30, trim bisection stays 16 steps). Compiled paths changed: `handles.hpp`, `solver.hpp`, `tests/test_kinetic2.cpp`, `tests/test_kinetic2_handles.cpp`. The render fits a piece against the ceilings its corner ramps' room tightens, decides an unfixable piece by its mean-speed and bang-bang acceleration bounds, takes the strict tier's first legal quarter, and carries a passed knot's render into the next run. Corpus worst windows on the P4: d903131 39 ms, 038faf0 42, corpus64 36, on-own 30 (bar 32). `KINETIC2_FINGERPRINT` 0xb43b8ddce5ab576b -> 0x407e61e0916f001f; `kinetic_trace.json` re-recorded (137 lines), kinetic.wasm bit-identical over 60000 samples; no `.tbss`.
- **The home search is bounded by the physical ceiling** (val-m2tk). `MAX_RAIL_MM` 2000 (`valence_config.h`, static_asserted against `ceiling::rail_mm`); `kHomeSearchRailMm` = it. The carriage is declared at the farthest stop the search admits, the far approach reaches the rest of `kHomeSearchRailMm` past the max_rail frame's far stop (`homePast()`), the seek fence spans the whole search (mirrored under the flip), and the deadline is `homeCycleS(kHomeSearchRailMm)` + 2 s (106.7 s at 40 mm/s). Positions keep the max_rail frame until the far datum measures the rail. The 0.1.77 trip, the reverse on every stall and the unload are unchanged.
- **ESTOP is only the operator's hand or the board monitor's critical failure** (val-4fgu, `motion-control.md`). Barnacle: `kRunTripMa` 0, so running and idle send a disabled trip (the helper's `TripDetector` treats 0 as off; the shim's pre-command default is unchanged and acts on nothing); `StrayTripWatch` logs a TRIP outside homing as a Warn ANOMALY line; `driveAlarmTake()` is always false. `HomeSense::lost()` (default nullptr; `TripHomeSense` returns a reason while the helper reading is stale) makes `homeStep()` unload a sensed leg, or let a counted leg end, then fail the cycle unhomed. The audit of every other ESTOP source (DRV_ALM, the motor switch's FLT, inrush and precharge faults) is on val-4fgu for the operator's ruling; none changed.
- **Commissioning** (`StoredState.h` `missingSetupFields()`, `ValenceDevice::startRefusal()`). The INTERLOCK NACK detail names the owed fields in key order inside 48 bytes ("set in Setup: window min, window max, +6 more" when all are owed); the log line names them inside geiger's 103 characters. Confirmed: a completed home writes max_rail through config-set key 8's writer, which marks bit 0x80.
- **AIM save** (val-7z2b, `tools/aim/aim_program.py`): 0x00=1, 0x01=0, three passes of [values, 0x14=1, 200 ms with no bus traffic], 0x01=1, no 0x00=506 release; the 0x14 poll for 2 is gone.
- **Tests.** `test_motion_arbiter`: max_rail 10 measures a 292.1 mm rail, plain and flipped; a lost sense fails the cycle unhomed with its reason and never ESTOP (mid-approach and mid-backoff); the no-stall, far-leg, deadline and fence cases move to the ceiling. `test_barnacle_link`: a 30000 mA spike in running and idle never asserts TRIP under the sent threshold; the stray-trip watch. `test_stored_state` and `test_valence_device` VD-HOME-7: the owed fields named, the home marks 0x80.

## 0.1.78 (2026-10-30)

### For users

- **Barnacle: the R+D board's S2 button works.** The helper read S2 as pressed when IO23 went low, with the pull-up on; S2 drives IO23 high, so no press ever reached the machine (no PAIR line in the log, no pairing window). The helper now reads IO23 the way the stock OSSM firmware does: pull-down on, pressed when high. Flash `barnacle-shim` 0.1.78 (helper shim v4); the Stamp-P4 needs nothing new.

### Technical

- **S2 polarity** (barnacle_shim/src/main.cpp). `pinMode(kPinButton, INPUT_PULLDOWN)`, `kFlagButton` when `digitalRead(kPinButton) == HIGH`. Evidence: researchanddesire/OSSM `software/firmware/src/services/board.cpp` sets `pinMode(Pins::Wifi::resetPin, INPUT_PULLDOWN)` on IO23 (`Pins.h`), the operator's reading that the R+D header inputs are pulled down, and the field: no PAIR gesture in 385 s of presses while the idle level read released (a pull-up on an active-high button reads released at rest too, so the boot log could not tell the two apart). `kShimVersion` 4. FIRMWARE_VERSION 0.1.78; the P4 image is unchanged apart from the version string.

## 0.1.77 (2026-10-29)

### For users

- **Barnacle: homing no longer stops in the middle of the rail, and a failed home never leaves the motor pushing into an end.** On 0.1.76 the helper called a stall when three single current readings in a row (0.45 ms) passed 1 A on its provisional scale. That is smaller than the R+D board's reading noise, so the fast approach "found" an end mid-rail; the slow re-touch then found nothing and the home failed ("no stall on the slow re-touch"), after moving the carriage back and forth a few centimeters. A home that then ran into a real end it did not detect left the motor pushing against it at full output. The helper now uses the stock OSSM firmware's stall detector for this board: the average of 50 readings (7.5 ms) against 6 % of the sensor's range, about 3 A on the provisional scale, measured from the current at rest just before each home. The approach and the re-touch speed up gently (1000 mm/s², as the stock firmware does) instead of jumping to speed, and every stall reverses at once. A home that fails after running toward an end first backs the motor off to where that run started, then reports the failure. The home speed stays 40 mm/s. Flash both images: `nucleus-p4b` 0.1.77 and `barnacle-shim` 0.1.77 (helper shim v3).

### Technical

- **The home trip is the stock OSSM firmware's** (val-quxy). Reference: researchanddesire/OSSM `software/firmware` `Config.h` `sensorlessCurrentLimit` 6.0, `motor.cpp` `getCurrent()` (the mean of 50 `analogRead`s on IO36 minus the offset) and `zeroCurrent()` (a 1000-read mean at every home start), `homing.cpp` (polls every 10 ms, trips on one mean over the limit). `barnacle_link.hpp`: `kDefaultHomeTripMa` 2970 (1000 before) is 6 % of 4096 counts at the same 12 dB attenuation, 198 mV at the pin under the ASSUMED 3300 mV full scale (ESP32 line fitting at the nominal 1100 mV Vref; eFuse Vref 1000..1200 mV, so +-9 %), 297 mV at the sensor through the 10k over 20k divider, 2970 mA at the provisional 100 mV/A (`kRefHomeTripPinMv`; the shim static_asserts the chain against its slope and divider). In `Mode::homing` the detector judges `kHomeAverageSamples` (50, 7.5 ms) running mean (`Boxcar`, `tripInput()`), still `kTripOnSamples` (3) inputs on and `kTripOffSamples` under half to release; running and idle keep the raw sample, since the 8000 mA run trip is 533 mV at the pin, about three times the per-sample noise. Mechanism of the field's failure: 1000 mA is 67 mV at the pin against +-180 mV of per-sample noise, so three raw samples over it came within milliseconds of moving. `kShimVersion` 3.
- **The rest offset** (val-quxy). The P4 keeps `HelperReading::rest_ma`, the mean of the last `kRestFrames` (64, 128 ms, about 850 helper samples) status currents; `TripHomeSense::probe()` checks it with `restCurrentSane()` (it read one 2 ms status before) and the command frame's home trip becomes `homeTripFrom(kHomeTripMa, rest)`, the trip measured from the rest, as the reference's per-home zero makes it. Done on the P4 because the helper's `CurrentZero` counts only `Mode::idle`, and the gate is `running` at every home start; the boot zero's rules are unchanged. Logged: "home trip N mA: 2970 over a R mA rest".
- **Home sense latency** (val-quxy). `kHomeTripDetectUs` = 150 us x (50 + 3 - 1) = 7800 us for a step at the trip (a harder stall trips sooner); on the barnacle `kStallDetectUs` is it, so `kHomeSenseLatencyUs` is 7900 us there (550 us on the Flagship, unchanged). Overrun past contact at 40 mm/s: 0.32 mm, inside half the 5 mm safety margin (static_asserted). The re-touch datum moves back 0.079 mm at 10 mm/s; a harder stall reads it up to 0.074 mm early.
- **Sensed legs ramp; legs off a stop do not** (val-quxy, both boards). `kHomeAccelMmS2` 1000 (the reference's `setAcceleration(1000_mm)`) replaces `kHomeRampMs` (0): the home approach and both re-touches ramp from rest; the backoffs, the far approach and the unload step to their speed so the drive unloads at once. `homeCycleS()` adds half the ramp time for the three ramped legs. A detected stall still parks the emitter in the interrupt (a step to zero, not a brake): the stop has already stopped the carriage, and a braked command would run further past it.
- **Nothing leaves the drive pushing** (val-quxy, both boards). `ArbEvent::HomeUnload`, legal from HomeApproach and HomeTouch into HomeClear: a sensed leg that fails with no stall across its search, by timeout, or on a short rail at the far stall first runs a counted leg back to where its sense armed (a point it passed with the line LOW), then fails with the same reason; its own deadline is its distance at the home speed plus `kHomeTimeoutMarginUs`. Mechanism: the drive closes every step it was sent, so a search that ran past an undetected stop ended with up to the rest of the search as following error, pushed at the drive's output limit until a command came back. HomeTouch x HomeFail is no longer a legal cell (every re-touch failure unloads). The far approach, which starts pressed on the home stop, now fails "still on the home stop a safety margin after leaving it" when the line has not fallen within `kHomeSafetyMarginMm`: it used to run its whole search unarmed, into the far stop, with the stall sense off.
- **DEFAULT_HOME_SPEED_MM_S stays 40.** The carriage and rotor carry about 1 to 2 mJ at 40 mm/s (0.6 mJ at 25); the cause was the trip and the push, not the speed.
- **Tests.** `test_barnacle_link`: the reference conversion; +-180 mV of pin noise per sample for 10 s never trips the home chain, while the old raw 1000 mA trip fires within 150 ms; a step exactly at the trip trips in `kHomeTripDetectUs`, and 1.25 times it under that noise within it (50 runs); a burst of 2.5 times the trip for 2 ms every 100 ms under noise for 10 s never trips the home chain (the raw sample trips on it); `tripInput()`, `Boxcar`, `homeTripFrom()`. `test_motion_arbiter`: stall at the end, the plan reverses within two 1 ms ticks at the full leg speed at all four stalls; a re-touch whose sense went deaf runs 10 mm past the stop, then unloads to where it armed, off the stop; the approach ramps at 1000 mm/s² then holds the home speed; failures land where their unload ends. `test_arbiter_table`: the unload column, the far approach's new failure, every legal cell reached.

## 0.1.76 (2026-10-29)

### For users

- **Barnacle: the motor no longer reads about 6 A at rest, and a home can no longer stall where it stands.** On 0.1.75 the helper measured the current sensor's zero in its first moments after power-on, while the R+D board's 5 V supply was still held low by the Stamp-P4 starting up, so the motor read 5.8 to 6.1 A at rest ("power-monitor PASS ... 5765 mA provisional"). That is over the 1 A home trip: a home would have stopped at once and taken the spot it started from as the end of travel. The helper now waits 2 s after power-on, then needs 2 s of steady readings in the sensor's working range before it takes the zero, about 4 s in all. The machine holds motor power off until then (up to 8 s; the self-check fails "no current: no ADC or 0 A zero" past that, and power-cycling with the motor still is the fix), and it refuses a home whenever the motor reads half the home trip or more before moving. Flash both images: `nucleus-p4b` 0.1.76 and `barnacle-shim` 0.1.76 (helper shim v2, unchanged).

### Technical

- **The current zero waits out the rail** (val-hjf7). `barnacle::CurrentZero` (`lib/barnacle_link`): the first `kZeroSettleSamples` (2000 ms of samples) never count; windows are `kZeroSamples` 1024 samples (153.6 ms); the zero is the mean of `kZeroAgreeWindows` (13, about 2 s) consecutive in-band windows whose means lie within `kZeroAgreeMv` (20 mV) of each other, a window that breaks the band starting the next run; a non-idle sample or a window past `kZeroSpreadMaxMv` (400 mV) ends the run too. The sane band is now the CH701's 5 V operating range at the sensor, `kZeroMinMv`..`kZeroMaxMv` 2250..2750 mV (VCC 4.5 to 5.5 V over 2; 1400 before). Mechanism: U6 is ratiometric (zero = VCC/2, datasheet QVO ratiometry coefficient 1) on the R+D 5 V rail, a 0.6 A LMR14006 buck that also feeds the Stamp-P4 and C6; the field's settled 0 A is about 2510 mV, and 0.1.75's 38.4 ms window, taken as the helper booted, averaged about 1925 mV, half a 3.86 V rail, which its 400 mV spread let through as steady. The CH701's power-on time is 62 us typical, so the settle is for the rail: its recovery from the P4's boot draw is not on record, assumed within 1 s and doubled; the band and the agreement hold however long it takes. Still once per helper boot and only in `Mode::idle`. Limit: the zero follows the rail only while it is taken; a later sag of dV reads -dV/2 at the sensor (a real current under-read by 5 A per volt of sag at the provisional 100 mV/A), and nothing on the R+D board reads the 5 V rail, so no correction is made (ANA1 or ANA2 on the RJ45 port through a divider would be the hardware for one).
- **The P4 waits for the zero before the gate** (val-hjf7). `helperAwaitZero()` (`BarnacleLink.h`), called by the self-check's helper row: blocks the main task until the helper reports a current, at most `kHelperZeroWaitMs` (8000 ms; `kPairAtBootWaitMs` with no frame at all). The helper zeroes only in idle, and the open gate is `Mode::running` for the rest of the boot, so a gate opened first would leave the boot with no zero. `describeHelper()` fails the row on no current ("no current: no ADC or 0 A zero"; 0.1.75 passed it as -32768 mA), keeping the motor volts. A helper restart after the gate opened still has no zero until a reboot, as on 0.1.75.
- **A home refuses a wrong zero** (val-hjf7). `barnacle::restCurrentSane()`: a current at half the home trip or more (or none) before the home moves refuses it in `TripHomeSense::probe()`, logged with the reading and "power-cycle the R+D board with the motor still". At home start the mode is `running` (run threshold 8000 mA), so 0.1.75's 5765 mA at rest passed the probe and then tripped the instant the cycle switched to the 1000 mA home threshold. The check also covers a zero drifted after boot (the CH701's offset is 10 to 15 mV over -40 to 150 C; the field crept about 15 mV in a minute).
- **Tests.** `test_barnacle_link`: the field's 1925 mV is refused for any length and 2510 then zeroes; a 0 to 2.5 V ramp over 0.5 s with +-180 mV uniform noise zeroes within 20 mV both from boot and starting as the settle ends; a rail recovering from 2250 to 2510 mV with a 1 s time constant, entering at 0, 2 and 5 s, zeroes within 20 mV; +-180 mV alternating and uniform noise converge; window means drifting 20 mV/s never zero; a running or homing sample one short of the run discards the window and the run; the settle never counts; `restCurrentSane` at 499/500 mA of a 1000 mA trip and at none; the self-check row fails on no current. The 3.3 V part's 1650 mV case is gone with the band.

## 0.1.75 (2026-10-29)

### For users

- **A new machine joins Wi-Fi over Bluetooth without a button press.** On a machine that was never paired, the first app to connect gets full control, and then its Wi-Fi setup was refused with "Press Pair on the machine, then try again", because winning the pairing window used up the proof that someone is at the machine. Winning the window now counts as that proof, the same as a Pair press: that app may send one Wi-Fi join within 2 minutes; no other app may. The same holds in config mode entered by holding Pair.
- **Barnacle: the machine no longer halts right after start-up.** The R+D board's helper read about 6 to 8.5 A with the motor at rest, because it assumed where the current sensor's zero sits. When the motion gate opened, that reading tripped the jam detector and the machine latched E-stop (red fast blink, "Halted"); a home tripped at once too. The helper now measures the sensor's zero at start-up while the motor is still, and reads no current until it has one (the machine refuses to home until then). Flash both images: `nucleus-p4b` 0.1.75 and `barnacle-shim` 0.1.75 (helper shim v2).

### Technical

- **The presence window's grant is a provisioning presence approval** (val-jham). `Provisioning::windowKnockDispatched()` (`ValenceProvisioning.h`), called by `ValenceLinkPort::read()` once the hub dispatched a PAIR_REQ that arrived on that link with the presence window open: when the window is now closed and the session holds `configure`, the window granted it, and the desk records it as that session's presence approval (single use, `pairing_window_default_s`), as `presenceApproved()` does for a PAIR press. The hub reads a link's next frame only after dispatching the last (`hub_impl.hpp` `pumpSlot`), so the check follows the dispatch exactly; a grant of `control` approves nothing. Covers the factory-fresh boot window and the config-gesture window (`setPresenceDefaultRole(configure)`). SPEC 13.9's gate text names only the PAIR press; the RFC-121 amendment is drafted for the operator. No Valence library change, `valence.pin` unchanged.
- **The barnacle current zero** (val-hjf7). `barnacle::CurrentZero` (`lib/barnacle_link`): the mean of `kZeroSamples` (256, 38.4 ms) consecutive `Mode::idle` samples at the sensor, spread at most `kZeroSpreadMaxMv` (400 mV; the field read about 25 mV of averaged noise), sane only inside `kZeroMinMv`..`kZeroMaxMv` (1400..2750 mV), taken once per helper boot; a homing or running sample discards the window. The shim's `kCurrentZeroMv` (1650) is gone; until the zero is taken `current_ma` is `kNoCurrent` and TRIP never asserts, the no-ADC state, and `current_raw` still reports. Mechanism: a CH701 is ratiometric, and guides/barnacle lists the current sensor as a load on the R+D 5 V rail (about 4.5 V at J8; not yet measured on U6), so 0 A sits at about 2250 to 2500 mV, read as 6000 to 8500 provisional mA; idle and running share the 8000 mA run threshold, so TRIP was held at rest and `RunTripWatch` raised the instant the self-check opened the gate. Thresholds, trip timing and the slope (100 mV/A, still provisional, val-omh3.4) unchanged. `kShimVersion` 2. The P4's no-current lines name the missing zero.
- **Config mode serves no log channel** (val-qunh, open): the provisioning catalog has no 0x0008, so the ESTOP lines above never reached the client. Filed, not changed here.
- **Tests.** `test_serial_provisioning`: on a fresh hub over BLE the window's winner joins once, a second session is refused, the winner's second join is refused; the approval lapses after 120 s; the gesture-route window's winner joins once while the earlier owner cannot; a `control` grant approves nothing. Two list-op cases age past the approval to keep asserting the no-presence path. `test_barnacle_link`: the field's 1667 mV pin reads 0 mA and never trips (8500 before), 8.5 A above the zero reads 8500; a 3.3 V part's 1650 mV; motion and a moving window never zero; out-of-band windows refused and counted; one zero per boot. The Neutrino wasm check's expected etag moves to 89c490e781c8b12b, the catalog since c4d41af's copy fixes.

## 0.1.74 (2026-10-26)

### For users

- **A stream that runs dry no longer lurches to catch up.** When moves from a player arrive late (a WiFi stall longer than the player's lead), the machine brakes, as before. The late moves used to keep their original times, so the carriage then hurried at up to twice the requested speed (up to three times on longer stalls) to get back on schedule. Now the motion resumes at the requested speed and makes up the delay gradually, at most 11% faster than requested, until it is back on schedule: a quarter-second delay is made up within about 2.5 s. A player that must stay exactly on its media's clock sends its moves further ahead than its network's worst delay.
- **A stream started with the carriage outside the travel window now glides in at the jog speed.** After boot the carriage rests at the home position, which a stored window can exclude; the first streamed move used to jump into the window at full speed (about 1,200 mm/s on the bench). It now moves in at the jog speed and acceleration, as a jog from outside does, and the stream starts once the carriage is there, making up the time the glide took as above. With the factory jog speed (50 mm/s) a long glide delays the stream by seconds; jog the carriage into the window first when timing matters.
- **Two settings descriptions are shorter**: radios ("WiFi and BLE after reboot; off: USB only") and the re-plan lead ("Committed lead before a re-plan, max 64 ms").

### Technical

- **Kinetic pinned at a15a4f4** (kin-icew, operator ruling 2026-10-26): jerk is a ceiling like speed and acceleration; a piece over jmax is passed by the fastest legal move, and a brake ending inside the horizon renders whole. `test/fixtures/kinetic_trace.json` re-recorded once for the pin (211 lines move).
- **The bounded catch-up** (val-6ee8). `MotionArbiter::retimeSegment()`, called for every Stream segment in `submitKnots()`: the first segment accepted during or after a starvation brake is re-timed later by the lag L (its stamped start, the brake's start on a tiled stream, to its acceptance plus the reaction horizon), so its span renders at its authored duration from the braking state, `kCatchUpRestStretch` (1.25) times it when it leaves a rest (a through point's curve from rest peaks at 4/3 of its chord; 1.35 of the chord measured without the stretch). Later segments carry the lag still held, which drains by at most `kCatchUpShare` (0.1) of each span, so a span renders at most 1.11 times its authored chord, capped at 1.11 times the fastest chord authored in the last `kCatchUpChordWindowUs` (1 s). The lag holds while the stream's knots render, across a starved stream's at-rest reset inside its expectation, and through an entry glide; any other rebasing reset, a brake and a non-segment intent drop it. Mechanism: the engine's starvation brake (RFC-105 (dd)) stops the plan; a late segment's knot kept its stamped time, and `start = max(anchor, now)` gave its successor less than its span, so the plan caught up from rest at 1.8 to 3.3 times the chord. Log: one `CATCH-UP` line when a lag starts and one when it reaches 0. Wire unchanged; Neutrino and kinetic.wasm compile the same source.
- **The stream entry** (val-xvq0). `ArbEvent::StreamEnter` and `ArbAct::enter` (`MotionArbiter.h`), legal in Run only: a Stream segment that arrives with nothing pending or moving and the carriage outside the window by more than a step starts a glide (`glideIn()`, from rest, at the jog set) to its target held in the window, which takes the segment; the stream's later segments are accepted during that glide (every other intent still waits for its end) and re-timed past its end by the catch-up, the first one leaving the glide's rest. A sample stream has no span to re-time and still enters by its chase at the input set. An adoption still moves nothing (val-5ozv.5). `kinetic_trace.json` re-recorded once more: its 60 s script starts at 0 mm under the window 100..400, so it now glides in at the factory jog set and plays behind its stamps while the lag drains (487 lines move); kinetic.wasm reproduces it bit for bit.
- **Tests.** `test_motion_arbiter` val-6ee8: the arcade stream (250 mm/s chords, 100 ms spans, 60 ms lead) held back 120, 200 and 300 ms at mid-cruise, a corner and the reversal's cruise: peak 1.09 to 1.13 of the unstarved render, 1.16 to 1.20 of the chord (1.8 to 3.3 before), the lag (79 to 239 ms) back to 0, no `PieceOverCeiling`; the unstarved run never re-times and its velocity trace hashes the same before and after (FNV-1a 5992273159769976753). val-xvq0: the bench's boot (homed at 0, window 55..268.7, input 1200 mm/s, 1e5 mm/s^2, 2e7 mm/s^3, jog 200 mm/s, 400 mm/s^2) and the arcade at 106.8 mm/s chords: entry peak 154 mm/s (1195 before), after it 126 mm/s against 113 for the same stream started inside the window (700 before), the 637 ms lag back to 0, inside the window from entry on. The window-adoption case that ratified a stream's entry at the input set now asserts the glide at the jog set. `rigAtOrigin` puts the carriage inside its window (plan_flags cases). `test_arbiter_table`: the stream-enter column, a case reaching it, 87 of 87 legal cells.

## 0.1.73 (2026-10-26)

### For users

- **Streamed motion over WiFi no longer runs dry every few hundred milliseconds.** The machine's Bluetooth discovery signal shares one radio with its WiFi, and while it was on, WiFi traffic to the machine stalled for 40 to 80 ms out of every 100 ms. A player sending short moves a little ahead (the arcade games) ran out of moves 5 to 15 times in 8 s: the carriage braked, then hurried to catch up at up to twice the requested speed. Bluetooth discovery now pauses while the machine moves and resumes 5 s after it stops; the arcade now runs dry 0 to 4 times in 8 s, from the ordinary WiFi delays that remain. Phones that find the machine over Bluetooth find it while it is idle; a client already connected is unaffected.

### Technical

- **BLE advertising pauses while motion runs** (val-1qji). `linkmode::Policy::noteMotion()` and `advertisingNow()` (`LinkMode.h`): normal mode's advertisement is off while `motionRuns()` and for `kAdvQuietAfterMotionMs` (5 s) after; config mode never pauses; SPEC 13.4 makes normal-mode advertising a MAY. Mechanism: the C6 time-shares one radio between the station and the BLE controller (coexistence), and the scannable non-connectable advertiser at 1 s still cost the station 40 to 80 ms of every ~100 ms. Power save was not the cause: the C6 reads back `WIFI_PS_NONE` after the join (now logged on the `joined` line). Bench, TCP handshake RTT to the hub, 300 probes 13 ms apart: advertising p50 41.6 ms, p90 62.4 ms, max 86 ms; not advertising p50 3.6 ms, p90 11.2 ms, max 41 ms. Arcade replay (100 ms segments, 60 ms lead), 8 s square: settles 7 to 12 per run before; after, 0 to 4 (13 runs, mean 1.5), each at a segment that arrived inside the reaction horizon of its start (`STREAM ARRIVALS` lead 0 to 8 ms); 0x1100 inter-arrival gaps of 50 to 80 ms 93 per run before, 2 to 8 after. TCP RTT while streaming: p50 4.5 ms, p90 16 ms, p99 68 ms. The residue is the arcade's 60 ms lead against that tail: at a 100 ms lead the same replay settled 0 times in 4 runs (a Phosphor ruling, not changed here).
- **Stream delivery census.** `MotionArbiter::noteArrival()` logs `STREAM ARRIVALS` every 2 s while segments arrive: each segment's start minus its arrival, binned (<0 is a late segment), and the longest gap between arrivals. The `wifi_set_ps` failure line moves from printf to the diag archive.
- **Tests.** `test_config_mode`: the pause while motion runs, the 5 s quiet, a brake to rest inside it keeping the radio, config mode never pausing, radios off never advertising.

## 0.1.72 (2026-10-26)

### For users

- **Streamed motion no longer jolts when the sender's timing wobbles.** A player sending short back-to-back moves (the arcade games, any app on a busy computer or a slow network) has its timing shift by a few milliseconds from move to move. The machine read each such shift as a request to stop for a moment, braked hard, then hurried to catch up: brief bursts up to twice the requested speed and a "piece over ceiling" entry in the Anomalies log at each one. Moves that follow each other within 16 ms now run as one continuous motion. A pause longer than that is still a pause; an app that wants a shorter one sends it as a hold (a move to the same position).

### Technical

- **The segment seam** (val-7t48). `MotionArbiter::submitKnots` inserted a v = 0 hold knot whenever a segment started more than `kMotionTickUs` after the newest knot (RFC-105 (hhh) set that one-tick tolerance). A start 1 to 4 ms late after a knot passed at speed made both spans rest-to-rest, 1.5x their chord. Now `segmentContinues()` (`MotionArbiter.h`): a start at most `kSegmentSeamUs` (16 ms) after a newest knot that is not at rest is that knot's scheduled successor (SPEC 9.6), with no hold knot; the segment's knot keeps its stamped end, so the gap lengthens its span and never speeds it. After a knot at rest (an authored end velocity 0, the reset point, a brake's end) or past the seam, the gap still holds until the start. The value covers a sender's hub-clock stamp error (Phosphor's door: up to 8 ms late on one CLOCK exchange, stepping either way when it adopts another). An early start keeps RFC-087's supersede hand-off. Wire unchanged.
- **Tests.** `test_motion_arbiter`: an arcade stream (100 ms segments to 250 mm/s, 60 ms lead, end velocity free) at 1 to 4 ms of stamp jitter, late only and either way: no hold knot, no `PieceOverCeiling`, peak at most 1.15 of the chord the stamps ask (1.06 to 1.12 measured; 1.39 to 2.2 before, 4 to 6 pieces over a ceiling), jerk within 1% of the set. A 300 ms gap the sender schedules still rests (one hold, still in its middle half); a start inside the seam from rest waits for its start. `kinetic_trace.json` unchanged.

## 0.1.71 (2026-10-25)

### For users

- **No input makes the machine move faster than its limits or past the stroke window.** A stream with knots too close together, duplicated, out of order or out of range could briefly drive the carriage over the speed or acceleration limit (the bench's anomaly log showed spans 12 and 20 times over a limit). Such a knot is now approached as fast as the limits allow and reached late or short, and the Anomalies log reports it as a trimmed knot with the share of its stroke kept.
- **Each anomaly says what it means, in units.** The share of a knot's stroke kept (%), how far over a limit a span was (x), the speed at a brake or as held (mm/s), why a knot was refused, the knot's position in mm on the stroke as you see it, and the time in ms since start-up.

### Technical

- **kinetic.pin -> 2d0ca3a** (Kinetic main: fix/traw-legality, kin-traw; the conditioner, kin-quis). Compiled paths changed: `conditioner.hpp` (new), `engine.hpp`, `profile.hpp`, `solver.hpp`, `types.hpp`, `tests/test_kinetic2.cpp`. Every knot is held to 0..1; every run end is judged as a brake start; `Engine::submit` refuses a past or duplicate knot before the horizon commit; the judged window never grows past 0..1; a profile phase into a constant one lands at zero acceleration. A fitted piece still over speed, acceleration or the window is replaced by `passKnot`, the fastest legal move toward its knot, reported `KnotTrimmed`. `trim_max` is the trim a client would like, never a license: past it the solver still renders legal (operator ruling 2026-10-25). Jerk-only excess still renders and reports `PieceOverCeiling` (kin-y6e). `Config::condition` compiles in, off by default (`KINETIC2_CONDITION`). Kinetic's fuzz, 480 runs: 0 over a ceiling, 0 outside the window; fingerprint 0xb43b8ddce5ab576b unchanged.
- **motion-anomaly 0x4100 bodies are self-describing** (val-vb3w, RFC-122). Key 4 `detail` is retired, never reused; each kind sends only the field its detail means: `kept` (key 6, %, knot_trimmed), `ceiling_ratio` (key 7, x, piece_over_ceiling), `refusal` (key 8, options non-finite / in the past / timeline full, knot_refused), `v_end` (key 9, mm/s in the client frame, settle and endvel_clamped). `target` (key 3) is mm in the client frame (`MotionArbiter::popAnomaly`, flip mirrored against the rail) with role telemetry.target bound within its entry. Key 5 `t_us` becomes `t_ms`, ms since boot, SPEC 7.2's EVENT time. Catalog-only. Neutrino etag 0d182b0609ae5411 -> bc2505faa40d813d.
- **Tests.** `test_valence_device` VD-ANOM-1/2: each kind's body and the declared schema, the mm target and its unit_id; `test_motion_arbiter`: the popAnomaly target flipped in a 50..450 mm window, the starved-stream settle's v_end in mm/s; the wall case whose knot lies 21 mm past the window now asserts the plan stays on the edge with no backstop (it asserted the plan left the window, which kin-traw ends). `test/fixtures/kinetic_trace.json` re-recorded once against the new pin (170 lines move); `kinetic.wasm` reproduces it bit for bit; the Neutrino wasm check passes at bc2505faa40d813d.

## 0.1.70 (2026-10-25)

### For users

- **Changing a setting while the machine moves no longer stops it.** A setting (speed, depth, any machine setting), a pairing change, a saved network, or the first start after an update, wrote to flash about 2 s later, and that write froze the motion control for about 18 ms: long enough for the carriage to stop hard wherever it was, then start again. The setting still takes effect at once; only saving it waits until the machine is at rest (nothing playing, or paused, or e-stopped, or motor power off).
- **A setting changed during motion is lost if power is cut before the machine comes to rest.** It is saved the moment the machine rests. `/diag` shows `save=pending:...` while a save waits.
- **A new firmware image is confirmed at its first rest.** If the machine starts moving within about 10 s of an update, the update confirms itself when the motion stops. Until then a power cut brings the previous firmware back.

### Technical

- **`kArbFlash`** (val-y3da, operator 2026-10-25: settings are adjusted during motion and never stop it). A per-mode flash-write rule beside `kArbFeed`: Run, Paused and Jog `rest`, Estop and Unpowered `open`, Returning and the five home modes `hold`. The census carries it (`MotionCensus::flash`); `motionFlashOk()` is `open`, or `rest` with `!motionRuns()` and no oscillation. Mechanism: with code in flash, an ESP32-P4 flash write disables the flash cache and IDF parks both cores' tasks for the write (`spi_flash/cache_utils.c`), so the steer cannot renew the 4 ms LP lease.
- **Every runtime flash write waits for `motionFlashOk()`**: the cfg and presets blobs (`ValenceDevice::tick()`, armed and coalescing), the trust ledger and the pgest clear (`TrustStore::tick()` holdWrites), the saved networks (`BoardStation::persist()` through `hubFlashHeld()`), and the image buy (`otaBuy()`, `ota::BuyGate` in `OtaArm.h`: owed once the liveness proof passes, taken at the first rest by the liveness loop or the hub task). A planned reboot writes everything and buys first. There is no buy deadline: only a reset before the first rest reverts an unbought image. Logged as `flash writes held: saved in RAM, written at rest` and `flash hold released after N ms`; `/diag` line 2 is `# save=none` or `# save=pending:cfg,presets,trust,nets,buy`.
- **Removed `MotionArbiter::stillFor()` and `motionStillFor()`** with `kPersistStillUs`: the persist gate was their only caller. Also the unused `_win_log_p`. val-ggj closed as superseded.
- **valence.pin -> 4127e70** (comment-only change under `lib/valence`).
- **Tests.** `test_motion_arbiter`: a write due mid-stream waits for rest and the stream never lapses the lease, the same write ungated lapses it at speed, and the rule per mode (a brake holds, ESTOP and power off open, a cycle and a RETURN hold). `test_valence_device` VD-PERSIST-1/2: a config-set during a stream applies at once and is written once at rest, an oscillation holds it, the mode's rule decides. `test_ota_arm` OA-11/12: the buy is owed, held through motion, taken once at rest.
- **Evaluated, not taken: a cache-safe steer** (val-mfs5). No task runs during a cache-off write, so it would have to be an IRAM ISR, and the P4 offers no FPU in ISRs; XIP from PSRAM (val-5gh) is the structural route.

## 0.1.69 (2026-10-25)

### For users

- **The carriage no longer moves by itself at start-up.** Since 0.1.67 every start glided the carriage about 55 mm when the saved stroke window did not include the position it started at. Now the saved window is taken as it is at start-up, after homing and when a trial setting reverts: a carriage outside it waits there, and the first command (a jog, a stream, a pattern) brings it in at that command's own speed and smoothness. Only a stroke window you change while the carriage is inside the old one still glides it in.

### Technical

- **`ArbEvent::WindowAdopt`** (val-5ozv.5, operator ruling 2026-10-25: motion is only ever commanded). `setWindow()` takes a `WindowPost` (`edit` or `adopt`, default `adopt`). The hub passes `edit` only for the push after a session's own config-set (trials included) and `adopt` for the boot push, the measured rail after a home cycle and a trial revert. The adopt cells (Run, Paused, Jog, Returning) run `ArbAct::adopt`: recheck that never starts a glide (a glide already in flight re-aims), logging `WINDOW: ... adopted, waits outside`; a cycle, ESTOP and power loss defer it as they defer an edit. An edit taken after an adoption that had not applied yet judges the carriage against the adopted window. The table is 11 modes by 26 events.
- **Cause.** On the bench the planner applied force_home's re-origin in one tick and the boot's window post in a later one, so the post was a `WindowEdit` that left the homed carriage at 0 outside [55, ...] and glided it. Both posts in one tick took the `Reorigin` cell and did not glide, so the move depended on task timing.
- **Tests.** `test_arbiter_table` checks the new column and drives every window case with both posts (86 of 86 legal cells reached). `test_motion_arbiter`: the bench's boot moves no step in 3 s whichever post the planner takes first, then a stream segment enters the window inside the input set and stays in; a jog from outside comes in at the jog set; an adoption after a home cycle moves nothing, and neither does an edit after it with the carriage still outside. `test_valence_device` VD-WIN-POST: a config-set and a trial are edits, a revert and the measured rail adopt. `kinetic_trace.json` unchanged.

## 0.1.68 (2026-10-25)

### For users

- No change in behavior. The diagnostics log keeps the whole record of a glide into a moved stroke window.

### Technical

- **The GLIDE log is two lines** (`GLIDE: [old] -> [new] mm, carriage X, D mm to T mm, N ms`, then `GLIDE why: ...`). The single line passed Geiger's 104-byte message limit, and `/diag` cut it after the carriage's first digit on the 0.1.67 bench.

## 0.1.67 (2026-10-25)

### For users

- **Changing the stroke window while the carriage sits outside it no longer leaves it stranded.** If a new window leaves the carriage outside, the machine glides it back in at jog speed and holds it inside the new edge; anything sent meanwhile waits for the glide to finish. An edit during homing, an e-stop or with motor power off waits and applies when that ends.
- **The start-up log shows one less false warning.** Bluetooth advertising at every normal start no longer logs "Failed to persist local IRK". Nothing about Bluetooth behavior changes.

### Technical

- **The arbiter's ownership is one mode and a transition table** (val-5ozv.1, no behavior change). `ArbMode` (Run, Paused, Jog, Returning, HomeQueued, the four seek phases, Unpowered, Estop) replaces the planner's `_returning` and the HomePhase atomic; it is written by the planner task alone and moved only by the `(mode, event)` rules in `MotionArbiter.h` (11 modes by 25 events). `kArbFeed` is what `accept()` admits in each mode. Every change logs one `MODE:` line (a burst of 8 per second, the rest counted); a cell with no rule is held, logged and counted. `env:native` defines `MOTION_ARB_STRICT`, so a suite reaching an illegal cell aborts. New suite `test_arbiter_table`.
- **Window edits per mode and the glide** (val-5ozv.2, operator ruling 2026-10-25). `WindowEdit` (setWindow()) and `Reorigin` (force_home) are separate events. Run reframes (knots re-target as window shares, a jog in flight keeps its mm target); Paused, Jog and Returning recheck; a home cycle, ESTOP and power loss defer until they end, a completed cycle's measured rail kept over the post's. A homed carriage the edit leaves outside, with nothing in flight carrying it in, glides in: `Profile::converge` into the jog set, then `Profile::point` to rest inside the window; intents wait for its end. `.claude/rules/motion-control.md` holds both.
- **Census**: `arb_mode`, `arb_transitions`, `arb_illegal`, `window_edits`, `window_held`, `glides`, `glide_max_mm`. `/diag` carries them as two `motion` `census` lines, logged at boot and on every change.
- **`CONFIG_BT_NIMBLE_HS_PVCY=n`** (val-64ir). The NimBLE host generated a local IRK at sync and tried to store it; with `SECURITY_ENABLE=n` the store write is compiled out (it needs `BLE_SM_SC`) and returns `BLE_HS_ENOTSUP` (rc=8). Nothing uses the IRK: there is no pairing, bonding or resolvable private address, and the advertisement and GATT sessions use the public address. Re-enable privacy together with security and `NVS_PERSIST` if pairing ever lands.

## 0.1.66 (2026-10-24)

### For users

- **Setting up the network has its own mode.** Hold PAIR for 10 seconds while the machine is idle with motor power off and it restarts into config mode: Bluetooth setup and the USB cable, no WiFi clients. It also starts there by itself when it has no saved network, or when it cannot join one within a minute of starting, and it restarts back into normal mode once a saved network answers. In normal mode Bluetooth only advertises where to find the machine on the network; it no longer accepts connections.
- **The USB cable is always trusted.** A computer on the USB cable gets full settings access without pairing, and can add a WiFi network without a pairing window. Nothing joins a network while the machine moves.
- **A radios-off setting.** Tuning / Radios turns off WiFi and Bluetooth from the next start; the machine then talks over the USB cable only. The config-mode hold turns them back on.
- **A move that ends on the edge of the stroke window lands smoothly.** It used to be cut short in its last few milliseconds; now every source (scripts, jogs, the oscillator, a late plan) stops at the edge inside the motion limits.
- **Bad tuning values can no longer freeze motion.** A zero, infinite or invalid limit falls back to the factory value instead of stalling the planner.
- **The 60AIM40F drive passes its probe** with Modbus control off.
- **Dense scripts plan faster and stay inside every limit** in the passages the planner could not finish before.
- **A new board profile** for a Stamp-P4 on the OSSM R+D board with its ESP32 as an I/O helper (not tested on hardware yet).

### Technical

- `kinetic.pin` -> `bdccf73` (Kinetic main): the pass cap's stalled-share step and bounded fallback judge (kin-f0yr), corner-ramp starts that stop asking (kin-5g6c), HARD point moves from the first asking piece when the cap stops a run (kin-pfbw), the moving origin's least-legal quarter trim and lead-ramp share (kin-vlk3), the speed share held per knot and bounded legality judging (kin-l97f). `KINETIC2_FINGERPRINT` unchanged (`0xb43b8ddce5ab576b`).
- `valence.pin` -> `a615ce0` (Valence main, RFC-121): the client's catalog reassembly block out of line with a 1 MiB default (val-qijf), the binding-aware tier and WELCOME identity `config_mode` (7), the JS client's 1 MiB budget and `identity.config_mode`.
- **The build guard covers `../Valence`.** `tools/kinetic_guard.py` also runs canon_lint's valence.pin rule, which now fails on an uncommitted change under the sibling's `lib/valence` (`pin-dirty`). `NUCLEUS_VALENCE_UNPINNED=1` opts out and stamps the label `-valence-unpinned`.
- **RFC-121 routes and config mode** (val-6058). `LinkMode.h` decides the boot route once: normal, radios off, or config mode by the gesture or by policy; the RFC-117 offline BLE fallback and its dwell are gone. BLE GATT runs in config mode only; normal mode advertises non-connectable with the endpoint tail (ipv4, ws_port) while the WebSocket is up. The gesture is PAIR held 10 s (`kConfigHoldMs`), accepted with motion idle and motor power off; the RFC-114 demote moves to the release of a 5 to 10 s hold. Policy: no credentials boots config mode; a normal boot with no address and no session after 60 s (`kJoinWindowMs`) reboots into it; policy config mode retries the saved list and reboots out once it has an address and no ready configure session is attached; the boot after skips the automatic entry (NVS `valence`/`next`). Every policy reboot sends GOODBYE REBOOTING and waits for idle motion and no join in flight.
- **The provisioning catalog**: config mode serves 0x0001, the safety trio, 0x000F and the network channels, copied entry for entry from the machine catalog (9 entries, 2,950 B). The machine catalog declares 0x0001. Machine etag `d5895d9c2c5bd88d` -> `0d182b0609ae5411`.
- **The cable is configure** through the library: `ValenceSerialPort` declares `BindingKind::serial`, `ValenceBle` `ble_gatt`, `ValenceWsPort` `websocket`; the hub tiers the serial session configure and grants a PAIR_REQ there at once (`pairing_mode` cable). `sessionsNow()` and the provisioning desk drop their own cable checks; the desk keeps the cable's window term. `hubBegin()` calls `setConfigMode()`. Neutrino's in-process link stays unspecified (ruling pending). wifi_join while a motion source runs is NACK SOURCE_CONFLICT; in config mode the join's ECHO carries `reboot_in_ms`.
- **Radios setting**: machine-modes (0x1030) `radios`, modes-set (0x3030) key 11 at configure, config blob v10. WELCOME `ws_port` and `ipv4` stay 0 without a WebSocket listener. Accessory headroom is capped at `catalog_max_entries` and `catalog_max_bytes`.
- **The wall** (val-vj1j, operator ruling 2026-10-23). `applyWall()` replaces a strip that leaves the backstop frame with a jerk-limited stop at its edge (else `certifiedStop()` up to `kHardStopMax` times the set, counted in `hard_stops`); the steer's clamp stays as the last line, counted as `wall_clamps` (status line `clamps=`). `.claude/rules/motion-control.md` describes the backstop.
- **Non-finite inputs** (val-xrj0). `fenceCount()` clamps to 2^22 steps and reads NaN as the datum; `setWindow()` refuses a span that is not finite; `limitsFor()` gives a zero, NaN or infinite ceiling the factory value.
- **AimDrive probe**: output enable (0x01) passes on any nonzero value; the 60AIM40F reads 7 with Modbus off.
- **nucleus-p4b** (val-omh3.1 to .3): env `flagship_p4_barnacle` (`-p4hub-barnacle`, Kconfig `NUCLEUS_BOARD_BARNACLE`), the barnacle pin profile, `lib/barnacle_link` (COBS + CRC-16 frames, the trip detector), the helper link and home-sense doors in `system/BarnacleLink.cpp`, `SelfCheck` `Result::absent`, and the `barnacle_shim` project for the R+D board's WROOM-32D. Host-tested only (val-omh3.6 holds the bring-up).
- `test/fixtures/kinetic_trace.json` re-recorded once against the pinned Kinetic, after all the merges.

## 0.1.65 (2026-10-23)

### For users

- **Busy scripts plan faster.** The motion planner works out a dense run of moves in about half the time it took before, so a script with many short strokes keeps its schedule more easily. A few dense passages render slightly differently, still inside every limit.

### Technical

- `kinetic.pin` -> `9b0117e` (Kinetic main: the emitRun week, kin-f0yr, and the render() look-ahead test fix, kin-jr8r). The solver memoizes each piece's judge in the axis Workspace (`JudgeMemo`, 20.6 KB per axis), builds each knot's piece once a pass, judges a start-corrected piece at its exact peaks (`overCorrected`, which moves `KINETIC2_FINGERPRINT` to `0xb43b8ddce5ab576b`), and gives a cascade's predecessors its share in one pass (worst 64 corpus windows: 949 passes to 311, host solve time 44% of before). kin-jr8r touched the suite only: the oscillator plans were short of `render()`'s look-ahead; the firmware's plan buffer (`kPlanExt`) was already sized to it.
- **The build refuses an unpinned planner.** `tools/kinetic_guard.py`, a pre-script of every `flagship_p4*` env and `env:native`, fails the build unless `../Kinetic` is at `kinetic.pin` with the paths Nucleus compiles clean (canon_lint's rule). `NUCLEUS_KINETIC_UNPINNED=1` builds anyway for planner development, warns, and stamps the git label `-kinetic-unpinned` (`/diag` `git=`). The 0.1.63 bench image had compiled whatever branch sat in `../Kinetic` (`.claude/rules/build-test-deploy.md`).
- `test/fixtures/kinetic_trace.json` re-recorded against the pinned Kinetic: the committed one had been recorded against an unpinned branch (299 lines move). `kinetic.wasm` reproduces it bit for bit; the Neutrino wasm check passes unchanged.

## 0.1.64 (2026-10-23)

### For users

- **A machine that restarts on its own says why.** After an unexpected restart, the diagnostics page now names what was stuck (the task the watchdog caught) or what asked for the restart, and keeps the warnings that led up to it instead of letting a once-a-minute reminder push them out. When nothing survived, it says so, which on the bench means the power was cut.

### Technical

- **The crash ring has two copies** (val-a2ub). `system/CrashRing.h` (hardware-free, suite `test_crash_ring`) is the ring; `ValenceDiag.cpp` keeps it in LP RAM (`RTC_NOINIT_ATTR`, uncached) and in HP SRAM (`__NOINIT_ATTR`, 640 B, written back from the L1 cache after every write), adopts the first valid one at boot and reports which held: `/diag` reads `(LP RAM, survived the reset)`, `(HP SRAM, ...)`, or `no breadcrumbs survived the reset`; the boot line reads `LP RAM held|lost, HP SRAM held|lost`. Layout magic `NUC1` -> `NUC2`: the first boot after this update reads no breadcrumbs.
- **Last words.** IDF's `esp_task_wdt_isr_user_handler()` writes the starved tasks and what each core was running before the task watchdog's panic; an `esp_register_shutdown_handler()` hook writes the task that called `esp_restart()` and the uptime, which names esp_hosted's own restart on an SDIO transport failure (`CONFIG_ESP_HOSTED_TRANSPORT_RESTART_ON_FAILURE=y`). `/diag` prints it as `last words:`.
- **The ring keeps distinct lines.** A Warn+ line already in the ring is not added again, so the self-check's once-a-minute `motor power held OFF` (Error) no longer evicts the lines that name a fault: an 8-crumb ring filled with it inside 8 minutes on the bench.
- **The C6's silence is a breadcrumb.** The 5 s health loop logs `RSSI read over esp_hosted failed: <err>` or `took over 1000 ms` at Warn, at most once a minute.
- Investigated, not changed: the 2026-10-22 bench reset (`boot=1 reset=other-wdt`, no breadcrumbs, the board dark for 33 to 47 minutes before it) matches the bench's known cold-power-on signature (val-2a8) and not any 0.1.63 code path; the MotionArbiter brake tail and handover hold no unbounded loop or long lock. Esp-IDF 5.5.4 maps every hardware watchdog reset the panic handler did not convert (MWDT, RTC WDT, super WDT) to `ESP_RST_WDT`.

## 0.1.63 (2026-10-22)

### For users

- **A late planner never stops the carriage dead.** When the planner falls behind while the machine moves, the carriage now comes to a smooth stop inside its speed, acceleration and jerk limits instead of stopping within one millisecond, and it never lunges to catch up when the planner is back.
- **Late moves join smoothly or not at all.** A move that arrives too late to take over from where the machine is now blends in inside the limits. When no smooth blend exists the machine finishes a smooth stop, refuses new moves until it is there, and starts again from that rest. The status line counts both.
- **No stutter on a window change mid-stroke**, and PAUSE fades a running oscillation out instead of snapping it.

### Technical

- **The strip's tail** (val-cy1g). Every published strip carries a stop past its last entry (`PlanStrip::tail`, a `kinetic2::Profile`): the fastest jerk-limited stop from the state the strip ends in (the plan, the oscillator and the connector summed, read off the grid as the steer renders it), under the set the plan renders under, certified at the fill (`certifiedStop()`): never a reversal, at rest at its end, inside the backstop frame, or braked harder to the edge up to `kHardStopMax` (16) times the set's accel and jerk and counted. Past the strip's end the steer plays it instead of holding the last entry.
- **The handover** (val-xfy2). The steer's late-plan rebase and the residual kick that closed its gap are gone. A whole refill starts at the clock after the solve and is checked against the trajectory the steer was rendering (`handover()`): a plan on time joins as it is; otherwise the trajectory is kept 2 ticks and joined through a connector, the gap brought to rest by `Profile::point()` and summed with the plan under the set, half or a quarter of it, the first whose sum holds every ceiling and the frame on the 1 ms grid; else the plan is refused, the trajectory stops on a certified stop, the engine is reset at its rest without a new generation and `accept()` refuses intents until it is there. Paths that leaned on the kick: late plans, the recovery after the tail, the reseed on a window move (no held tick now: each strip carries its frame and limits, so the steer never reads the window and parks only for a re-origin), the PAUSE cut of the oscillator (a fade, uncounted), a lease lapse (the steer parks and the planner re-plans from the carriage at rest), and the RETURN and jog supersede (both through the handover).
- **The residual** is measured against the previous command, which the feedforward trails by one tick by construction, not the plan now: the old kick saw that tick of travel as error and stayed on above about 5 mm/s. Deadband one step, at most one tick of the set's accel, reached under the accel the plan leaves free, changed by at most one tick of its jerk.
- **Census and status line**: `planner_stalls`, `late_plans`, `plans_refused`, `hard_stops` (`pstalls= lateplans= refused= hardstops=`). Busy holds while a connector or a refused plan's stop still moves the trajectory, so idle gates (OTA, settings writes, home) wait for it.
- Known edge: a move that ends exactly on the backstop's edge is still clipped in its last few ticks by the wall bound (val-1w8), which halves the velocity per tick over its last few ticks (val-1w8's 2-tick budget).
- `kinetic_trace.json` re-recorded. Suite `test_motion_arbiter`: 6 new cases (strip exhaustion mid-stroke and its recovery, a late plan, a late reversal refused, a window write, a PAUSE cut, a lapse) hold the steered velocity's change per tick to the set's accel and its change to the jerk; the five without the new counters failed on 0.1.62's arbiter (velocity steps of 0.23 to 1.3 m/s per ms).

## 0.1.62 (2026-10-20)

### For users

- Nothing to notice. The machine has room for a larger catalog of its own before an accessory loses its place.

### Technical

- **Catalog encode scratch 76 KiB -> 256 KiB** (val-1vs). `VALENCE_CATALOG_SCRATCH_BYTES` 77,824 -> 262,144 in `flagship_p4/valence_capacity.cmake`, in the PSRAM `HubBox`. The machine catalog has no fixed byte budget now: the 80% headroom rule on the scratch, `catalog_max_entries` (256, which still sets 6 accessories), `catalog_max_entry_bytes` (4,096 B) and `catalog_max_bytes` (1 MiB, Valence RFC-121, draft) bind. Free headroom 31,090 B -> 178,546 B; etag unchanged, `d5895d9c2c5bd88d`.
- Built and host-tested; not flashed yet.

## 0.1.61 (2026-10-20)

### For users

- **Dense scripts run without stalls.** The machine now gives its planner as much time as a new plan needs, up to 64 ms, instead of a fixed 4 ms. On the bench, a horizon that covers the solve removed the planner stalls and late-plan kicks on fast reversal streams, with no measurable delay on jogs.
- **"Home required" is right after a restart.** The safety status said homing was not needed after a reboot while every move was refused as not homed. It now always matches.

### Technical

- **Adaptive reaction horizon** (val-668m, operator ruling 2026-10-20). Per submit, the arbiter sets `react_us = clamp(2 x EMA(plan_us) + 4 ms, react_ms, min(64 ms, lead / 2))` and hands it to the engine through `setConfig` before the supersede and jog hand-offs. The lead is the knot's due time minus its arrival on the hub clock, EMA 1/4 per source; a source change restarts it. The catalog's `react_ms` (default 4 ms) is now the floor; its desc says so. Logged once per change, throttled. `flagship_p4/src/motion/MotionArbiter.{h,cpp}`, suite `test_motion_arbiter`.
- **home_required** (val-mvw4). The safety channel's `home_required` is derived from the census's homed on every refresh (`Hub::setHomeRequired` publishes on a change), so a cold start, a force_home and an e-stop that cuts power all read right. Suite `test_valence_device`, VD-HOME-COLD.
- **Bench images boot homed** (val-mvw4). The bench profile (`NUCLEUS_BENCH_NO_MOTOR`, env `flagship_p4_bench`) force-homes at boot and logs it. Release images never do this and never persist homed.
- Catalog etag `c19dff891e8d042d` -> `d5895d9c2c5bd88d` (the `react_ms` desc). The machine catalog encodes 31,169 B, 65 B over the 31,104 B machine budget in `flagship_p4/valence_capacity.cmake`; the 6 accessories still fit the encode scratch.
- Built and host-tested (native 49/49); not flashed yet.

## 0.1.60 (2026-10-19, bench image only)

### For users

- **No more dropped streams.** The machine could disconnect an app in the middle of a stream, once just 2 s after it joined.

### Technical

- **WS idle reaper** (val-ag22). `idleOut()` read `uint32(nowMs - lastRx)` with `nowMs` sampled before the slot walk, so a frame the httpd task stamped a millisecond later wrapped to about 4.29e9 ms and the hub reaped the client. The delta is signed now. Suite `test_ws_port`, WP-07. Bench: three 40 s segment streams at 50 ms knots, 0 slots reaped (0.1.58 reaped three). 0.1.59 was a bench build of the same fix; the release image went from 0.1.58 to 0.1.61.

## 0.1.58 (2026-10-18)

### For users

- **Firmware updates need a press on the machine.** Any app on your network can offer an update, but the machine accepts it only after a PAIR double press within 60 s of the request.
- **Updates wait for the machine to be idle.** An update is refused while anything moves or while motor power is on, and motor power stays off until the update finishes.
- Release firmware holds no update key.

### Technical

- **OTA arm flow** (val-ktal, operator ruling 2026-10-18). `POST /ota/arm` answers 202 with an id and a 60 s window (409 with a reason when refused); `GET /ota/arm?id=` reports pending, approved or expired; `POST /ota?id=` takes the raw image, 403 unless approved, 409 unless idle. One live request, 30 s to start the image after the press, one use, in the hardware-free `OtaArm.h` (suite `test_ota_arm`). A pending request owns the double press, so an approving press never also approves a configure request.
- **Idle gate.** Arm and image answer 409 unless motion is parked (census not busy, `step_q8` 0) and the motor switch is off or faulted. `canClearEstop()` refuses the release while an update is in flight.
- **Bench token path.** The `X-OTA-Token` override compiles only in the bench profile (`NUCLEUS_BENCH_NO_MOTOR`), which skips the press; the idle gate still applies. Measured: the token is absent from `flagship_p4`'s firmware.bin and present in `flagship_p4_bench`'s. `tools/ota.py` runs the arm flow for release images and the token for bench images.
- Port 80 handlers 4 -> 6; client sockets stay 3. About 20 B of new internal BSS.

## 0.1.57 (2026-10-18)

### For users

- **Advanced Penetration moves on the first Start.** From a fresh boot, master speed is 10 % (it was 0, so Start held still), max depth is 100 % (it was 10 %) and min depth stays 0 %. At 10 % it strokes the full window slowly, about 120 mm/s at the default ceiling.

### Technical

- The catalog defaults and `advpat::Settings` change together; the initial `min_depth` bound (100) matches the coupled pair. Catalog etag `30eb939bfbb4d965` -> `91c231e26fc260bd` (max depth) -> `c19dff891e8d042d` (master speed); the wasm check follows.

## 0.1.56 (2026-10-17)

### For users

- **Window and flip without configure.** An app with control access can now set the stroke window and flip. Every limit (jog and input ceilings, rail length, homing style and speed, schedule horizon, e-stop datagrams) still needs configure.
- More settings explain themselves: the pattern library roster, move position, home stroke and the provisioning fields have descriptions, and oscillator amplitude and active say what the value is.
- The built-in machine in Phosphor is named Neutrino.

### Technical

- **Write tiers** (RFC-119 amended 2026-10-17). The stroke window (`0x3000` keys 1, 2) and flip (`0x3030` key 8) drop their floor to control; every other key in those entries rises to configure through schema-field access. VD-TIER-MATRIX, VD-TIER-1b and VD-TIER-3 cover it. Catalog etag moves (Neutrino `30eb939bfbb4d965`).
- **Catalog descs** for the preset roster, jog, the force_home stroke and the provisioning payload (etag `268fb1c2fd233b8d` -> `b16115d6091122d2`, 31,092 B encoded).
- **Neutrino** (the device twin, now `sim/neutrino`, val-7ai). The hub name is Neutrino in WELCOME and DISCOVER; the native exe gains the dev tool channel (`--devtool-port`), per-client fault links and the physical inputs (val-sf7.7); a Wi-Fi drop drains the discovery port (val-6sa).
- `kinetic.pin` -> `ac3348e`, `valence.pin` -> `9b2675b` (spec prose only; `lib/valence` byte-identical).

## 0.1.55 (2026-10-15)

### For users

- **Only configure changes machine settings.** Control drives the machine inside the limits; pause and e-stop work at any access level.

### Technical

- **Write tiers** (val-aq5, Valence RFC-119 draft, operator ruling 2026-10-15). config-set, modes-set, kinetic-set and drive-set move to configure; machine-admin `save_config` and `servo_scan`, and home `force_home` with its stroke, are at configure; `clear_fault`, the home cycle, move, osc-set, the pattern writers and the three c2h streams stay at control. Suites VD-TIER-MATRIX (every writable entry against one table) and VD-TIER-LIVE. Catalog etag `18d4fd5ec0de7e5a` -> `b310da1445ea519a`. `valence.pin` -> `bb9258e`.
