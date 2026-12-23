---
paths:
  - "**"
---

# Where things already are

Orientation, so no agent spends calls rediscovering the shape of the tree.
`repo-layout.md` is the normative twin: where a NEW file goes. This one is
descriptive: where the existing things live. Structural on purpose, so it rots
slowly. For anything finer, ask codebase-memory rather than grepping for
`^class` (see `navigation.md`).

## The tree

| Path | What lives there |
|---|---|
| `flagship_p4/` | The P4 firmware project: motion, the Valence hub, policy, sockets. Pure ESP-IDF |
| `flagship_p4/src/` | HP-core sources and the composition root |
| `flagship_p4/src/hub/` | The Valence hub and its IDF glue: platform shims, the WS port, the UI token, catalog, config |
| `flagship_p4/src/system/` | Board services: on port 80 the shared HTTP server, OTA and the `/diag` archive (the Geiger archive sink); off it, the motor current monitor, the board monitor link, the boot self-check and the log bridge |
| `flagship_p4/src/system/BoardPins.h` | Every P4 pad the Flagship wires, named by function. Plain C macros, because `ulp/lp_quad.c` includes it too. `docs/board-map.md` is its by-function inventory (nets, parts, firmness, what touches each pin) |
| `flagship_p4/src/system/PowerMonitor.h` | The motor current monitor's register layer (U11, INA228 or INA237 on one footprint): identification, calibration, decoding, alert limits; the bus owner (`BusOwner`), the 1 Hz hand-off (`PowerHandoff`) and the V/W pick (`pickPower()`). Hardware-free; suite `test_power_monitor` |
| `flagship_p4/src/system/ValencePower.*` | `PowerMonitor.h`'s IDF host: the private I2C bus and U12's handle on it (`boardMonitorRead()`, `boardMonitorWrite()`, `boardMonitorCommand()`), the +5V hand-off from the monitor's STATUS (`powerFiveVolt()`), the boot-time chip choice, reads and the latched ALERT re-arm, each refused off the bus's owner (`powerClaimBus()`). `app_main` calls `powerBegin()` before motion |
| `flagship_p4/src/system/Supervisor.h` | The P4 to board monitor (U12, CH32V003) link: register ids, block layouts, CRCs, encoders and decoders. C/C++ common subset, shared verbatim with `flagship_ch32v003/`. Contract: `docs/supervisor.md`. Suite `test_supervisor` |
| `flagship_p4/src/system/SelfCheck.h` | The boot self-check table: named checks in the ruling's order, each pass/fail/skipped with a reason; motor power only when every pre-enable entry passed (drive-link is the one post-enable row and never gates; a skipped regen-clamp row does not hold, `skipHolds()`, val-091.76), plus the board-monitor judges over `Supervisor.h` blocks and the pd-source row with the bus window its contract sets (`PdSource.h`). Hardware-free; suite `test_self_check` |
| `flagship_p4/src/system/ValenceSelfCheck.*` | `SelfCheck.h`'s IDF host: holds MOTOR_EN and PRECHARGE_EN low from `app_main`'s first line, runs the checks once after the hub is up, re-logs the summary each minute, and records the drive-link row whenever the drive's probe verdict changes |
| `flagship_p4/src/system/MotorSwitch.h` | The motor switch (U2, TPS48111) as a state machine: off, precharging, on, faulted; the pre-charge window and its derivation, the inrush, EN-node and MOTOR_V+ checks, the fault latch. Hardware-free; suite `test_motor_switch` |
| `flagship_p4/src/system/ValenceMotorSwitch.*` | The door (`.h`, IDF-free: the delegate and the sim call it) and the board host (`.cpp`): the switch task, ADC1's one reader (MSW_IMON, EN_NODE, and THERM handed out by `motorSwitchThermVolts()`), the INA ALERT re-arm, the power bus's one owner from the self-check's verdict on (V and W once a second, handed out by `motorSwitchPower()` for 0x1010), the cut on the calling task under one spinlock, the PD source's verdict (`motorSwitchSetSourceOk()`: refused, it refuses every enable and cuts), and the push of `on` to the arbiter's power gate. `sim/neutrino/src/SimMotorSwitch.cpp` is the twin's host |
| `flagship_p4/src/system/ButtonGesture.h`, `EstopInput.h`, `Thermal.h`, `StatusLook.h` | Hardware-free cores of the board I/O: press / hold acted on release (suite `test_button_gesture`); the E-stop's NC and NO contacts as one debounced reading, the bench mask included (suite `test_estop_input`); the J7 thermistor table and the fan policy (suite `test_thermal`); the machine state and the Flux pair each state shows (suite `test_status_look`) |
| `flagship_p4/src/system/ValenceBoardIo.*` | The BoardIo task, host of `ValenceEstopInput.*` (NC on G39 and NO on G30, sampled first in every pass and published as one atomic byte, `estopInputRead()`; the ESTOP latch and the release refusal are `ValenceDevice`'s), `ValenceGlow.*` (the board's one Flux glue: RMT to the GRBW status pixel on G26), `ValenceFan.*` (LEDC timer 0 on G27, PCNT tach on G38, the fan policy), `ValenceAccessoryIo.*` and `ValencePdSource.*` (the rows below) and `ValenceButtons.*` (HOME on G49 and PAIR on G52: gestures logged and parked, `homeButtonTake()` / `pairButtonTake()`; the bindings are `ValenceDevice::tick()`'s) |
| `flagship_p4/src/system/AccessoryIo.h`, `ValenceAccessoryIo.*` | The accessory headers on the spare LP pads. `AccessoryIo.h` is the hardware-free rule set: the duty clamp, the ESTOP that zeroes every request and wins every race, IO direction once per boot, the AUX gesture slots (suite `test_accessory_io`). `ValenceAccessoryIo.*` is the IDF-free door and the board host on the BoardIo task: pump and EXT PWM on LEDC timer 1, AUX1/AUX2 gestures logged and parked (`accessoryAuxTake()`), IO1-IO5, and the Qwiic bus (`qwiicI2cBus()`, its one master) and header UART (`accessoryUartOpen()`) opened on first use. `motionEstop()` zeroes every output through `accessoryIoEstop()`; nothing is on the wire yet (val-091.71) |
| `flagship_p4/src/system/PdSource.h`, `ValencePdSource.*` | The USB-C PD daughterboard's controller (TPS26750, 0x21 on the Qwiic bus). `PdSource.h` is hardware-free: the SLVUCR7 registers it reads, the active contract's decode, the bus and motion budget a contract sets, the input ceilings' peak model and the verdict (suite `test_pd_source`). `ValencePdSource.*` is its board host on the BoardIo task: joins `qwiicI2cBus()`, polls PD_INT (LPG0), logs every renegotiation and pushes the verdict to the motor switch; `pdSourceAssessNow()` feeds the self-check's pd-source row. Not on the wire yet (val-091.75) |
| `flagship_p4/src/system/ModbusRtu.h`, `AimDrive.h`, `ValenceDriveLink.*` | The drive link to the 60AIM40 over RS485 (U9). `ModbusRtu.h` is a hardware-free Modbus RTU master: CRC, FC 0x03/0x06/0x10 frames, a reply deadline, retries and the inter-frame gap over an injected port. `AimDrive.h` is the hardware-free drive model: the register map by function, the post-enable identity probe, the alarm-code and encoder poll, and the DRV_ALM/DRV_RDY lines with the alarm's latch rule; it only ever reads. Suite `test_drive_link`. `ValenceDriveLink.*` is the IDF-free door (`driveAlarmTake()` is the delegate's) and the board host: HP UART1 in RS485 half-duplex mode (its RTS is DE), the two status pads, the DriveLnk task. A DRV_ALM alarm is the delegate's to latch (ESTOP, cause fault); the link is not on the wire yet (val-091.73) |
| `flagship_p4/src/system/ValenceHomeSense.*` | `BOARD_GPIO_HOME_SENSE` as the arbiter's `HomeSense` seam (`MotionArbiter.h`): pull-down input, a rise that parks an armed seek from the interrupt (`MotionArbiter::homeSenseRose()`), is confirmed by a second read on the planner task and wakes it, the pull-up probe that refuses an undriven line. Absent on the release map. The sim's stand-in is `--home-sense-at` with `--rail-end-at` |
| `flagship_p4/src/system/OtaArm.h`, `ValenceOta.*` | The firmware update on :80. `OtaArm.h` is hardware-free: the one update request, its window, the PAIR double press that approves it and its one use, and the idle gate (suite `test_ota_arm`). `ValenceOta.*` is the IDF-free door (`otaPressTake()` and `otaInFlight()` are the delegate's) and the board host: `POST /ota/arm`, `GET /ota/arm`, `POST /ota`, the bench image's token, the flash writes and the buy |
| `flagship_p4/src/system/ValenceDbg.h` | The DBG marker on G37: `dbgBegin()`, `dbgLevel()` (one store), `dbgPulse(n)`; called from nowhere by default |
| `flagship_p4/src/system/ValenceLogBridge.*` | The Geiger sink that publishes Warn and above on the Valence log channel 0x0008, only from the hub task's drain |
| `flagship_p4/src/hub/ValenceDevice.*` | The delegate and every STATE publisher. Hardware-free: the sim compiles it verbatim |
| `flagship_p4/src/hub/UiTokenTable.h` | The `/uitoken` slot table, rate gate and HMAC derivation, lock injected. Hardware-free: the sim compiles it verbatim; `ValenceUiToken.cpp` is only its board host (spinlock, secret, the :80 route). Suite `test_ui_token` |
| `flagship_p4/src/hub/ValenceLinkPort.h` | One point-to-point binding over a frame pipe (`IFramePipe`), hardware-free: attach on the first frame, detach on silence, a stuck control queue or a changed link epoch, wifi_join handed to the provisioning desk. The serial and BLE bindings are its two pipes |
| `flagship_p4/src/hub/ValenceSerialPort.*` | The Valence serial binding (SPEC §13.5) on the stamp's USB-Serial/JTAG CDC, which the console shares: COBS framing and its pipe in the `.h` (suite `test_serial_provisioning`), the driver install that moves the console onto the driver in the `.cpp`. Live in every mode |
| `flagship_p4/src/hub/ValenceBle.h`, `flagship_p4/components/valence_ble/` | The BLE GATT binding (SPEC §13.4): the hardware-free pipe in the `.h` (the host task's ring, MTU, §5.6 fragments both ways; suite `test_config_mode`), and the NimBLE host over the C6's controller (esp_hosted VHCI) in its own IDF component, kept out of `src` because the bt include set overflows the ULP build's command line. Started only when `LinkMode.h` wants it |
| `flagship_p4/src/hub/LinkMode.h` | The boot route (SPEC §13.1's two routes, §13.4.1 config mode by the gesture or by policy), the advertisement's flags, the policy reboots, when a silent C6 counts as dead (`RadioWatch`), what one PAIR press means in policy config mode. Hardware-free; suite `test_config_mode` |
| `flagship_p4/src/hub/ValenceProvisioning.*` | The `provisioning` desk (0x000F, SPEC §13.9, RFC-116 draft) on a credential binding: every op that arrives there, `wifi_join`'s one join at a time and its deferred ECHO or NACK; hardware-free in the `.h` (suite `test_serial_provisioning`). The `.cpp` is the board station: the Station task owns every join (boot, reconnect, `wifi_join`) and applies the join rule, keeps the saved list in the NVS `nets` blob, and migrates an older image's `sta` blob (else secrets.h) into slot 0 on first boot |
| `flagship_p4/src/hub/NetworkDesk.h` | The saved-network list on the hub task (RFC-116 draft): the one binding gate for every 0x000F op, save/remove/move with the live-network refusal on a network binding, persistence through the station, STATE 0x0017 `networks` (watch) and 0x0018 `network-names` (configure). Hardware-free; neutrino-sim runs it with a RAM twin (suites `test_valence_device` VD-NET, `test_serial_provisioning`) |
| `flagship_p4/src/hub/ValenceDiscovery.*` | The SPEC 13.8 UDP discovery responder: one non-blocking socket on `udp_discovery.port`, polled on the hub task, answering a probe with the 76-byte reply from live hub state. The `.h` core (probe parse, per-source limiter, reply template) is hardware-free, suite `test_valence_discovery`; the sim compiles the `.cpp` verbatim. Its datagram hook is the port's one door for RFC-053's ESTOP datagram |
| `flagship_p4/src/hub/ValenceEstopDatagram.*` | RFC-053's UDP ESTOP, hardware-free: the discovery port's datagram hook admits a 12-byte CRC-checked ESTOP frame per source (replay window one SPEC 11.2 budget, one initiation per repeat interval) and latches through `Hub::latchEstop()`, never answering; its reply-flags hook sets DISCOVER_REPLY bit1 `datagram_estop`. Runtime switch `estopDatagramSetEnabled()` (sim `--no-estop-udp`), build flag `NUCLEUS_ESTOP_DATAGRAM`. Suite `test_estop_datagram` |
| `flagship_p4/src/motion/MotionArbiter.*` | Every motion gate, the window clamp, limit sets and feedforward, emitter and clock injected. Hardware-free: the sim compiles it verbatim; `ValenceMotion.cpp` is only its task host |
| `flagship_p4/src/patterns/` | The two generators, separate rail sources (RFC-093): `ClassicGenerator` and `AdvancedGenerator` on the shared `PatternEngine` scheduler (hardware-free, the sim compiles it verbatim), their settings value and preset store, and `ValencePattern.cpp`, their board task host. Strokes leave as intents through `motionSubmit()` |
| `lib/strokeengine_patterns` | VENDORED StrokeEngine pattern classes, verbatim (`VENDORED.md`); `<Arduino.h>` comes from `flagship_p4/src/patterns/arduino_compat/` |
| `flagship_p4/ulp/` | LP core sources. One directory per project, fixed by the builder |
| `flagship_ch32v003/` | The board monitor's own PlatformIO project (bare metal, ch32v003fun): `src/monitor_core.c` holds every decision and is hardware-free (suite `test_supervisor`), `src/main.c` is the chip glue. The P4 programs it over SWIO; its image ships inside the Nucleus OTA |
| `flagship_p4/sdkconfig.defaults` | Silicon, memory map, PSRAM, radio. Hand-written, tracked |
| `sim/neutrino/` | Neutrino, the device twin: real hub, catalog, device and engine; the native exe (`src/main.cpp`) and the in-process wasm front (`wasm/`) over one `SimCore` (README.md). CMake, never pio |
| `../Kinetic` | The trajectory engine, hardware-free: the sibling checkout, consumed in place and pinned by `kinetic.pin` (canon_lint `kinetic-pin-mismatch`, `kinetic-pin-dirty`). Nucleus compiles only `include/kinetic2` (Kinetic², operator ruling 2026-10-06, `motion-control.md`). Change Kinetic first, then bump the pin; nothing is copied here |
| `lib/geiger`, `lib/flux` | Logging and LED cores (liftable, hardware-free) |
| `lib/valence` | Symlink to the sibling Valence repo, pinned by `valence.pin`. READ-ONLY from here |
| `docs/` | Prose that outlives a run; `docs/flagship-board.md` forwards to the PCB rationale in the Hardware repo |
| `tools/` | Instruments. Mostly gitignored; the tracked ones are named in `.gitignore` |
| `artifacts/` | Per-run output. Gitignored except the anchor |

There is no C6 project and there will not be one: the C6 runs Espressif's
stock hosted slave image (`architecture.md` §2).

## Cores and tasks

The P4 has two HP RISC-V cores and one LP core. The division is doctrine
(`architecture.md` §2): **LP renders edges inside its fence while its lease is
fresh, HP evaluates the plan and runs the hub.**

| Runner | Core | Role |
|---|---|---|
| `app_main` | HP core 0, with the `esp_hosted` SDIO service | Motor power held off first, boot report, subsystem start, the boot self-check last, periodic liveness line (free/maxblock for both heaps, minimum free internal, RSSI and WiFi drops, late stream samples, LP counters, stack high-water, self-check verdict) on the console, and its link and heap subset as GLOG tag `health` into `/diag` |
| `Motion` (`motion/ValenceMotion.cpp`) | HP core 1, priority 6 | The steer: every 1 ms tick reads the arbiter's strip (`motion-control.md`, the planner and the steer) and hands the LP core a velocity, the fence and the lease (`MotionArbiter::steerTick()`). Never touches the engine; stands aside while a home cycle's seek producer steers. Stack `kMotionTaskStackBytes` |
| `Planner` (`motion/ValenceMotion.cpp`) | HP core 1, priority 5 | Owns the engine: drains the intent and tuning queues on arrival or the 1 ms tick, solves the window, runs the home cycle, publishes the strip and the 100 Hz census (`MotionArbiter::planTick()`). At the hub's priority, so a long solve time-slices with the hub; woken by the home sense's interrupt. Stack `kMotionTaskStackBytes`, the deep one (`motion-control.md`) |
| `ValenceHub` (`hub/ValenceHub.cpp`) | HP core 1, priority 5 | The hub, single-task by design (`transport.md` T5), and the one Geiger drain, so the log bridge's sink runs here. Stack `kHubTaskStackBytes` |
| LP emitter (`ulp/lp_quad.c`) | LP | Quadrature edges from a phase accumulator. Its signed edge count is position truth |
| `MotorSw` (`system/ValenceMotorSwitch.cpp`) | HP core 0, priority 5 | The motor switch's host: a 5 ms watch on MSW_FLT_N and the EN node, the pre-charge window, the enable request's INA re-arm, the 1 Hz power read. Stack `kMotorSwitchTaskStackBytes` |
| `BoardIo` (`system/ValenceBoardIo.cpp`) | HP core 0, priority 3 | A 10 ms pass over the E-stop contacts (first), the HOME and PAIR buttons, the status pixel's Flux pump and the fan policy (stepped once a second) and the accessory headers (requests applied, AUX1/AUX2 sampled), and PD_INT (the PD source's events, and its verdict re-judged once a second). Nothing on a motion path: the E-stop reading is the hub task's to latch (`ValenceEstopInput.h`); its direct safety acts are the HOME hold's dead-hub fallback (`ValenceButtons.h`) and the PD source's motor power cut (`ValencePdSource.h`); an ESTOP's accessory cut reaches the pads here, within one pass (`ValenceAccessoryIo.h`). Stack `kBoardIoTaskStackBytes` |
| `DriveLnk` (`system/ValenceDriveLink.cpp`) | HP core 0, priority 2 | A 5 ms pass: DRV_ALM and DRV_RDY sampled and debounced, then one step of the Modbus master (the probe once motor power settles, then the alarm-code and encoder poll, and reads for other tasks from a 4-deep queue). Never waits on the UART: the master takes what the RX ring holds. Its one safety act is handing a DRV_ALM alarm to the hub task, which latches ESTOP. Stack `kDriveLinkTaskStackBytes` |
| `Pattern` (`patterns/ValencePattern.cpp`) | HP core 1, priority 4 | Both generators: wakes when either's half-stroke is due or settings arrive, submits it as an intent. Below the hub and the planner (5) and the steer (6); stack `kPatternTaskStackBytes` |
| `Station` (`hub/ValenceProvisioning.cpp`) | HP core 0, priority 2 | The only caller of `esp_wifi_connect()`. Sleeps on a notification while joined; on boot, a drop or a `wifi_join` runs the esp_hosted RPCs (scan when two or more networks are saved, set the config, connect, wait for an address) and reports the live entry and RSSI to the hub task, which answers, stores and persists. Nothing on a motion path. Stack `kTaskStackBytes` in that file |
| `esp_hosted` / WiFi / lwIP tasks | HP | Owned by the drivers, not by us. Their callbacks are not our task (`transport.md` T5). An ESP_LOG on them runs `ValenceDiag.cpp`'s non-blocking bridge, which copies esp_hosted and WiFi Warn+ lines into Geiger as tag `hosted`; the default event loop runs `main.cpp`'s WiFi handler, which logs each drop (reason, count) and the reconnect time as tag `wifi` |

Every stack size and the measurement behind it live on its constant, never
here. Task stacks are internal RAM (`governance.md` §6).

## One fact, one home (C-1)

Stop grepping for these. They live in exactly one place.

| Fact | Home |
|---|---|
| Firmware version | `FIRMWARE_VERSION` in `flagship_p4/src/hub/valence_config.h` |
| Silicon revision, flash size, PSRAM, ULP reserve, radio pins | `flagship_p4/sdkconfig.defaults` |
| Build entry point, upload port, board id | `flagship_p4/platformio.ini` |
| Every P4 pin number (the C6 SDIO pins excepted, they stay in `sdkconfig.defaults`) | `flagship_p4/src/system/BoardPins.h` |
| The P4 to board monitor message set | `flagship_p4/src/system/Supervisor.h` |
| Wire numbers, CBOR keys, NACK codes, channels | sibling `Valence/spec/registry/registry.yaml` |
| Protocol behavior | sibling `Valence/spec/SPEC.md` |
| This machine's channel allocation | the `ch::` namespace in `flagship_p4/src/hub/ValenceCatalog.h` |
| PCB design rationale and the bench measurements behind it | `../Hardware/flagship/design-considerations.md` |
| Versions, deployment state, milestones, open bugs, rulings | the dev board (`bd`) |

## First moves that are never wasted

1. `bd ready` and `bd list --label area:<subsystem>` for current state. In a
   SUBAGENT run `bd prime` first; SessionStart hooks do not fire for you.
2. `search_graph(query="...")` in codebase-memory for "where is the thing that
   does X", especially when you do not know the symbol name.
3. `get_symbols_overview` (serena) for a file's shape. Never grep `^class`.
4. `python tools/canon_lint.py` before declaring work done. **Baseline is ZERO
   findings.** A finding is a defect, never furniture -- fix it or nothing
   else proceeds.
