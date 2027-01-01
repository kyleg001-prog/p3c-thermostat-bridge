# P3c Thermostat Bridge

**Test40 v6** is the current production build for P3c. It keeps v5 pairing, registration and SmartThings compatibility. The application passed offline tests. It has not been installed on equipment.

## Recovery after an acknowledged change

An isolated receive error between acknowledged steps cancels the remaining command. The bridge waits 5–8 seconds before resuming its normal startup checks. This is the minimum listening period. The wall must also supply fresh status traffic, clean bus exchanges and two matching pairs of readings. The four recovery reads can use shorter spacing. An incorrect, old or missing reading cannot serve as confirmation of the requested change.

This path applies to a registered, live accessory with no outstanding request or reply. It requires one small loss after an acknowledgment in P3 or P5. A second loss or an oversized fragment restores a longer wait. Missing acknowledgments, rejected frames, discovery and address conflicts retain their safeguards. The bridge never replays the command. The USB counter `short_controls` records shortened starts. Plus shows Backoff for both short and normal waits.

In simulated tests the bridge returned to Ready in 18–24 seconds. These timings depend on wall traffic. The tests cover a changed target, an unchanged target, a cancelled second mode message, a split CRC error, additional damage and loss of the acknowledgment.

## Compatibility

- P3c hardware only, with an ESP32-C6, 8 MiB flash and the matching Zigbee layout. The app uses GPIO1 for RX, GPIO0 for TX and GPIO2 for transmit request.
- An unpaired board makes one steering attempt per boot across channels 11 through 26. An already paired board resumes its saved network. A missing network record on a previously paired device does not authorize a new join.
- A previously registered System Access Module (SAM) resumes after directed status requests. New boards start with registration pending. There is no ten-minute deadline. A pending bridge listens for new wall searches after a successful hub check. It never initiates a search.
- The manufacturer string is `P3cBridge` and the model is `Thermostat-P3c`. An older exact-match driver may not recognize this identity. Check the device details before enabling routines.
- The bridge can issue real HVAC commands. Compatibility with any particular equipment or firmware is unconfirmed. This is an independent project. Assistance is limited to available time.

For an existing compatible board, the [v6 application](P3c-Test40-v6-app-0x10000.bin) targets app0 at 0x10000. See [the installation guide](../../Install.pdf).

## Build

Install Python 3.10 or later, Arduino CLI and the Espressif board package esp32:esp32@4.0.0. From this firmware directory run the following command.

~~~sh
python build.py
~~~

Use --cli and --config for alternate executable and configuration paths. The build script checks the target, image digest, required features, identity and partition offsets. It never accesses a serial port. Output is build/P3c-Test40-app-0x10000.bin. Keep the build directory private. Intermediate files can include local paths.

## Before any hardware test

Disconnect all four J1 leads before attaching USB. Use only a verified P3c with a matching bootloader, partition table and active app0 at 0x10000. The application file alone cannot initialize a blank device. Do not erase a working board or copy pairing data between boards. Verify the image digest after an update.

With J1 empty, listening and locked controls are expected. Check trace_rev=40, storage_ok=1, router_role=1 and child_limit=0. After pairing, confirm the hub responds. Do not connect multiple responders to a live bus. Have a qualified professional verify equipment compatibility and installation. Check the actual wall settings if communication is interrupted.

## First installation

For first-time pairing use an unpaired board. With an already paired board, skip Scan nearby and retain the existing device and driver. Keep USB fully disconnected when the equipment leads are attached. Have a qualified installer verify power isolation, wiring and equipment settings. Leave any old bridge disconnected. Never connect a second SAM. Record the wall configuration before running an equipment search. Use the worksheet on page 2 of the installation guide before disconnecting power. Use the worksheet on page 2 of the installation guide before disconnecting power.

Only for an unpaired board, prepare Scan nearby and tap it on the intended hub immediately after power is restored. An unpaired board starts one steering attempt eight seconds after boot. After joining or reconnecting, allow the wall to finish booting. Allow at least five minutes of normal operation after startup or a missed search. The installer can then run the full equipment search on a compatible wall with no registered accessory. Automatic startup requires a successful hub probe and a clean bus with at least three normal exchanges. For first discovery, the board only answers a valid identity read of 0104 addressed to 9201 from 1F01 or 2001. The last candidate source is available in sam_saved_src after a quiet storage window. A value of 0000 means the source is unknown. Older firmware only saved the reason. An identity response alone cannot unlock controls. The bridge requires 180 seconds without discovery traffic after an early search before it can prepare again. An unanswered provisional registration returns to listening after five minutes plus a clean warmup. A later search needs a new request. An address conflict or unsafe fault inhibits replies.

Review the summary, including any manually configured cooling equipment. Verify SAM at the wall, complete the equipment checks, and allow at least three minutes after the last discovery message for normal status and polling. Verify fresh readings against the wall before testing any controls. A previously registered wall may resume normal polling without a new equipment search.

## Local reset

The optional normally open switch connects TP5 (BOOT/GPIO9) to board ground. Fit the switch with all power disconnected. Keep USB data, power, TX EN and the A/B data terminals out of the reset circuit. Use an insulated, accessible switch. Avoid handling exposed live terminals. Keep BOOT released at power-up and during restart.

Wait at least 20 seconds after power-up. Hold BOOT to ground for at least 3 seconds and no more than 20 seconds, then release for at least one second. Brief gaps up to 120 ms each and 350 ms total are excluded from the three-second hold. Longer gaps start a new hold. A short press, stuck input or missed sampling interval cancels the gesture. A reset request waits up to one minute for a quiet gap outside discovery and active transactions. The board restarts and clears its Zigbee namespace, pairing marker, SAM mode and history, local pause, fault record and restart budget before starting the radio. It retains firmware. The wall equipment list and SmartThings entries are separate. Removing a device from the app alone does not trigger this reset.

## Isolated bench diagnostics

With J1 entirely empty, use a 115200 baud serial terminal and send ? to read commission_rev=6, reset_pin, reset_pending, first_join_attempt, channel, hub_probe and setup state. local_reset=1 means a local reset completed during this boot. A value of 2 means storage failed. SAM mode 0 means pending, 1 means registered and 2 means automatic setup cancelled. Registration requires two completed, echoed normal wall status replies spaced at least one second and less than 25 seconds apart. No live control permission survives reboot. Check sam_live, prepared, awaiting_wall, identity_requests and accepted. The last missed search reason appears as sam_last_miss. The saved reason sam_saved_miss survives reboot when the board has had a quiet opportunity to commit it. Writes are rate limited and sam_store_ok reports storage failure. No raw equipment data is saved.

On an isolated paired board in Listen, !SAM-CANCEL disables automatic discovery until !SAM-SETUP restores pending mode or the board is factory reset. Send commands with an LF terminator. Neither command is needed for a normal upgrade.

| Reason | Meaning |
| --- | --- |
| no-identity-query | Installer traffic seen without a directed primary identity request |
| hub-unconfirmed | Hub check outstanding or network down |
| address-in-use | Accessory or diagnostic address in use |
| inhibited | Setup unavailable or paused |
| bus-warming / no-clean-gap | No qualifying clean interval before discovery |
| rx-damage | Receive counters changed before the request |
| unexpected-source / unexpected-query | Wrong sender or request format |
| no-wall-status | Provisional identity received no qualifying status confirmation |
| reply-lost / fault | Reply interrupted or bridge stopped |


## Offline checks

From this directory, compile each test separately with a C++17 compiler. The tests exercise commissioning, recovery, timing and control interlocks. The last executable produces a sample for driver tests.

~~~sh
c++ -std=c++17 -Itests/mock tests/sam_store_test.cpp -o storage-test
./storage-test
c++ -std=c++17 tests/setup_test.cpp -o setup-test
./setup-test
c++ -std=c++17 tests/p3c_recovery_test.cpp -o recovery-test
./recovery-test
c++ -std=c++17 tests/p3c_router_test.cpp -o router-test
./router-test
c++ -std=c++17 tests/edge_test.cpp -o snapshot-test
./snapshot-test
~~~

See the [fault codes](FAULTS.md), [MIT license](LICENSE), [third-party notices](NOTICES.md) and [checksums](SHA256SUMS.txt).


