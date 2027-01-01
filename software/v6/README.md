# P3c Thermostat Bridge

**Test40 v6** is the current production build for P3c. It uses the same pairing and registration procedures and SmartThings driver as v5. The application passed offline tests. It has not been installed on equipment.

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

## Program a blank P3c

Download the **[v6 full flash image](P3c-Test40-v6-full-0x0.bin)** using GitHub’s Download raw file button. This one 8 MiB file contains the ESP32-C6 bootloader, partition table, initial app selection and Test40 v6. Write it **once at 0x0**. All remaining flash space is blank, including pairing and settings storage. No earlier firmware is required.

**Use only on a blank 8 MiB ESP32-C6 P3c.** Writing this image overwrites all flash contents. For a paired board, stop here. If you only need to reset the pairing, use the [factory reset instructions](../../Install.pdf) instead.

1. Complete the assembly and power checks. Keep all four J1 terminals empty for the entire USB session. Use a verified J2 data cable and a stable 3.3 V rail. Keep SmartThings scanning closed.
2. Download the binary and compare its SHA-256 with [SHA256SUMS.txt](SHA256SUMS.txt). On Windows use `Get-FileHash ./P3c-Test40-v6-full-0x0.bin -Algorithm SHA256`. On macOS or Linux use `shasum -a 256 P3c-Test40-v6-full-0x0.bin`.
3. With [esptool 5](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/installation.html) installed, run the following from the download directory. Substitute the board’s actual serial port for `PORT`. Check that the first command identifies an ESP32-C6 with 8 MB flash **before** running the second. Stop for a mismatch, protected device or unknown flash contents.

~~~sh
esptool --chip esp32c6 --port PORT flash-id
~~~

~~~sh
esptool --chip esp32c6 --port PORT write-flash 0x0 P3c-Test40-v6-full-0x0.bin
~~~

4. Wait for successful hash verification and reset. No separate erase or additional files are needed. If the serial port changes, select it again. With J1 still disconnected, check the status below before proceeding to [installation](../../Install.pdf). The unpaired board will make another join attempt at its next power-up.

See [Espressif’s flash commands](https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/basic-commands.html). This image has been checked offline. A physical blank-board boot is still unverified.

## Build

Install Python 3.10 or later, Arduino CLI and the Espressif board package esp32:esp32@4.0.0. From this firmware directory run the following command.

~~~sh
python build.py
~~~

Use --cli and --config for alternate executable and configuration paths. The build script checks the target, image digest, required features, identity and partition offsets. It never accesses a serial port. Output is build/P3c-Test40-v6-full-0x0.bin. Keep the build directory private. Intermediate files can include local paths.

## Check first boot

Keep J1 empty. At 115200 baud send `?` followed by a newline. Check `board=P3c`, `flash_bytes=8388608`, `commission_rev=6`, `sam_mode=0` and `sam_store_ok=1`. With J1 empty, listening and locked controls are expected. Check trace_rev=40, storage_ok=1, router_role=1 and child_limit=0. After pairing, confirm the hub responds. Do not connect multiple responders to a live bus. Have a qualified professional verify equipment compatibility and installation. Check the actual wall settings if communication is interrupted.

## First installation

For first-time pairing use an unpaired board. With an already paired board, skip Scan nearby and retain the existing device and driver. Keep USB fully disconnected when the equipment leads are attached. Have a qualified installer verify power isolation, wiring and equipment settings. Leave any old bridge disconnected. Never connect a second SAM. Record the wall configuration before running an equipment search. Use the worksheet on page 2 of the installation guide before disconnecting power.

Only for an unpaired board, prepare Scan nearby and tap it on the intended hub immediately after power is restored. An unpaired board starts one steering attempt eight seconds after boot. After joining or reconnecting, allow the wall to finish booting. Allow at least five minutes of normal operation after startup or a missed search. The installer can then run the full equipment search on a compatible wall with no registered accessory. Automatic startup requires a successful hub probe and a clean bus with at least three normal exchanges. For first discovery, the board only answers a valid identity read of 0104 addressed to 9201 from 1F01 or 2001. The last candidate source is available in sam_saved_src after a quiet storage window. A value of 0000 means the source is unknown. Older firmware only saved the reason. An identity response alone cannot unlock controls. The bridge requires 180 seconds without discovery traffic after an early search before it can prepare again. An unanswered provisional registration returns to listening after five minutes plus a clean warmup. A later search needs a new request. An address conflict or unsafe fault inhibits replies.

Review the summary, including any manually configured cooling equipment. Verify SAM at the wall, complete the equipment checks, and allow at least three minutes after the last discovery message for normal status and polling. Verify fresh readings against the wall before testing any controls. A previously registered wall may resume normal polling without a new equipment search.

## Local reset

The optional normally open switch connects TP5 (BOOT/GPIO9) to board ground. Fit the switch with all power disconnected. Keep USB data, power, TX EN and the A/B data terminals out of the reset circuit. Use an insulated, accessible switch. Avoid handling exposed live terminals. Keep BOOT released at power-up and during restart.

Wait at least 20 seconds after power-up. Hold BOOT to ground for at least 3 seconds and no more than 20 seconds, then release for at least one second. Brief gaps up to 120 ms each and 350 ms total are excluded from the three-second hold. Longer gaps start a new hold. A short press, stuck input or missed sampling interval cancels the gesture. A reset request waits up to one minute for a quiet gap outside discovery and active transactions. The board restarts and clears its Zigbee namespace, pairing marker, SAM mode and history, local pause, fault record and restart budget before starting the radio. It retains firmware. The wall equipment list and SmartThings entries are separate. Removing a device from the app alone does not trigger this reset.

## Isolated bench diagnostics

With J1 entirely empty, use a 115200 baud serial terminal and send ? to read commission_rev=6, reset_pin, reset_pending, first_join_attempt, channel, hub_probe and setup state. local_reset=1 means a local reset completed during this boot. A value of 2 means storage failed. SAM mode 0 means pending, 1 means registered and 2 means automatic setup cancelled. Registration requires two completed, echoed normal wall status replies spaced at least one second and less than 25 seconds apart. No live control permission survives reboot. Check sam_live, prepared, awaiting_wall, identity_requests and accepted. The last missed search reason appears as sam_last_miss. The saved reason sam_saved_miss survives reboot when the board has had a quiet opportunity to commit it. Writes are rate limited and sam_store_ok reports storage failure. No raw equipment data is saved.

On an isolated paired board in Listen, !SAM-CANCEL disables automatic discovery until !SAM-SETUP restores pending mode or the board is factory reset. Send commands with an LF terminator. Neither command is needed for a first installation.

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


See the [fault codes](FAULTS.md), [MIT license](LICENSE), [third-party notices](NOTICES.md) and [checksums](SHA256SUMS.txt).


