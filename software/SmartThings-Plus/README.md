# P3c Thermostat Plus

**Recommended for status readings on Test40 v5 and v6.** The stock Zigbee Thermostat driver supports basic controls. Plus adds live equipment readings and the last fault and recovery. It matches only manufacturer `P3cBridge` and model `Thermostat-P3c`. It uses a separate package key from earlier development builds. This source package omits account-specific IDs and any installation links. The placeholders in the profile and Lua must be replaced by packaging with your own registered capabilities.

The driver adds fan settings, outdoor temperature, blower telemetry and a read-only history card. The standard thermostat clusters remain available. Older units using a different identity will not match this fingerprint. Do not remove a working driver or device to install an unverified build.

## What appears on the device

| Reading | Source and behavior |
| --- | --- |
| Room and setpoints | Original thermostat fields on main. Heat 55–80 °F, cool 65–85 °F. Whole-degree Fahrenheit targets and existing 2 °F separation rules apply. |
| Outdoor temperature | A separate temperature card and history on the same device, from the equipment sensor table. |
| Supply air temperature | Optional. Add `-IncludeSupply` to package.ps1 only if the equipment reports a valid supply reading. An empty temperature component can show NaN on Android. |
| Blower speed and reported airflow | Measured RPM and reported CFM. Zero is valid. Requested CFM is excluded. |
| Heat stage | Off, Low, Med, High or N/A. High remains a candidate mapping pending a real observation. |
| Fan mode | Set continuous fan to Auto, Low, Medium or High. Bridge Telemetry abbreviates Medium as Med. |
| Bridge | Init during startup, Online when ready, Retry during recovery, Paused when suspended, Fault for a bus fault, Stale for old wall data and Lost after 90 seconds without a new bridge snapshot. |
| Sensors | Live when all displayed sensor readings are current. A count such as 2/3 indicates fresh readings out of the expected total for outdoor temperature, RPM, CFM and optional supply temperature. Missing readings may leave old numbers visible. Stale means the bridge snapshot expired. |

The driver checks a read-only Zigbee cache every 30 seconds and on refresh. No new equipment polls are requested. A brief recovery between samples can go unseen. Wait for Ready before changing settings. Recovering means the bridge is rebuilding its readings. Check the actual target after it returns. Last fault is historical. This cannot diagnose wiring or confirm that the wall displayed an alarm. Lost Zigbee contact and stale wall data are tracked separately. If the driver itself stops, the app may retain its last values.

## Packaging

Use the SmartThings CLI on PATH or add `-Cli <path-to-smartthings.exe>` to the PowerShell commands. Run these from the directory containing this guide. The local build goes under `build/`. No command in package.ps1 uploads a driver, installs it on a hub or flashes a board.

1. For an offline preview run `./package.ps1`. The preview intentionally uses `localtest00000.bridgeTelemetry`.
2. For the first deployment, verify CLI authentication. With permission to create both capabilities and presentations on your developer account, run `./package.ps1 -Register` once. Save both capability IDs for telemetry and history. The package script applies both IDs to the profile and Lua code. If the presentation step alone failed, check the account first and use `./package.ps1 -CapabilityId <id> -CreatePresentation` if absent.
3. For later builds use `./package.ps1 -CapabilityId <id>`. This only builds locally. If the labels changed, update the registered presentation with `smartthings capabilities:presentation:update <id> --input presentation.json` before uploading the driver. Use the returned ZIP, never the preview. 
4. When ready to deploy, upload the registered package with `smartthings edge:drivers:package --upload <zip>`, assign it to your private channel and install it on the intended hub. Select the optional driver for the existing thermostat under **Driver → Change driver** if offered. Leave the stock driver installed. Do not delete the device or clear pairing. If a switch is unavailable, check fingerprints and installed drivers first.
5. To return to the stock view, select **Zigbee Thermostat** again. For a fresh pairing an installed exact-match driver can take priority over a generic match. Leave Plus uninstalled if you want stock matching by default.

See [SmartThings custom capabilities](https://developer.smartthings.com/docs/devices/capabilities/custom-capabilities) and [device components](https://developer.smartthings.com/docs/devices/device-profiles). Registration requires an authenticated CLI session. A browser redirect error or 401 is an authentication failure. No credentials belong in this package.

## Local checks

Install lupa and pyyaml for Python 3 and run `python tests/run_driver_tests.py`. To exercise the Test40 encoder instead of the sample, pass the path to the compiled snapshot test executable as the first argument. See [license](LICENSE) and [file hashes](SHA256SUMS.txt).
