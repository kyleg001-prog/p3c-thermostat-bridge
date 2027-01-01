# Thermostat Bridge

An ESP32-C6 bridge between a single-zone communicating wall thermostat and a Zigbee-capable SmartThings hub. The wall control continues to manage equipment staging.

**[Start with the illustrated installation and factory reset guide](Install.pdf)**. Copy the original settings into the worksheet on page 2 before disconnecting power or running an equipment search. Keep completed copies private.

| What you need | Where to find it |
| --- | --- |
| P3c board | [KiCad files, fabrication and parts](hardware/) · [Assembly and bench tests](hardware/Assembly-26/Assembly.pdf) |
| Test40 v6 · current production build | [Source and build instructions](software/v6/) · [Full flash · 8 MiB](software/v6/P3c-Test40-v6-full-0x0.bin) |
| Test40 v5 · field-tested baseline | [Source and build instructions](software/v5/) · [Full flash · 8 MiB](software/v5/P3c-Test40-v5-full-0x0.bin) |
| Recommended driver for status readings | [P3c Thermostat Plus for SmartThings Edge](software/SmartThings-Plus/) |

### Choosing a version

**v6 is the current release.** It shortens recovery after certain interrupted changes. It passed offline tests and still needs field validation. Neither version repeats an interrupted command automatically.

**v5 was tested on one single-zone system with a Carrier Infinity Touch thermostat.** We verified fresh SmartThings pairing, first-time System Access Module (SAM) registration and temperature changes. Compatibility with other equipment and firmware versions is unconfirmed.

For a **blank P3c**, use one full image at **0x0**. It includes everything required to initialize flash. **This overwrites the entire chip, including pairing and settings.** Keep J1 empty whenever USB is connected. Follow the version-specific instructions above. [Verify downloads](SHA256SUMS.txt) before use.

### SmartThings

The stock **Zigbee Thermostat** driver handles basic thermostat operation. For current bridge status, fault history, recovery, outdoor temperature, fan speed selection, airflow and heat stage, we recommend **P3c Thermostat Plus**. Package it with your own SmartThings capabilities. You can change drivers without removing the paired device. Wait for **Ready** before sending another change. Check the wall if the app and thermostat disagree.

### Compatibility and support

This independent project is unaffiliated with the equipment and platform manufacturers. Compatibility with specific equipment or firmware cannot be guaranteed. The bridge can send real HVAC commands. Have a qualified installer verify equipment requirements, suitability and wiring. Disconnect all four bus leads before using USB. Read the [safety and support notes](DISCLAIMER.md).

For prebuilt spare board availability, email **kyleg001@gmail.com**. Assistance is limited to available time. Please keep credentials, device identifiers and unredacted logs out of requests.

### License

The [MIT license](LICENSE) covers original project work. Third-party software and design assets retain their own terms. See the dependency notices for [v5](software/v5/NOTICES.md) and [v6](software/v6/NOTICES.md).
