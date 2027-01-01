# P3c • power design review

**Bench candidate, 15 December 2026.** The design target is 300 mA continuous on the 3.3 V rail. The field source, actual Zigbee current waveform, fault current and surge environment have not been measured. The protection design is provisional.

## L1 revision

Use [Würth 74404064330](https://www.we-online.com/components/products/datasheet/74404064330.pdf), 33 µH WE-LQS 6045. Rated at 1.8 A with 2 A typical saturation current and 120 V DC operating limit. Confirm pulsed operation, thermals and saturation on a prototype. The reservoir model below does not simulate switching.

## Automatic supply selection

D4 and D5 have their cathodes tied to VIN. The higher available input supplies U3. No source jumper, switch or firmware is needed. D4 blocks the field voltage from J2 pin 1 under normal conditions. D5 keeps the programmer from charging C5. R10 (2.2 kΩ) drains leakage from pin 1. A shorted D4 would defeat reverse blocking. Do not depend on the diodes for electrical isolation or single-fault protection.

Use **one source at a time** as planned. Disconnect J1 entirely before PC programming. Verify the USB cable order against the J2 row below. All grounds share terminal C. A charged C5 can keep the board live after disconnection. Check TP14 relative to TP15 before servicing.

| J2 pin | Signal | Use |
| --- | --- | --- |
| 1, square pad | BENCH5 | Regulated 5 V input |
| 2 | D− | Native USB to GPIO12 through R4 |
| 3 | D+ | Native USB to GPIO13 through R5 |
| 4 | GND | Programming return |
| 5 | NC | Unconnected. Leave this pin exposed |

TP1 is EN (active-low reset) and TP5 is BOOT (GPIO9). Both are separate top-side test pads. Check the [netlist](connections.csv) before probing.

For one shared programming cable, select [JCD MC Store · USB M to 4P](https://www.aliexpress.us/item/3256811896840525.html). The photo shows a USB-A plug and a single black DuPont 4P female housing. J2 requires a 2.54 mm pitch. Confirm the fit and check continuity from USB-A pins 1 through 4 with both ends unplugged. The seller lists red, white, green and black for +5 V, D−, D+ and GND respectively. Follow the measured signals if colors vary.

Fit the socket over **J2 pins 1–4** with +5 V at the square pad. Keep pin 5 visible. The unkeyed socket can slide over by one pin or go on backwards. Check alignment before connecting the PC.

Use a short USB data pair and common return. With an external regulated supply on pin 1, leave the PC cable VBUS disconnected. The header has no USB connector, power negotiation or current limiting. Never apply thermostat voltage to it.

At 0.5 A and 25 °C the [Nexperia PMEG10010ELR-Q](https://assets.nexperia.com/documents/data-sheet/PMEG10010ELR-Q.pdf) has a 0.71 V maximum drop under the stated pulsed test. At exactly 5.00 V that leaves 4.29 V. At 4.75 V it leaves only 4.04 V before cable loss. The [LMR16006](https://www.ti.com/lit/ds/symlink/lmr16006.pdf) operates from 4 to 60 V. Verify startup and radio bursts at U3 pin 5 with the actual harness. The 25 °C maximum leakage spec of 150 nA at 100 V gives 0.33 mV across R10. Leakage rises sharply with temperature. Measure pin 1 under field supply on an isolated bench without a PC.

## Field branch

J1 D → F1 → fused AC node → R9 → D1 → C5 positive → D5 → U3. The return is C. D3 is a shunt from the fused node to C, before R9. D3 sees both polarities and needs the **CA** suffix. A/B pass directly to the transceiver. D3 does not protect the data lines.

| Part | Proposed choice | Design basis |
| --- | --- | --- |
| F1 | [Littelfuse 0454.375MR](https://www.digikey.com/en/products/detail/littelfuse-inc/0454-375MR/5452972) | 375 mA time delay, 125 VAC. The 451/453 KiCad land pattern matches the 454 pad dimensions. |
| D3 | [Vishay SMBJ43CA](https://www.vishay.com/docs/88392/smbj.pdf) | 43 V standoff, 47.8–52.8 V breakdown, 69.4 V maximum clamp at 8.6 A under the specified pulse conditions. |
| R9 | [Vishay AC01-CS](https://www.vishay.com/docs/28909/acxxcs.pdf), [10 Ω axial AC01000001009JACCS](https://www.digikey.com/en/products/detail/vishay-beyschlag-draloric-bc-components/AC01000001009JACCS/6006013), 5%, 1 W | Limits charging current. Confirm 0.199 J startup capability with the supplier and actual waveform. Check heat and mounting clearance. |
| C5 | [Panasonic EEU-FR1J181](https://industrial.panasonic.com/ww/products/pt/aluminum-cap-lead/models/EEUFR1J181) | 180 µF ±20%, 63 V, diameter 10 mm, length 20 mm, 5 mm lead pitch. Check low-frequency ripple rating and lifetime. |

At 30 VAC a sine wave peaks at 42.43 V, leaving just 0.57 V to D3 standoff. Verify actual crest voltage with high line and light load. Do not assume 30 VAC is a measured upper bound.

## Fuse and inrush

The [454 data sheet](https://www.littelfuse.com/assetdocs/fuse-452-and-454-datasheet?assetguid=8c87aa93-80a7-4ea8-8749-a19ba03901c2) gives nominal melting I²t of 0.101 A²s and 50 A breaking capacity at 125 VAC for this rating. The 300 A DC figure is inapplicable. A 75% normal-load screen at room temperature gives 281 mA RMS before further temperature derating. At 300 mA **output** the highest modeled fuse current was 157 mA RMS. The input is pulsed, so sizing by average DC current can be misleading.

For an empty 221 µF equivalent capacitance including tolerance and input ceramics, 42.43 V step and 9.5 Ω minimum R9, the ideal no-load RC estimates are 4.47 A initial current, 0.02094 A²s from C·V²/(2R) and 0.199 J energy in R9. This is about 20.7% of nominal melting I²t. The [Fuseology guide](https://www.littelfuse.com/assetdocs/fuseology-selection-guide?assetguid=e0a12d55-c89a-4e06-94e0-9fe3281f889f) gives a 22% screening value for 100,000 pulses spaced at least 10 s apart. The model uses 94.2% of this 0.02222 A²s budget. The ideal step starts at 189 W and current decays with a 2.10 ms time constant. Vishay’s 1.2/50 µs impulse curves do not qualify this charging waveform. This comparison applies to startup only. It excludes load startup, hot restarts, surge current through D3 and repetitive 60 Hz heating.

A 375 mA fuse does not open at exactly 375 mA. At twice rated current the published interval spans 1–60 s. Verify the available fault current and upstream protection without shorting furnace wiring. A limited fault may heat R9 or D3 before F1 opens. Check coordination for D3 short, reservoir short and D1 failure on protected bench equipment. R9 is not in the D3 discharge path.

## Surge limits

D3 alone can exceed both U3's 60 V operating limit and C5's 63 V rating. For a screening calculation, assume 69.4 V rectangular voltage at the fused node, initial reservoir voltage 42.43 V, 9.5 Ω and 144 µF. Using V(t) = 69.4 − (69.4 − 42.43) exp(−t/RC), VRAW reaches 44.3 V at 100 µs, 50.7 V at 500 µs and 56.4 V at 1 ms. At 1.5 ms it reaches 60.4 V. VRAW is upstream of D5. Measure actual VIN at U3.

This calculation is conditional on the voltage waveform. It is not a TVS energy rating, a compliance test or proof against longer surges. An approximately 1.44 ms plateau at that level would reach 60 V at VRAW, and 1.97 ms would reach 63 V at C5. Real source impedance, TVS current, temperature, layout inductance and capacitor ESR matter. Check both input polarities, peak voltage at U3, fuse stress and TVS pulse energy against a specified transient environment. No sustained overvoltage cutoff is present.

## Reproducible load screen

Run `python power_check.py` to regenerate `power-corners.csv`. Each of six load profiles uses 81 combinations of 20/24/30 VAC, 60 Hz, source resistance 0/2/5 Ω, R9 9.5/10/10.5 Ω and C5 144/180/216 µF. Assumptions include 1.2 Ω cold F1, 0.8 V D1, 0.6 V D5, a precharged reservoir and 75% constant conversion efficiency. Results are from the last of 12 cycles using 4,000 steps per cycle. UVLO marks modeled VIN below 4 V. The model excludes switching dynamics, mains distortion, transformer saturation, thermal drift and radio timing. The burst case is illustrative, with 2 ms at 500 mA each cycle and 200 mA otherwise.

| 3.3 V load | Cases above VIN threshold | Max F1 RMS | Max R9 power | Lowest VIN among passes |
| --- | ---: | ---: | ---: | ---: |
| 100 mA | 81/81 | 55 mA | 0.031 W | 22.76 V |
| 200 mA | 81/81 | 103 mA | 0.111 W | 19.43 V |
| 300 mA | 81/81 | 157 mA | 0.258 W | 15.87 V |
| 200 mA with bursts | 81/81 | 121 mA | 0.153 W | 18.08 V |
| 500 mA sustained | 77/81 | 344 mA | 1.19 W | 7.26 V |
| 600 mA sustained | 66/81 | 433 mA | 1.97 W | 5.71 V |

Even some voltage passes exceed thermal limits. At 300 mA the highest modeled input was 3.14 VA. Verify actual spare transformer capacity, heating under asymmetric half-wave loading, true RMS current, rail ripple, cold start and communication stability before field use. If continuous demand approaches 500 mA, redesign the input stage before increasing the fuse rating.
