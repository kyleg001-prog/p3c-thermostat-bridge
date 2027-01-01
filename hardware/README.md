# P3c hardware

[Open the KiCad 10 project](P3c.kicad_pro) · [PCB](P3c.kicad_pcb) · [Schematic](P3c.kicad_sch) · [Assembly and bench tests](Assembly-26/Assembly.pdf)

Keep the project, local symbol library, footprint folder and tables together. Use standard KiCad 10 libraries. The optional third-party ESP32 module STEP model is omitted. To enable that 3D view, obtain the module model from its supplier and place it beside the project as `ESP32-C6-WROOM-1.STEP`. Its absence does not change the electrical design or pads.

| Task | Files |
| --- | --- |
| Order a bare board | [Fabrication archive](P3c-bare-Gerbers.zip) or [individual layers](Fab/) |
| Order top-side assembly | [SMT archive including paste](Assembly-26/P3c-SMT26.zip), [assembly BOM](Assembly-26/BOM.csv) and [placements](Assembly-26/CPL.csv) |
| Finish by hand | [Hand-fit parts](Hand-fit-for-26.csv), [full BOM](BOM.csv) and [power review](Power-design.md) |
| Check connections | [Netlist](connections.csv) and [pad map](pad-map.json) |

![P3c component view](Top.png)

Confirm 26 factory placements. Both rows of 14 module contacts should align and the antenna should overhang the PCB edge by about 6.3 mm. Verify panel clearance. Check U1, U2 and U3 pin 1 at upper left in top view. D1, D2 and D5 cathodes face up. D4 faces right. D3 is bidirectional. Have the assembler flag any discrepancy before production.

Leave J1, J2, C5, R9 and L1 for hand assembly. Keep TX EN open for initial checks. Inspect under L1 for a hidden solder bridge if 3V3 is low. Follow the assembly tests before enabling TX. See the [installation and reset guide](../Install.pdf) for a tested, preprogrammed board.
