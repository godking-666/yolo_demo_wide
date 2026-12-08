PHY / RGMII implementation and verification (2026-11-13)

Latest physical timing update: eth_rgmii_io now uses a regional RX clock,
600ps named zero-hold input elements, and 12mA TX drive. Isolated PDS2025
post-route IO checks pass both corners with unchanged external budgets.
See phy_io_probe/physical_timing_review.txt for measured comparisons and
the limits of the clock-convergence diagnostic review. Full-design final
timing/bitstream acceptance is recorded separately by the parent workflow.

Files: source_demo/ethernet/eth_phy_init.v, eth_rgmii_io.v; fdc/ethernet.fdc.
Parent hierarchy must be u_ethernet.u_phy and u_ethernet.u_io.
eth_phy_init: clk is always-running 125 MHz; restart normally tied to 0.
No KEY0 or CPU reset is connected to the PHY manager. FPGA configuration
initial values hold PHY reset for 10ms, then wait 50ms before MDIO commands.
This preserves an already negotiated link across ordinary CPU KEY0 resets.

PHY management verifies RTL8211F ID 001c:c916, enables both 2ns internal
delays using read-modify-write and readback, disables 10/100 and PAUSE
advertisements, advertises 1000BASE-T full duplex, disables EEE/ALDPS, and
restarts autonegotiation. ready means configuration completed and verified;
link_up additionally requires real-time link, 1000 Mb/s and full duplex.
MDIO turnaround failure or configuration readback mismatch fails closed.
No cable/link is a normal link_up=0 condition, not a fault.

Address policy: scan 1..7 first, then use address0 only as a fallback on this
single-PHY board. Supplied documents do not reveal the actual strap resistor
population. The PHY datasheet Table11/Table37 says address0 broadcast responds
by default, but strap000 latching of the first non-zero address is disabled by
default. Thus scanning only1..7 could miss a valid strap000 board. Do not use
this fallback unchanged on a multi-PHY MDIO bus.

The IO module uses PDS GTP_IDDR_E1 SAME_PIPELINED and GTP_ODDR_E1 SAME_EDGE.
No extra TX IODELAY/phase-shift PLL; RX has the 600ps physical compensation
described above. Both RX control phases are
decoded so GMII RX_ER reaches the MAC. The forwarded TX clock continues in
MAC reset. This design intentionally supports gigabit full duplex only.

Run from PowerShell:
  powershell -ExecutionPolicy Bypass -File test_ethernet/run_phy_tests.ps1
Requires iverilog/vvp and the installed PDS2025 primitive simulation library.

Verified tests:
- MDIO pin-level behavioral PHY: scan at address3 and address0, ID check,
  full Clause22 preamble/ST/OP framing, delay read-modify-write and readback,
  advertisement registers, EEE-off indirect MMD commands, link/speed/duplex
  polling, link loss/recovery, missing-turnaround fault, explicit restart,
  bad delay readback, and no-PHY scan exhaustion.
- 511 consecutive DDR loopback bytes using unmodified PDS2025 vendor models,
  with RX clock delayed2ns in the testbench: low/high nibble pairing,
  TX_EN/RX_DV, TX_ER/RX_ER, reset suppression, and uninterrupted TXC.
  The vendor ODDR model includes a full-word pipeline; the scoreboard accounts
  for its documented model behavior and the IDDR alignment pipeline.
- Warnings about implicit lsync_rst/lsync_set come from the installed vendor
  primitive models, not these new RTL files. Vendor files were not modified.

Limits: isolated PDS compile/place-route/STA was performed as detailed above;
these functional test results alone do not sign off the complete design.
No board/link test was run here.
RGMII loopback is a digital functional check, not analog/PVT timing proof.
ethernet.fdc includes DDR both-edge setup/hold budgets. PCB +/-0.2ns skew and
nominal PHY2ns delay are explicit engineering assumptions pending actual
PDS path/clock report review and board measurements. Do not call this timing
signoff. Keep the new TX/RX clocks out of blanket asynchronous exceptions
that would suppress external timing or FIFO CDC route bounds.

References checked:
- D:/riscv/100K200KMINI/盘古MINI系列开发板硬件指导手册_V1.3.pdf p29:
  all RGMII pins, MDC A25, MDIO E21, PHY reset G25. These pins do not overlap
  the existing yolo_demo.fdc assignments. Rendered page: phy_board_p29.png.
- RTL8211F(I)-CG/RTL8211FD(I)-CG datasheet Rev1.4: p17/Table11 address
  behavior; p30 reset; p36-40 advertisement; p44 PHYCR1; p45-46 PHYSR;
  p57/Table59 MDIO timing; p60/Table60 RGMII timing. Render: phy_timing_p60.png.
- Linux primary source, rtl8211f_config_rgmii_delay and register definitions:
  https://github.com/torvalds/linux/blob/master/drivers/net/phy/realtek/realtek_main.c
  Page0xd08, reg0x11 bit8 TX delay and reg0x15 bit3 RX delay; both2ns.
