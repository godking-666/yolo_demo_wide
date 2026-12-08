eth_udp_core: Ethernet/ARP/IPv4/UDP packet transport

Run: python test_ethernet/core_test.py
Results: test_ethernet/core_build/core_result.json and core_run.log
Test expectations are built with Python struct/checksum and zlib.crc32,
independently of the Verilog implementation. No PDS or board run is implied.

RX accepts Ethernet II, local unicast IPv4, IHL=5, no fragments, protocol UDP,
local IP/UDP port, length 1..MAX_PAYLOAD. It verifies Ethernet FCS, PHY error,
IPv4 checksum, and any nonzero UDP checksum including the pseudo-header.
UDP checksum zero is permitted for IPv4. Zero payload, VLAN, IP options and
fragments are discarded. Ethernet padding is not delivered to the application.
ARP replies require exact target IP and Ethernet/IPv4 address format.
The source endpoint accompanies every accepted application packet.

TX captures metadata at the first valid/ready handshake and accepts gaps in
the application byte stream. Only a complete length/last-consistent packet is
sent; incorrect early/late last is discarded. TX adds padding, FCS and at least
12 GMII byte times of interframe gap. UDP checksum is zero on transmitted IPv4.
Each application packet must eventually provide last or reset the endpoint.
The TX header/RAM byte selection is registered before the CRC32 update. The
last preamble cycle prefetches byte zero; subsequent bytes and the final-byte
marker advance every DATA cycle, keeping preamble/data/FCS contiguous. Fixed
header field slices avoid frame-index-controlled variable byte selectors.

There is one RX packet buffer. An incoming frame that starts while it is owned
by the clk domain is dropped in its entirety, including if ownership returns
during its preamble. This is intentional; the reliable tunnel retries packets.
This endpoint does not promise line-rate packet acceptance or lossless UDP.

CDC ownership and constraints:
- rx_req_toggle publishes a completed, FCS-verified RX packet. rx_req_sync1/2
  synchronize that toggle to clk. u_rx_ram.mem and rx_frame_bytes remain stable until
  clk returns rx_ack_toggle, synchronized by rx_ack_sync1/2 into rx_clk.
- clk reads the dual-clock, distributed RX packet memory only after ownership.
  It never samples live streaming bytes. No word may be overwritten during
  parsing or app backpressure. rx_frame_bytes is bundled stable metadata.
- The fixed u_rx_ram/rdata output is the common boundary for both parser and
  application reads. The full-width read-range guard remains in the parent.
  A clock-qualified constraint through this output can bound the RX-clock RAM
  data crossing without changing the local read-address timing requirements.
- The first synchronizer stages are the asynchronous control endpoints.
  Constrain those CDC paths appropriately. Keep the stable memory/metadata
  timing paths visible or explicitly bound them; do not blanket-false-path
  all RX-to-TX paths and claim the bundle timing is verified.
- Integration must drive both resets from a common asynchronous assertion
  source and independently synchronize release in each clock domain. This core
  uses rx_resetn only in rx_clk, and resetn only in clk. The already-synchronized
  resets must not be combined again. Resetting just one mailbox endpoint is
  outside the supported interface contract.
- app_tx_ready/app_rx_valid are zero during reset. An interrupted TX packet
  cannot escape as a partial Ethernet frame before full app storage; a link
  reset during physical TX may of course truncate a frame. The peer must retry.
  After reset, a remaining tail with the original full length is dropped at
  last; the next complete retransmission is accepted.

Both packet memories explicitly request syn_ramstyle="select_ram". Hardware
timing, resource inference and physical RGMII/PHY behavior still require PDS
and board verification. This core contains no PHY management or RGMII IO.
