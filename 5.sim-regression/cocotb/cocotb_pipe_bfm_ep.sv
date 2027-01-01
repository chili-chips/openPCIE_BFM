// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause
//
// cocotb_pipe_bfm_ep: our BFM's endpoint model at the PIPE, for
// test_pipe_ep.py (README.md, Endpoints at the PIPE).
//
//   cocotb RC MAC (dn_*) -> pipe_phy_core -> line -> pipe_phy_core (up_*)
//     -> cocotb_pipe_fault -> pipe_mac_adapter -> PIPExN__pcieVHost, node 1
//
// The line and both PHYs are cocotb_pipe_link. The endpoint's MAC is
// pipe_mac_adapter: its Rate follows the model's Gen2ClkSel. up_* are its
// PIPE signals as its PHY sees them, for the endpoint's PipeChecker.
// gen2: both MACs at 5.0 GT/s, so the bench runs PCLK at 250 MHz.
// ep_dn_*: the RC -> EP TLPs the model's Data Link Layer took, on pclk
// (its dll_rx_* tap, 8 bytes a PCLK, byte 0 in [7:0]).
// Planted bugs (run-mutants.sh): fault_lane, fault_eieos (cocotb_pipe_fault),
// fault_rate: the model's Gen2ClkSel never reaches the MAC.

module cocotb_pipe_bfm_ep
  import openPCIE_BFM_pkg::*;
#(
    parameter int LANES = 1
) (
    input  logic                 pclk,
    input  logic                 rst_n,
    input  logic                 ep_rst_n,
    input  logic                 cut,
    input  logic                 gen2_bad,
    input  logic                 rcvr_present,
    input  logic                 fault_lane,
    input  logic                 fault_rate,
    input  logic                 fault_eieos,
    input  logic                 line_py,      // the line in cocotb (cocotb_pipe_link)
    input  logic [LANES*18-1:0]  py_to_up,
    input  logic [LANES*18-1:0]  py_to_dn,
    output logic [LANES*18-1:0]  line_dn_tx,
    output logic [LANES*18-1:0]  line_up_tx,
    output logic                 gen2,

    // RC MAC
    input  logic                 dn_mac_reset,
    input  logic [          1:0] dn_powerdown,
    input  logic                 dn_rate,
    input  logic                 dn_tx_detect_rx,
    input  logic [    LANES-1:0] dn_tx_elec_idle,
    input  logic [LANES*16-1:0]  dn_tx_data,
    input  logic [ LANES*2-1:0]  dn_tx_datak,
    output logic                 dn_phy_status,
    output logic [          2:0] dn_rx_status,
    output logic [    LANES-1:0] dn_rx_valid,
    output logic [    LANES-1:0] dn_rx_elec_idle,
    output logic [LANES*16-1:0]  dn_rx_data,
    output logic [ LANES*2-1:0]  dn_rx_datak,

    // EP MAC, as its PHY sees it
    output logic                 up_mac_reset,
    output logic [          1:0] up_powerdown,
    output logic                 up_rate,
    output logic                 up_tx_detect_rx,
    output logic [    LANES-1:0] up_tx_elec_idle,
    output logic [LANES*16-1:0]  up_tx_data,
    output logic [ LANES*2-1:0]  up_tx_datak,
    output logic                 up_phy_status,
    output logic [          2:0] up_rx_status,
    output logic [    LANES-1:0] up_rx_valid,
    output logic [    LANES-1:0] up_rx_elec_idle,
    output logic [LANES*16-1:0]  up_rx_data,
    output logic [ LANES*2-1:0]  up_rx_datak,

    // RC -> EP TLPs the model took
    output logic [         63:0] ep_dn_data,
    output logic                 ep_dn_valid,
    output logic                 ep_dn_first,
    output logic                 ep_dn_last
);

  localparam int N = 2 * LANES;   // symbols per PCLK

  vh_sym_t    [N-1:0] ep_tx;
  vh_rx_sym_t [N-1:0] ep_rx;
  logic               ep_gen2;
  logic [LANES*16-1:0] mac_tx_data;
  logic [ LANES*2-1:0] mac_tx_datak;

  assign gen2 = dn_rate && up_rate;

  cocotb_pipe_link #(
      .LANES (LANES),
      .BYTES (2)
  ) u_link (
      .pclk            (pclk),
      .rst_n           (rst_n),
      .cut             (cut),
      .gen2_bad        (gen2_bad),
      .rcvr_present    (rcvr_present),
      .dead            ('0),
      .swap_lanes      (1'b0),
      .inv_up          ('0),
      .line_py         (line_py),
      .py_to_up        (py_to_up),
      .py_to_dn        (py_to_dn),
      .line_dn_tx      (line_dn_tx),
      .line_up_tx      (line_up_tx),
      .dn_mac_reset    (dn_mac_reset),
      .dn_powerdown    (dn_powerdown),
      .dn_rate         (dn_rate),
      .dn_tx_detect_rx (dn_tx_detect_rx),
      .dn_tx_elec_idle (dn_tx_elec_idle),
      .dn_tx_data      (dn_tx_data),
      .dn_tx_datak     (dn_tx_datak),
      .dn_phy_status   (dn_phy_status),
      .dn_rx_status    (dn_rx_status),
      .dn_rx_valid     (dn_rx_valid),
      .dn_rx_elec_idle (dn_rx_elec_idle),
      .dn_rx_data      (dn_rx_data),
      .dn_rx_datak     (dn_rx_datak),
      .up_mac_reset    (up_mac_reset),
      .up_powerdown    (up_powerdown),
      .up_rate         (up_rate),
      .up_tx_detect_rx (up_tx_detect_rx),
      .up_tx_elec_idle (up_tx_elec_idle),
      .up_tx_data      (up_tx_data),
      .up_tx_datak     (up_tx_datak),
      .up_rx_polarity  ('0),
      .up_phy_status   (up_phy_status),
      .up_rx_status    (up_rx_status),
      .up_rx_valid     (up_rx_valid),
      .up_rx_elec_idle (up_rx_elec_idle),
      .up_rx_data      (up_rx_data),
      .up_rx_datak     (up_rx_datak)
  );

  cocotb_pipe_fault #(
      .LANES (LANES),
      .BYTES (2)
  ) u_fault (
      .pclk         (pclk),
      .rst_n        (ep_rst_n),
      .lane_num     (fault_lane),
      .no_eieos     (fault_eieos),
      .no_hr        (1'b0),
      .mac_tx_data  (mac_tx_data),
      .mac_tx_datak (mac_tx_datak),
      .phy_tx_data  (up_tx_data),
      .phy_tx_datak (up_tx_datak)
  );

  pipe_mac_adapter #(
      .LANES (LANES),
      .BYTES (2)
  ) u_mac (
      .pclk         (pclk),
      .rst_n        (ep_rst_n),
      .link_up      (),
      .vh_gen2      (ep_gen2 && !fault_rate),
      .vh_tx        (ep_tx),
      .vh_rx        (ep_rx),
      .mac_reset    (up_mac_reset),
      .powerdown    (up_powerdown),
      .rate         (up_rate),
      .tx_detect_rx (up_tx_detect_rx),
      .tx_elec_idle (up_tx_elec_idle),
      .tx_data      (mac_tx_data),
      .tx_datak     (mac_tx_datak),
      .phy_status   (up_phy_status),
      .rx_status    ({LANES{up_rx_status}}),   // pipe_phy_core: one RxStatus for all lanes
      .rx_valid     (up_rx_valid),
      .rx_elec_idle (up_rx_elec_idle),
      .rx_data      (up_rx_data),
      .rx_datak     (up_rx_datak)
  );

  PIPExN__pcieVHost #(
      .NodeNum   (1),  // usercode/VUserMain1.cpp: the endpoint model
      .EndPoint  (1),
      .Lanes     (LANES),
      .DataWidth (16)
  ) u_ep (
      .pclk               (pclk),
      .gen2               (gen2),
      .nreset             (ep_rst_n),
      .Gen2ClkSel         (ep_gen2),
      .PerstN             (),
      .Rx                 (ep_rx),
      .Tx                 (ep_tx),
      .pipe_dn_pclk       (),
      .pipe_dn_data       (),
      .pipe_dn_datak      (),
      .pipe_up_pclk       (),
      .pipe_up_data       (),
      .pipe_up_datak      (),
      .dll_clk            (pclk),
      .dll_rx_data        (ep_dn_data),
      .dll_rx_tlp_valid   (ep_dn_valid),
      .dll_rx_tlp_first   (ep_dn_first),
      .dll_rx_tlp_last    (ep_dn_last),
      .dll_rx_hdr_credit  (),
      .dll_rx_data_credit (),
      .dll_rx_update_type (),
      .dll_rx_packet_type (),
      .dll_rx_dllp_valid  (),
      .dllp_clk           (),
      .dllp_dn_data       (),
      .dllp_dn_valid      (),
      .dllp_up_data       (),
      .dllp_up_valid      (),
      .tx_clk             (),
      .tx_tlp_data        (),
      .tx_tlp_sop         (),
      .tx_tlp_eop         (),
      .tx_tlp_valid       (),
      .tx_peer_data       (),
      .tx_peer_sop        (),
      .tx_peer_eop        (),
      .tx_peer_valid      (),
      .rx_clk             (),
      .rx_tlp_data        (),
      .rx_tlp_sop         (),
      .rx_tlp_eop         (),
      .rx_tlp_valid       (),
      .rx_peer_data       (),
      .rx_peer_sop        (),
      .rx_peer_eop        (),
      .rx_peer_valid      ()
  );

endmodule : cocotb_pipe_bfm_ep
