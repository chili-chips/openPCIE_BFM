// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause
//
// cocotb_pipe_ocp_ep: openCologne-PCIE's endpoint at its PIPE, for
// test_pipe_ep.py (README.md, Endpoints at the PIPE). x1 Gen1, 8 symbols
// a PCLK, as its pipe_if.
//
//   cocotb RC MAC (dn_*) -> pipe_phy_core -> line -> pipe_phy_core (up_*)
//     -> cocotb_pipe_fault -> mac_top -> dll_top -> tl_top -> trn_compat
//
// The line and both PHYs are cocotb_pipe_link; the endpoint's PHY is wired
// as its phy_vproc_rc wires pipe_phy_core. up_* are its MAC's PIPE signals
// as the PHY sees them, for its PipeChecker; up_rate is 0 (Gen1 only).
// TRN ports as cocotb_dll_tl_trn_wrap.sv, on clk (= pclk), for
// test_dll_rc.py's BAR0 responder. Its link_counters at A4h-ACh, as in its
// pcie_core: on the MAC's reset only, so they count over a link down.
// Planted bugs (run-mutants.sh): fault_lane, fault_hr (cocotb_pipe_fault).

module cocotb_pipe_ocp_ep
  import top_pkg::*;
  import pipe_pkg::*;
  import mac_pkg::*;
  import dll_pkg::*;
  import tl_pkg::*;
  import trn_pkg::*;
(
    input  logic        pclk,
    input  logic        rst_n,
    input  logic        ep_rst_n,      // PIPE Reset# and the MAC's reset
    input  logic        cut,
    input  logic        gen2_bad,
    input  logic        rcvr_present,
    input  logic        fault_lane,
    input  logic        fault_hr,
    input  logic        line_py,       // the line in cocotb (cocotb_pipe_link)
    input  logic [71:0] py_to_up,
    input  logic [71:0] py_to_dn,
    output logic [71:0] line_dn_tx,
    output logic [71:0] line_up_tx,
    output logic        clk,

    // RC MAC
    input  logic        dn_mac_reset,
    input  logic [ 1:0] dn_powerdown,
    input  logic        dn_rate,
    input  logic        dn_tx_detect_rx,
    input  logic        dn_tx_elec_idle,
    input  logic [63:0] dn_tx_data,
    input  logic [ 7:0] dn_tx_datak,
    output logic        dn_phy_status,
    output logic [ 2:0] dn_rx_status,
    output logic        dn_rx_valid,
    output logic        dn_rx_elec_idle,
    output logic [63:0] dn_rx_data,
    output logic [ 7:0] dn_rx_datak,

    // EP MAC, as its PHY sees it
    output logic        up_mac_reset,
    output logic [ 1:0] up_powerdown,
    output logic        up_rate,
    output logic        up_tx_detect_rx,
    output logic        up_tx_elec_idle,
    output logic [63:0] up_tx_data,
    output logic [ 7:0] up_tx_datak,
    output logic        up_phy_status,
    output logic [ 2:0] up_rx_status,
    output logic        up_rx_valid,
    output logic        up_rx_elec_idle,
    output logic [63:0] up_rx_data,
    output logic [ 7:0] up_rx_datak,

    // TRN
    input  logic [63:0] trn_td_i,
    input  logic        trn_tsof_i,
    input  logic        trn_teof_i,
    input  logic        trn_tsrc_rdy_i,
    input  logic        trn_rdst_rdy_i,
    output logic        trn_tdst_rdy_o,
    output logic        trn_rrem_o,
    output logic        trn_rsof_o,
    output logic        trn_reof_o,
    output logic        trn_rsrc_rdy_o,
    output logic        trn_lnk_up_o,
    output logic [63:0] trn_rd_o
);

  assign clk     = pclk;
  assign up_rate = 1'b0;

  pipe_if   u_pipe ();
  mac_if    u_mac ();
  dll_if    u_dll ();
  axis_if #(.USER_W(1)) u_tl_dll ();  // TLPs TL -> DLL
  axis_if #(.USER_W(1)) u_dll_tl ();  // ... DLL -> TL, tuser ok
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W(CORE_TX_USER_W)) u_tl_tx ();  // TLPs trn_compat -> TL
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W($bits(core_rx_user_t))) u_tl_rx ();  // ... TL -> trn_compat
  trn_words_t u_tx_free;  // the TL's free TX beats
  cfg_if    u_cfg ();
  link_cnt_t                  u_link_cnt;
  logic      [LINK_CNT_N-1:0] u_link_cnt_clr;

  // The PIPE, PHY side: pipe_phy_core's plain bits; RxStatus cast to the enum
  assign u_pipe.pclk         = pclk;
  assign u_pipe.reset_n      = ep_rst_n;
  assign u_pipe.rx_valid     = up_rx_valid;
  assign u_pipe.phy_status   = up_phy_status;
  assign u_pipe.rx_status    = rx_status_e'(up_rx_status);
  assign u_pipe.rx_elec_idle = up_rx_elec_idle;
  assign u_pipe.rx.data      = up_rx_data;
  assign u_pipe.rx.kcode     = up_rx_datak;

  assign up_mac_reset        = !u_pipe.reset_n;
  assign up_powerdown        = u_pipe.power_down;
  assign up_tx_detect_rx     = u_pipe.tx_detect_rx;
  assign up_tx_elec_idle     = u_pipe.tx_elec_idle;

  cocotb_pipe_link #(
      .LANES (1),
      .BYTES (8)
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
      .LANES (1),
      .BYTES (8)
  ) u_fault (
      .pclk         (pclk),
      .rst_n        (ep_rst_n),
      .lane_num     (fault_lane),
      .no_eieos     (1'b0),
      .no_hr        (fault_hr),
      .mac_tx_data  (u_pipe.tx.data),
      .mac_tx_datak (u_pipe.tx.kcode),
      .phy_tx_data  (up_tx_data),
      .phy_tx_datak (up_tx_datak)
  );

  mac_top u_mac_top (
      .rst_n (ep_rst_n),
      .pipe  (u_pipe),
      .mac   (u_mac)
  );

  dll_top u_dll_top (
      .phy_clk    (pclk),
      .phy_reset  (~ep_rst_n),
      .mac        (u_mac),
      .tl         (u_dll),
      .s_axis_tlp (u_tl_dll),
      .m_axis_tlp (u_dll_tl)
  );

  link_counters u_link_counters (
      .clk         (pclk),
      .rst_n       (ep_rst_n),
      .ltssm_state (u_mac.ltssm_state),
      .link_up     (u_mac.link_up),
      .rx_status   (rx_status_e'(up_rx_status)),
      .dl_ev       (u_dll.dl_ev),
      .dl_err      (u_dll.dl_err),
      .clr         (u_link_cnt_clr),
      .cnt         (u_link_cnt)
  );

  tl_top u_tl (
      .clk          (pclk),
      .rst_n        (ep_rst_n),
      .dll          (u_dll),
      .m_axis_tlp   (u_tl_dll),
      .s_axis_tlp   (u_dll_tl),
      .s_axis_tx    (u_tl_tx),
      .m_axis_rx    (u_tl_rx),
      .tx_free      (u_tx_free),
      .cpl_err      ('0),
      .rd_pend      (1'b0),
      .int_src      ('0),
      .link_cnt     (u_link_cnt),
      .link_cnt_clr (u_link_cnt_clr),
      .cfg          (u_cfg)
  );

  trn_compat u_trn (
      .tl_tx                   (u_tl_tx),
      .tl_rx                   (u_tl_rx),
      .tx_free                 (u_tx_free),
      .cfg                     (u_cfg),
      .trn_td                  (trn_td_i),
      .trn_tsof                (trn_tsof_i),
      .trn_teof                (trn_teof_i),
      .trn_tsrc_rdy            (trn_tsrc_rdy_i),
      .trn_tdst_rdy            (trn_tdst_rdy_o),
      .trn_tbuf_av             (),
      .trn_trem                (1'b0),
      .trn_tsrc_dsc            (1'b0),
      .trn_terrfwd             (1'b0),
      .trn_tstr                (1'b0),
      .trn_tecrc_gen           (1'b0),
      .trn_rd                  (trn_rd_o),
      .trn_rrem                (trn_rrem_o),
      .trn_rsof                (trn_rsof_o),
      .trn_reof                (trn_reof_o),
      .trn_rsrc_rdy            (trn_rsrc_rdy_o),
      .trn_rdst_rdy            (trn_rdst_rdy_i),
      .trn_rsrc_dsc            (),
      .trn_rerrfwd             (),
      .trn_recrc_err           (),
      .trn_rbar_hit            (),
      .trn_lnk_up              (trn_lnk_up_o),
      .dll_up                  (u_dll.dl_state == DL_ACTIVE),
      .cfg_bus_number          (),
      .cfg_device_number       (),
      .cfg_function_number     (),
      .cfg_command             (),
      .cfg_dcommand            (),
      .cfg_interrupt           (1'b0),
      .cfg_interrupt_rdy       (),
      .cfg_interrupt_msienable (),
      .clk                     (pclk),
      .rst_n                   (ep_rst_n)
  );

endmodule : cocotb_pipe_ocp_ep
