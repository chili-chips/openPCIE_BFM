// SPDX-FileCopyrightText: 2026 NK Verif Labs
// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause

module cocotb_dll_tl_trn_wrap
  import top_pkg::*;
  import pipe_pkg::*;
  import mac_pkg::*;
  import dll_pkg::*;
  import tl_pkg::*;
  import trn_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        link_up_i,
    input  logic [3:0]  ltssm_state_i,
    input  logic        skp_due_i,
    input  logic [63:0] mac_rx_data_i,
    input  logic [7:0]  mac_rx_kcode_i,
    input  logic        mac_rx_err_i,
    output logic [63:0] mac_tx_data_o,
    output logic [7:0]  mac_tx_kcode_o,
    output logic        mac_tx_free_o,
    output logic        mac_retrain_o,
    output logic [2:0]  dl_state_o,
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
  mac_if    u_mac ();
  dll_if    u_dll ();
  axis_if #(.USER_W(1)) u_tl_dll ();  // TLPs TL -> DLL
  axis_if #(.USER_W(1)) u_dll_tl ();  // ... DLL -> TL, tuser ok
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W(CORE_TX_USER_W)) u_tl_tx ();  // TLPs trn_compat -> TL
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W($bits(core_rx_user_t))) u_tl_rx ();  // ... TL -> trn_compat
  trn_words_t u_tx_free;  // the TL's free TX beats
  cfg_if    u_cfg ();

  assign u_mac.rx          = '{data: mac_rx_data_i, kcode: mac_rx_kcode_i};
  assign u_mac.rx_err      = mac_rx_err_i;
  assign u_mac.link_up     = link_up_i;
  assign u_mac.ltssm_state = ltssm_state_e'(ltssm_state_i);
  assign u_mac.skp_due     = skp_due_i;

  assign mac_tx_data_o     = u_mac.tx.data;
  assign mac_tx_kcode_o    = u_mac.tx.kcode;
  assign mac_tx_free_o     = u_mac.tx_free;
  assign mac_retrain_o     = u_mac.retrain;
  assign dl_state_o        = u_dll.dl_state;

  dll_top u_dll_top (
      .phy_clk   (clk),
      .phy_reset (~rst_n),
      .mac        (u_mac),
      .tl         (u_dll),
      .s_axis_tlp (u_tl_dll),
      .m_axis_tlp (u_dll_tl)
  );

  tl_top u_tl (
      .clk          (clk),
      .rst_n        (rst_n),
      .dll          (u_dll),
      .m_axis_tlp   (u_tl_dll),
      .s_axis_tlp   (u_dll_tl),
      .s_axis_tx    (u_tl_tx),
      .m_axis_rx    (u_tl_rx),
      .tx_free      (u_tx_free),
      .cpl_err      ('0),
      .rd_pend      (1'b0),
      .int_src      ('0),
      .link_cnt     ('0),
      .link_cnt_clr (),
      .cfg          (u_cfg)
  );

  trn_compat u_trn (
      .tl_tx         (u_tl_tx),
      .tl_rx         (u_tl_rx),
      .tx_free       (u_tx_free),
      .cfg           (u_cfg),
      .trn_td        (trn_td_i),
      .trn_tsof      (trn_tsof_i),
      .trn_teof      (trn_teof_i),
      .trn_tsrc_rdy  (trn_tsrc_rdy_i),
      .trn_tdst_rdy  (trn_tdst_rdy_o),
      .trn_tbuf_av   (),
      .trn_trem      (1'b0),
      .trn_tsrc_dsc  (1'b0),
      .trn_terrfwd   (1'b0),
      .trn_tstr      (1'b0),
      .trn_tecrc_gen (1'b0),
      .trn_rd        (trn_rd_o),
      .trn_rrem      (trn_rrem_o),
      .trn_rsof      (trn_rsof_o),
      .trn_reof      (trn_reof_o),
      .trn_rsrc_rdy  (trn_rsrc_rdy_o),
      .trn_rdst_rdy  (trn_rdst_rdy_i),
      .trn_rsrc_dsc  (),
      .trn_rerrfwd   (),
      .trn_recrc_err (),
      .trn_rbar_hit  (),
      .trn_lnk_up    (trn_lnk_up_o),
      .dll_up        (u_dll.dl_state == DL_ACTIVE),
      .cfg_bus_number          (),
      .cfg_device_number       (),
      .cfg_function_number     (),
      .cfg_command             (),
      .cfg_dcommand            (),
      .cfg_interrupt           (1'b0),
      .cfg_interrupt_rdy       (),
      .cfg_interrupt_msienable (),
      .clk                     (clk),
      .rst_n                   (rst_n)
  );
endmodule
