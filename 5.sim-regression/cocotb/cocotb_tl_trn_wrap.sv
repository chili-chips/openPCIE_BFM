// SPDX-FileCopyrightText: 2026 NK Verif Labs
// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause

module cocotb_tl_trn_wrap
  import top_pkg::*;
  import tl_pkg::*;
  import trn_pkg::*;
  import dll_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [2:0]  dl_state_i,
    input  logic        rx_valid_i,
    input  logic        rx_first_i,
    input  logic        rx_last_i,
    input  logic        rx_half_i,
    input  logic        tx_ready_i,
    input  logic [63:0] rx_data_i,
    output logic        tx_valid_o,
    output logic        tx_first_o,
    output logic        tx_last_o,
    output logic        tx_half_o,
    output logic [63:0] tx_data_o,
    input  logic        fc_valid_i,
    input  logic [1:0]  fc_pkt_type_i,
    input  logic [1:0]  fc_class_i,
    input  logic [7:0]  fc_hdr_i,
    input  logic [11:0] fc_data_i,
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
  dll_if    u_dll ();
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W(CORE_TX_USER_W)) u_tl_tx ();  // TLPs trn_compat -> TL
  axis_if #(.DATA_W(TRN_DATA_W), .USER_W($bits(core_rx_user_t))) u_tl_rx ();  // ... TL -> trn_compat
  trn_words_t u_tx_free;  // the TL's free TX beats
  cfg_if    u_cfg ();

  // TLPs on axis_if: a TLP's first beat is the one after tlast (rx_first_i,
  // tx_first_o: kept for the cocotb side); tkeep 0Fh on a last beat of one DW
  axis_if #(.USER_W(1)) u_tl_dll ();
  axis_if #(.USER_W(1)) u_dll_tl ();
  logic tx_in;  // inside a TLP the TL sends
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) tx_in <= 1'b0;
    else if (u_tl_dll.tvalid) tx_in <= ~u_tl_dll.tlast;
  end

  assign u_dll.dl_state     = dl_state_e'(dl_state_i);
  assign u_tl_dll.tready    = tx_ready_i;
  assign u_dll_tl.tvalid    = rx_valid_i;
  assign u_dll_tl.tlast     = rx_last_i;
  assign u_dll_tl.tkeep     = half_to_keep(rx_half_i);
  assign u_dll_tl.tuser     = rx_last_i;
  assign u_dll_tl.tdata     = rx_data_i;
  assign u_dll.rx_dllp      = '{valid: fc_valid_i, packet_type: dllp_type_e'(fc_pkt_type_i), update_type: fc_class_e'(fc_class_i), cred: '{hdr: fc_hdr_i, data: fc_data_i}};
  assign tx_valid_o         = u_tl_dll.tvalid;
  assign tx_first_o         = u_tl_dll.tvalid & ~tx_in;
  assign tx_last_o          = u_tl_dll.tlast;
  assign tx_half_o          = u_tl_dll.tlast & keep_to_half(u_tl_dll.tkeep);
  assign tx_data_o          = u_tl_dll.tdata;
  logic  unused_rx_first;
  assign unused_rx_first = rx_first_i;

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
      .dll_up        (dl_state_e'(dl_state_i) == DL_ACTIVE),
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
