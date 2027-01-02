//==========================================================================
// Copyright (C) 2026 Chili.CHIPS
//--------------------------------------------------------------------------
// SPDX-License-Identifier: BSD-3-Clause
//--------------------------------------------------------------------------
// Description:
//   pipe_phy_core: the PHY side of a PIPE, whose link partner is a pcieVHost
//   model. One core with plain ports for both projects; each wraps it for
//   its own pipe_if:
//     openPCIE         models/phy_top.EP-PIPE-BFM.sv  (PCIE_2_1 hard macro)
//     openCologne-PCIE models/phy_vproc_rc.sv         (our MAC)
//   Master copy: here, in openPCIE_BFM 2.rtl, a submodule of both projects.
//
//   Handshakes, as a PHY gives them (the GateMate PHY's ccfpga_pipe_fsm
//   does the same):
//     - PhyStatus high in PIPE reset and RST_LAT - 1 PCLK after it
//       (RST_LAT = 0: low throughout)
//     - one PhyStatus pulse per change of PowerDown or Rate, PHYSTATUS_LAT
//       PCLK after the request
//     - receiver detection in P1: TxDetectRx high, then RCVRDET_LAT PCLK
//       later one PhyStatus pulse with RxStatus 011 (receiver present) or
//       000 (none). Dropping TxDetectRx before that aborts it
//
//   Idle: electrical idle is NOSIG per symbol on the partner's side. The
//   partner gets NOSIG under TxElecIdle, never the data the MAC leaves
//   there. The MAC gets 0 for each NOSIG symbol, so a half-idle word (idle
//   entry after an EIOS, exit before a TS) carries no K + 0xFF.
//   RxValid, per lane: from the first K symbol after idle (symbol lock on
//   the COM that opens training) to the next all-NOSIG word. RxElecIdle
//   otherwise. A squelch: it ignores what a partner drives before it trains
//   (a model out of reset sends D0.0).
//
//   Code errors: a partner's BAD_CODE_SYM (its FAULT_TX_BAD_CODE at the PIPE)
//   reaches the MAC as a PHY reports an 8b/10b decode error: EDB in its
//   place, RxStatus 100 with the word.
//
//   RxStatus: rx_status_lane is per lane, as PIPE has it: a code error on
//   one lane reports 100 on that lane only. rx_status is one for all lanes
//   (100 if any lane has one), for wrappers with a single RxStatus.
//==========================================================================

module pipe_phy_core
  import openPCIE_BFM_pkg::*;
#(
    parameter int LANES         = 1,
    parameter int BYTES         = 2,    // symbols per lane per PCLK
    parameter bit TX_FLOP       = 0,    // 1: the partner gets the MAC's TX one PCLK later
    parameter int RDY_LAT       = 16,   // PCLK from reset to phy_rdy
    parameter int RST_LAT       = 8,    // PhyStatus high RST_LAT - 1 PCLK after PIPE reset; 0: never
    parameter int PHYSTATUS_LAT = 8,    // PCLK to a PhyStatus answer
    parameter int RCVRDET_LAT   = 16    // PCLK to the receiver-detection result
) (
    input  logic                     pclk,
    input  logic                     rst_n,
    output logic                     phy_rdy,

    // MAC -> PHY
    input  logic                     mac_reset,     // PIPE Reset: 1 = in reset
    input  logic [              1:0] powerdown,     // P0, P0s, P1, P2
    input  logic                     rate,          // 1 = 5.0 GT/s
    input  logic                     tx_detect_rx,
    input  logic [        LANES-1:0] tx_elec_idle,
    input  logic [LANES*BYTES*8-1:0] tx_data,
    input  logic [  LANES*BYTES-1:0] tx_datak,

    // PHY -> MAC
    output logic                     phy_status,
    output logic [              2:0] rx_status,       // all lanes
    output logic [LANES-1:0][   2:0] rx_status_lane,  // per lane
    output logic [        LANES-1:0] rx_valid,
    output logic [        LANES-1:0] rx_elec_idle,
    output logic [LANES*BYTES*8-1:0] rx_data,
    output logic [  LANES*BYTES-1:0] rx_datak,

    // the link partner
    input  logic                     rcvr_present,  // receiver detection finds it
    output vh_rx_sym_t [LANES*BYTES-1:0] host_rx,   // MAC TX -> partner, one symbol per element
    input  vh_sym_t    [LANES*BYTES-1:0] host_tx    // partner -> MAC RX
);

  localparam bit   [1:0] P1        = 2'b10;

  //------------------------------------------------------------------
  // PHY ready
  //------------------------------------------------------------------
  int rdy_cnt;

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      rdy_cnt <= 0;
    end
    else if (rdy_cnt != RDY_LAT) begin
      rdy_cnt <= rdy_cnt + 1;
    end
  end

  assign phy_rdy = (rdy_cnt == RDY_LAT);

  //------------------------------------------------------------------
  // PhyStatus and RxStatus
  //------------------------------------------------------------------
  // The PHY's own power state and rate take the MAC's request when it
  // answers. A request that differs from them starts an answer. A request
  // with an unknown bit (the MAC still in reset) starts nothing
  typedef enum bit [1:0] {NONE, RST, CHG, DET} job_t;

  job_t     job;
  int       cnt;          // PCLK left to the answer
  bit [1:0] pd_phy, pd_req;
  bit       rate_phy, rate_req;
  bit       det_done;     // detection answered, until TxDetectRx drops
  bit       status_r;
  bit [2:0] rx_status_r;
  logic [LANES*BYTES-1:0] bad_code;   // the partner's code errors (Receive, below)

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      job         <= RST;
      cnt         <= RST_LAT;
      pd_phy      <= P1;
      pd_req      <= P1;
      rate_phy    <= 1'b0;
      rate_req    <= 1'b0;
      det_done    <= 1'b0;
      status_r    <= (RST_LAT != 0);
      rx_status_r <= 3'b000;
    end
    else begin
      status_r    <= 1'b0;
      rx_status_r <= 3'b000;

      if (!tx_detect_rx) det_done <= 1'b0;

      // PIPE reset: PhyStatus high, the PHY back in P1 at Gen1
      if (mac_reset === 1'b1) begin
        job      <= RST;
        cnt      <= RST_LAT;
        pd_phy   <= P1;
        rate_phy <= 1'b0;
        status_r <= (RST_LAT != 0);
      end
      else if (job == RST) begin
        if (cnt > 1) begin
          cnt      <= cnt - 1;
          status_r <= 1'b1;
        end
        else begin
          job <= NONE;
        end
      end
      // the MAC gave up on detection
      else if (job == DET && tx_detect_rx !== 1'b1) begin
        job <= NONE;
      end
      else if (job != NONE) begin
        if (cnt > 1) begin
          cnt <= cnt - 1;
        end
        else begin
          job      <= NONE;
          status_r <= 1'b1;
          if (job == DET) begin
            det_done    <= 1'b1;
            rx_status_r <= rcvr_present ? 3'b011 : 3'b000;
          end
          else begin
            pd_phy   <= pd_req;
            rate_phy <= rate_req;
          end
        end
      end
      else if (powerdown == P1 && pd_phy == P1 && tx_detect_rx === 1'b1 && !det_done) begin
        job <= DET;
        cnt <= RCVRDET_LAT;
      end
      else if (!$isunknown({powerdown, rate}) && (powerdown != pd_phy || rate != rate_phy)) begin
        job      <= CHG;
        cnt      <= PHYSTATUS_LAT;
        pd_req   <= powerdown;
        rate_req <= rate;
      end
    end
  end

  assign phy_status = status_r;
  // A detection result first, else a decode error in the word (bad_code,
  // below): in any lane's word (rx_status), in the lane's own (rx_status_lane)
  assign rx_status  = (rx_status_r == 3'b000 && |bad_code) ? 3'b100 : rx_status_r;

  for (genvar l = 0; l < LANES; l++) begin : g_status
    assign rx_status_lane[l] = (rx_status_r == 3'b000 && |bad_code[BYTES*l +: BYTES]) ? 3'b100 : rx_status_r;
  end

  //------------------------------------------------------------------
  // Transmit: MAC -> partner
  //------------------------------------------------------------------
  // TxElecIdle unknown (the MAC still in reset) is idle too, so no X reaches
  // the partner
  logic [LANES*BYTES*8-1:0] tx_sym;
  logic [  LANES*BYTES-1:0] tx_symk;

  always_comb begin
    for (int l = 0; l < LANES; l++) begin
      for (int b = 0; b < BYTES; b++) begin
        tx_sym [8*(BYTES*l+b) +: 8] = (tx_elec_idle[l] !== 1'b0) ? NOSIG_SYM[7:0] : tx_data [8*(BYTES*l+b) +: 8];
        tx_symk[   BYTES*l+b]       = (tx_elec_idle[l] !== 1'b0) ? NOSIG_SYM[8]   : tx_datak[   BYTES*l+b];
      end
    end
  end

  // To the partner: this PHY has no 8b/10b, so it reports no Receiver Error
  // (err 0)
  vh_rx_sym_t [LANES*BYTES-1:0] tx_rx;

  for (genvar s = 0; s < LANES * BYTES; s++) begin : g_tx_sym
    assign tx_rx[s] = {1'b0, tx_symk[s], tx_sym[8*s +: 8]};   // {err, k, data}
  end

  if (TX_FLOP) begin : g_tx_flop
    always_ff @(posedge pclk or negedge rst_n) begin
      if (!rst_n) host_rx <= {LANES*BYTES{1'b0, NOSIG_SYM}};   // idle in reset
      else        host_rx <= tx_rx;
    end
  end
  else begin : g_tx_comb
    assign host_rx = tx_rx;
  end

  //------------------------------------------------------------------
  // Receive: partner -> MAC
  //------------------------------------------------------------------
  // NOSIG only (===): an X from the partner is a bug and must reach the MAC.
  // BAD_CODE_SYM becomes a decode error (see Code errors, above)
  for (genvar l = 0; l < LANES; l++) begin : g_rx
    logic [BYTES-1:0] nosig;
    logic             idle;     // the whole word
    logic             has_k;
    bit               locked;   // a K seen since the last idle word

    for (genvar b = 0; b < BYTES; b++) begin : g_b
      localparam int S = BYTES*l + b;

      assign nosig[b]          = (host_tx[S] === vh_sym_t'(NOSIG_SYM));
      assign bad_code[S]       = (host_tx[S] === vh_sym_t'(BAD_CODE_SYM));
      assign rx_data [8*S +: 8] = nosig[b] ? 8'h00 : bad_code[S] ? EDB_SYM[7:0] : host_tx[S].data;
      assign rx_datak[S]        = nosig[b] ? 1'b0  : bad_code[S] ? 1'b1         : host_tx[S].k;
    end

    assign idle  = &nosig;
    assign has_k = ((|rx_datak[BYTES*l +: BYTES]) === 1'b1);

    always_ff @(posedge pclk or negedge rst_n) begin
      if (!rst_n) begin
        locked <= 1'b0;
      end
      else if (idle) begin
        locked <= 1'b0;
      end
      else if (has_k) begin
        locked <= 1'b1;
      end
    end

    assign rx_valid[l]     = !idle && (locked || has_k);
    assign rx_elec_idle[l] = !rx_valid[l];
  end

endmodule: pipe_phy_core

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Nov 2, 2026
// -----------------------------------------------------------------------------
