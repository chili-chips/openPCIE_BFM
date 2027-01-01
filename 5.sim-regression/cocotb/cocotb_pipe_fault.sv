// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause
//
// cocotb_pipe_fault: a planted bug between an endpoint's MAC and its PHY,
// for run-mutants.sh (README.md, Endpoints at the PIPE). The PHY and the
// endpoint's PipeChecker see what comes out.
//
// lane_num: lane 0's Lane number in a TS1/TS2 goes out one higher, once the
// MAC has one (not PAD). Symbol 2 after a COM; a SKP, EIOS or EIEOS has a K
// symbol there, so only a TS changes.
// no_eieos: each EIEOS goes out as four SKP Ordered Sets, COM and 3 SKP, on
// every lane. The line keeps its timing, but carries no EIEOS.
// no_hr: lane 0's TS go out without Hot Reset in Training Control (symbol
// 5): the MAC does not echo the host's Hot Reset.
// Otherwise the MAC's TX passes unchanged.

module cocotb_pipe_fault #(
    parameter int LANES = 1,
    parameter int BYTES = 2
) (
    input  logic                     pclk,
    input  logic                     rst_n,
    input  logic                     lane_num,
    input  logic                     no_eieos,
    input  logic                     no_hr,

    input  logic [LANES*BYTES*8-1:0] mac_tx_data,
    input  logic [  LANES*BYTES-1:0] mac_tx_datak,
    output logic [LANES*BYTES*8-1:0] phy_tx_data,
    output logic [  LANES*BYTES-1:0] phy_tx_datak
);

  localparam logic [7:0] K_COM = 8'hBC;
  localparam logic [7:0] K_SKP = 8'h1C;
  localparam logic [7:0] K_EIE = 8'hFC;
  localparam logic [7:0] K_IDL = 8'h7C;

  // Lane 0: each symbol's place after the last COM. pos_q: the word's last
  // symbol, from the last PCLK; held at 16, past any TS.
  // eie_q: that ordered set is an EIEOS, from its first EIE; ts_q: a TS1 or
  // TS2, from its symbol 1 (data or PAD)
  int   pos_q;
  int   pos_last;
  logic eie_q;
  logic eie_last;
  logic ts_q;
  logic ts_last;

  always_comb begin
    automatic int   p = pos_q;
    automatic logic e = eie_q;
    automatic logic t = ts_q;

    phy_tx_data  = mac_tx_data;
    phy_tx_datak = mac_tx_datak;
    for (int b = 0; b < BYTES; b++) begin
      if (mac_tx_datak[b] && mac_tx_data[8*b +: 8] == K_COM) begin
        p = 0;
        e = 1'b0;
        t = 1'b0;
      end
      else if (p < 16) begin
        p = p + 1;
      end
      if (p == 1 && mac_tx_datak[b] && mac_tx_data[8*b +: 8] == K_EIE) begin
        e = 1'b1;
      end
      if (p == 1) begin
        t = !(mac_tx_datak[b] && mac_tx_data[8*b +: 8] inside {K_EIE, K_SKP, K_IDL});
      end
      if (no_hr && t && p == 5 && !mac_tx_datak[b]) begin
        phy_tx_data[8*b] = 1'b0;
      end
      if (lane_num && p == 2 && !mac_tx_datak[b]) begin
        phy_tx_data[8*b +: 8] = mac_tx_data[8*b +: 8] + 8'd1;
      end
      if (no_eieos && e && p >= 1 && p <= 15) begin
        for (int l = 0; l < LANES; l++) begin
          phy_tx_datak[BYTES*l + b]          = 1'b1;
          phy_tx_data[8*(BYTES*l + b) +: 8]  = (p % 4 == 0) ? K_COM : K_SKP;
        end
      end
    end
    pos_last = p;
    eie_last = e;
    ts_last  = t;
  end

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      pos_q <= 16;
      eie_q <= 1'b0;
      ts_q  <= 1'b0;
    end
    else begin
      pos_q <= pos_last;
      eie_q <= eie_last;
      ts_q  <= ts_last;
    end
  end

endmodule : cocotb_pipe_fault
