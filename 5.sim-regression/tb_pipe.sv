// SPDX-FileCopyrightText: 2027 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// openPCIE_BFM * PCIE simulation model, built on pcieVHost
//--------------------------------------------------------------------------
// Description:
//   Unit test of the PIPE adapters, no model (make pipe-unit): a x4
//   pipe_mac_adapter on a pipe_phy_core, both ends driven by the bench.
//   Checks, in L0:
//     - TxElecIdle per lane: a lane whose model side sent no K symbol stays
//       idle, the others go live (lane 0 dead, lanes 1-3 training)
//     - a code error on lane 2 marks lane 2's symbols only (RxStatus per
//       lane, rx_status_lane)
//     - every RxStatus code on lane 1: 100, 101, 110 and 111 mark its
//       symbols as Receiver Errors, 000, 001 and 010 do not; other lanes
//       stay clean
//   PER_LANE=0 wires the PHY's one RxStatus to every lane, as before
//   rx_status_lane: the lane check must then fail.
//==========================================================================

module tb_pipe #(
    parameter bit PER_LANE = 1
);

  import openPCIE_BFM_pkg::*;

  localparam int L = 4;
  localparam int B = 2;
  localparam int N = L * B;
  localparam logic [8:0] COM = {1'b1, 8'hBC};   // K28.5
  localparam logic [8:0] D   = {1'b0, 8'h4A};

  bit pclk, rst_n;
  always #4ns pclk = ~pclk;

  vh_sym_t    [N-1:0] mac_tx, part_tx;   // the model above the MAC; the PHY's partner
  vh_rx_sym_t [N-1:0] mac_rx, part_rx;

  logic [L*B*8-1:0] tx_data, rx_data;
  logic [  L*B-1:0] tx_datak, rx_datak;
  logic [    L-1:0] tx_elec_idle, rx_valid, rx_elec_idle;
  logic [      1:0] powerdown;
  logic             mac_reset, rate, tx_detect_rx, phy_status, link_up;
  logic [      2:0] status_all;
  logic [L-1:0][2:0] status_lane, status_in;
  bit   [L-1:0]      force_on;
  logic [      2:0] force_val;

  for (genvar l = 0; l < L; l++) begin : g_st
    assign status_in[l] = force_on[l] ? force_val : PER_LANE ? status_lane[l] : status_all;
  end

  pipe_mac_adapter #(.LANES(L), .BYTES(B)) u_mac (
      .pclk         (pclk),
      .rst_n        (rst_n),
      .link_up      (link_up),
      .vh_gen2      (1'b0),
      .vh_tx        (mac_tx),
      .vh_rx        (mac_rx),
      .mac_reset    (mac_reset),
      .powerdown    (powerdown),
      .rate         (rate),
      .tx_detect_rx (tx_detect_rx),
      .tx_elec_idle (tx_elec_idle),
      .tx_data      (tx_data),
      .tx_datak     (tx_datak),
      .phy_status   (phy_status),
      .rx_status    (status_in),
      .rx_valid     (rx_valid),
      .rx_elec_idle (rx_elec_idle),
      .rx_data      (rx_data),
      .rx_datak     (rx_datak)
  );

  pipe_phy_core #(.LANES(L), .BYTES(B)) u_phy (
      .pclk           (pclk),
      .rst_n          (rst_n),
      .phy_rdy        (),
      .mac_reset      (mac_reset),
      .powerdown      (powerdown),
      .rate           (rate),
      .tx_detect_rx   (tx_detect_rx),
      .tx_elec_idle   (tx_elec_idle),
      .tx_data        (tx_data),
      .tx_datak       (tx_datak),
      .phy_status     (phy_status),
      .rx_status      (status_all),
      .rx_status_lane (status_lane),
      .rx_valid       (rx_valid),
      .rx_elec_idle   (rx_elec_idle),
      .rx_data        (rx_data),
      .rx_datak       (rx_datak),
      .rcvr_present   (1'b1),
      .host_rx        (part_rx),
      .host_tx        (part_tx)
  );

  int fails;

  // The lanes whose received symbols carry err, one bit per lane
  function automatic logic [L-1:0] err_lanes();
    logic [L-1:0] e = '0;
    for (int s = 0; s < N; s++) if (mac_rx[s].err) e[s/B] = 1'b1;
    return e;
  endfunction

  task automatic check(input string what, input logic [L-1:0] got, input logic [L-1:0] want);
    if (got !== want) begin
      $display("tb_pipe: FAIL: %s: lanes %b, want %b", what, got, want);
      fails++;
    end
  endtask

  initial begin
    mac_tx   = {N{vh_sym_t'(NOSIG_SYM)}};
    part_tx  = {N{vh_sym_t'(NOSIG_SYM)}};
    force_on = '0;
    force_val = 3'b000;
    repeat (4) @(posedge pclk);
    rst_n = 1'b1;

    // bring-up: reset, detection, P0
    fork
      wait (link_up === 1'b1);
      begin
        repeat (2000) @(posedge pclk);
        $fatal(1, "tb_pipe: no L0 in 2000 PCLK");
      end
    join_any
    disable fork;

    // TX: lane 0 sends D0.0 (a dead lane out of reset), lanes 1-3 COM
    @(negedge pclk);
    for (int s = 0; s < N; s++) mac_tx[s] = (s / B == 0) ? vh_sym_t'(9'h000) : vh_sym_t'(COM);
    @(negedge pclk);
    check("TxElecIdle with lane 0 dead", tx_elec_idle, 4'b0001);

    // RX: the partner trains every lane, then sends data
    for (int s = 0; s < N; s++) part_tx[s] = vh_sym_t'(COM);
    repeat (2) @(negedge pclk);
    for (int s = 0; s < N; s++) part_tx[s] = vh_sym_t'(D);
    @(negedge pclk);
    check("RxValid", rx_valid, 4'b1111);
    check("no error on clean data", err_lanes(), 4'b0000);

    // a code error on lane 2 only
    part_tx[2*B] = vh_sym_t'(BAD_CODE_SYM);
    #1ns;
    check("code error on lane 2", err_lanes(), 4'b0100);
    @(negedge pclk);
    part_tx[2*B] = vh_sym_t'(D);
    #1ns;
    check("lane 2 clean again", err_lanes(), 4'b0000);

    // every RxStatus code on lane 1
    force_on = 4'b0010;
    for (int v = 0; v < 8; v++) begin
      if (v == 3) continue;   // 011: receiver detected, not in L0
      force_val = 3'(v);
      #1ns;
      check($sformatf("RxStatus %03b on lane 1", 3'(v)), err_lanes(), v[2] ? 4'b0010 : 4'b0000);
      @(negedge pclk);
    end
    force_on = '0;

    if (fails == 0) $display("tb_pipe: PASS");
    else            $fatal(1, "tb_pipe: %0d checks failed", fails);
    $finish;
  end

endmodule : tb_pipe
