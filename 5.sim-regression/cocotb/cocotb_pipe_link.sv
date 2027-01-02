// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause
//
// cocotb_pipe_link: two PIPE MACs, each on its own pipe_phy_core, and the
// line between the PHYs. test_pipe_ltssm.py drives both MACs: dn_* is the
// RC's (Downstream Port), up_* the EP's (Upstream Port).
//
// The line: each PHY's symbols reach the other PHY, NOSIG while
//   - the two MACs ask for different rates: no lock across rates
//   - cut is 1: the cable pulled
//   - gen2_bad is 1 and both run at 5.0 GT/s: a channel that fails at Gen2
//   - dead[l] is 1: the EP's lane l cut, both ways
// swap_lanes: the lanes reversed, EP lane l on RC lane LANES-1-l (4.2.4.9.1).
// inv_up[l]: the wires to the EP's lane l swapped (4.2.4.4). Its PHY
// inverts them back while up_rx_polarity[l] (PIPE RxPolarity) is 1; done
// here, as pipe_phy_core has no RxPolarity.
// Receiver detection finds the partner while rcvr_present is 1 and the
// line is not cut.
// line_py: the line is cocotb's (test_pipe_ep_link.py, pipe_line.py). Each
// PHY's TX symbols go out on line_dn_tx and line_up_tx, {K, byte} each;
// what each PHY receives comes from py_to_dn and py_to_up, in place of
// the other PHY's symbols. Cut and dead lanes still apply; swap_lanes and
// inv_up are left to cocotb then.

module cocotb_pipe_link
  import openPCIE_BFM_pkg::*;
#(
    parameter int LANES = 1,
    parameter int BYTES = 2
) (
    input  logic                     pclk,
    input  logic                     rst_n,
    input  logic                     cut,
    input  logic                     gen2_bad,
    input  logic                     rcvr_present,
    input  logic [        LANES-1:0] dead,
    input  logic                     swap_lanes,
    input  logic [        LANES-1:0] inv_up,
    input  logic                     line_py,
    input  logic [LANES*BYTES*9-1:0] py_to_up,
    input  logic [LANES*BYTES*9-1:0] py_to_dn,
    output logic [LANES*BYTES*9-1:0] line_dn_tx,
    output logic [LANES*BYTES*9-1:0] line_up_tx,

    // RC MAC
    input  logic                     dn_mac_reset,
    input  logic [              1:0] dn_powerdown,
    input  logic                     dn_rate,
    input  logic                     dn_tx_detect_rx,
    input  logic [        LANES-1:0] dn_tx_elec_idle,
    input  logic [LANES*BYTES*8-1:0] dn_tx_data,
    input  logic [  LANES*BYTES-1:0] dn_tx_datak,
    output logic                     dn_phy_status,
    output logic [              2:0] dn_rx_status,
    output logic [        LANES-1:0] dn_rx_valid,
    output logic [        LANES-1:0] dn_rx_elec_idle,
    output logic [LANES*BYTES*8-1:0] dn_rx_data,
    output logic [  LANES*BYTES-1:0] dn_rx_datak,

    // EP MAC
    input  logic                     up_mac_reset,
    input  logic [              1:0] up_powerdown,
    input  logic                     up_rate,
    input  logic                     up_tx_detect_rx,
    input  logic [        LANES-1:0] up_tx_elec_idle,
    input  logic [LANES*BYTES*8-1:0] up_tx_data,
    input  logic [  LANES*BYTES-1:0] up_tx_datak,
    input  logic [        LANES-1:0] up_rx_polarity,
    output logic                     up_phy_status,
    output logic [              2:0] up_rx_status,
    output logic [        LANES-1:0] up_rx_valid,
    output logic [        LANES-1:0] up_rx_elec_idle,
    output logic [LANES*BYTES*8-1:0] up_rx_data,
    output logic [  LANES*BYTES-1:0] up_rx_datak
);

  localparam int N = LANES * BYTES;

  vh_rx_sym_t [N-1:0] dn_line, up_line;   // each PHY's TX
  vh_sym_t    [N-1:0] to_dn, to_up;       // what each PHY receives
  logic               line_ok, present;
  logic               dn_phy_rdy, up_phy_rdy;

  assign line_ok = !cut && (dn_rate == up_rate) && !(gen2_bad && dn_rate);
  assign present = rcvr_present && !cut;

  // A lane's wires swapped: each 10-bit code is complemented. The symbol
  // decoded is then Dx'.y' (x' = 31 - x, y' = 7 - y for the codes with one
  // form only); K symbols decode unchanged. So D10.2 (TS1) reads D21.5
  function automatic vh_sym_t invert(vh_sym_t s);
    logic [4:0] x;
    logic [2:0] y;
    if (s.k) return s;
    x = s.data[4:0];
    y = s.data[7:5];
    if (x inside {5'd3, 5'd5, 5'd6, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14,
                  5'd17, 5'd18, 5'd19, 5'd20, 5'd21, 5'd22, 5'd25, 5'd26, 5'd28}) begin
      x = 5'd31 - x;
    end
    if (y inside {3'd1, 3'd2, 3'd5, 3'd6}) begin
      y = 3'd7 - y;
    end
    return '{k: 1'b0, data: {y, x}};
  endfunction

  for (genvar l = 0; l < LANES; l++) begin : g_lane
    localparam int F = LANES - 1 - l;   // the far lane, crossed
    logic up_ok, dn_ok, flip;


    assign up_ok = line_ok && !dead[l];                    // to EP lane l
    assign dn_ok = line_ok && !(swap_lanes ? dead[F] : dead[l]);  // to RC lane l
    assign flip  = inv_up[l] ^ up_rx_polarity[l];

    for (genvar b = 0; b < BYTES; b++) begin : g_line
      localparam int S  = BYTES * l + b;
      localparam int SF = BYTES * F + b;
      vh_sym_t from_dn, from_up;

      assign from_dn  = swap_lanes ? dn_line[SF].sym : dn_line[S].sym;
      assign from_up  = swap_lanes ? up_line[SF].sym : up_line[S].sym;
      vh_sym_t py_up, py_dn;

      assign py_up      = vh_sym_t'(py_to_up[9*S +: 9]);
      assign py_dn      = vh_sym_t'(py_to_dn[9*S +: 9]);
      assign to_up[S]   = !up_ok ? vh_sym_t'(NOSIG_SYM) : (line_py === 1'b1) ? py_up
                        : flip ? invert(from_dn) : from_dn;
      assign to_dn[S]   = !dn_ok ? vh_sym_t'(NOSIG_SYM) : (line_py === 1'b1) ? py_dn : from_up;
      assign line_dn_tx[9*S +: 9] = dn_line[S].sym;
      assign line_up_tx[9*S +: 9] = up_line[S].sym;
    end
  end

  pipe_phy_core #(
      .LANES(LANES),
      .BYTES(BYTES)
  ) u_dn_phy (
      .pclk        (pclk),
      .rst_n       (rst_n),
      .phy_rdy     (dn_phy_rdy),
      .mac_reset   (dn_mac_reset),
      .powerdown   (dn_powerdown),
      .rate        (dn_rate),
      .tx_detect_rx(dn_tx_detect_rx),
      .tx_elec_idle(dn_tx_elec_idle),
      .tx_data     (dn_tx_data),
      .tx_datak    (dn_tx_datak),
      .phy_status  (dn_phy_status),
      .rx_status   (dn_rx_status),
      .rx_status_lane(),                // per lane: cocotb reads rx_status
      .rx_valid    (dn_rx_valid),
      .rx_elec_idle(dn_rx_elec_idle),
      .rx_data     (dn_rx_data),
      .rx_datak    (dn_rx_datak),
      .rcvr_present(present),
      .host_rx     (dn_line),
      .host_tx     (to_dn)
  );

  pipe_phy_core #(
      .LANES(LANES),
      .BYTES(BYTES)
  ) u_up_phy (
      .pclk        (pclk),
      .rst_n       (rst_n),
      .phy_rdy     (up_phy_rdy),
      .mac_reset   (up_mac_reset),
      .powerdown   (up_powerdown),
      .rate        (up_rate),
      .tx_detect_rx(up_tx_detect_rx),
      .tx_elec_idle(up_tx_elec_idle),
      .tx_data     (up_tx_data),
      .tx_datak    (up_tx_datak),
      .phy_status  (up_phy_status),
      .rx_status   (up_rx_status),
      .rx_status_lane(),                // per lane: cocotb reads rx_status
      .rx_valid    (up_rx_valid),
      .rx_elec_idle(up_rx_elec_idle),
      .rx_data     (up_rx_data),
      .rx_datak    (up_rx_datak),
      .rcvr_present(present),
      .host_rx     (up_line),
      .host_tx     (to_up)
  );

endmodule : cocotb_pipe_link
