//==============================================================================
// ref_key_model.v
//
// Cycle-accurate golden reference for key_input_4ch, written independently for
// the self-checking testbench. It implements the same spec (N consecutive
// stable samples, ascending-channel same-cycle batch, 4-event capacity with
// smallest-channel priority and explicit drops) but keeps the queue as a
// circular buffer with head/tail pointers instead of the DUT's shift array,
// so a structural coding mistake in the DUT queue is caught by cycle-by-cycle
// comparison. This file is testbench-only and is not part of the deliverable
// RTL.
//==============================================================================
`timescale 1ns/1ps

module ref_key_model #(
  parameter integer N         = 3,
  parameter integer CYC_W    = 16,
  parameter integer DROP_W   = 16,
  parameter [3:0]   RST_LEVEL = 4'h0
)(
  input  wire             clk,
  input  wire             rst_n,
  input  wire [3:0]       key_in,

  output wire             evt_valid,
  output wire [1:0]       evt_ch,
  output wire             evt_level,
  output wire [CYC_W-1:0]  evt_cycle,
  input  wire             evt_ready,

  output wire [CYC_W-1:0]  cycle_cnt,

  output reg  [DROP_W-1:0] drop_cnt,
  output wire             drop_evt,
  output wire [3:0]       drop_num
);

  localparam integer CNT_W = (N <= 1) ? 1 : $clog2(N);

  // Cycle time base (same stamp convention as the DUT).
  reg [CYC_W-1:0] g_cyc;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      g_cyc <= {CYC_W{1'b0}};
    else
      g_cyc <= g_cyc + 1'b1;
  end
  assign cycle_cnt = g_cyc;

  // Per-channel debounce state.
  reg [3:0]           g_lvl;
  reg [CNT_W-1:0]    g_cnt [0:3];

  wire [3:0] g_conf;
  genvar gg;
  generate
    for (gg = 0; gg < 4; gg = gg + 1) begin : g_gconf
      assign g_conf[gg] = (key_in[gg] != g_lvl[gg]) &&
                          (g_cnt[gg] == (N - 1));
    end
  endgenerate

  // Circular 4-entry event queue.
  reg [1:0]        r_ch  [0:3];
  reg              r_lv  [0:3];
  reg [CYC_W-1:0]  r_cy  [0:3];
  reg [1:0]        r_head;
  reg [1:0]        r_tail;
  reg [2:0]        r_n;

  assign evt_valid = (r_n != 3'd0);
  assign evt_ch    = r_ch[r_head];
  assign evt_level = r_lv[r_head];
  assign evt_cycle = r_cy[r_head];

  wire g_pop = (r_n != 3'd0) && evt_ready;

  integer g_new;
  integer g_free;
  integer g_admit;
  integer g_dropn;
  integer gi;

  always @(*) begin
    g_new = 0;
    for (gi = 0; gi < 4; gi = gi + 1)
      if (g_conf[gi])
        g_new = g_new + 1;

    g_free  = 4 - r_n + (g_pop ? 1 : 0);
    g_admit = (g_new <= g_free) ? g_new : g_free;
    g_dropn = g_new - g_admit;
  end

  assign drop_num = g_dropn[3:0];
  assign drop_evt = (g_dropn != 0);

  integer dc2;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      g_lvl  <= RST_LEVEL;
      g_cyc  <= {CYC_W{1'b0}};
      r_head <= 2'd0;
      r_tail <= 2'd0;
      r_n    <= 3'd0;
      drop_cnt <= {DROP_W{1'b0}};
      for (dc2 = 0; dc2 < 4; dc2 = dc2 + 1) begin
        g_cnt[dc2] <= {CNT_W{1'b0}};
        r_ch[dc2]  <= 2'd0;
        r_lv[dc2]  <= 1'b0;
        r_cy[dc2]  <= {CYC_W{1'b0}};
      end
    end else begin
      // --- debounce / confirmed-level update (baseline always moves) ---
      for (dc2 = 0; dc2 < 4; dc2 = dc2 + 1) begin
        if (key_in[dc2] == g_lvl[dc2]) begin
          g_cnt[dc2] <= {CNT_W{1'b0}};
        end else if (g_cnt[dc2] == (N - 1)) begin
          g_lvl[dc2] <= key_in[dc2];
          g_cnt[dc2] <= {CNT_W{1'b0}};
        end else begin
          g_cnt[dc2] <= g_cnt[dc2] + 1'b1;
        end
      end

      // --- cycle stamp base ---
      g_cyc <= g_cyc + 1'b1;

      // --- pop the head on handshake ---
      if (g_pop)
        r_head <= r_head + 1'b1;

      // --- append admitted batch, ascending channel order, at r_tail ---
      begin : push_ref
        integer w;
        integer taken;
        integer ch;
        w     = r_tail;
        taken = 0;
        for (ch = 0; ch < 4; ch = ch + 1) begin
          if (g_conf[ch] && (taken < g_admit)) begin
            r_ch[w] <= ch[1:0];
            r_lv[w] <= key_in[ch];
            r_cy[w] <= g_cyc;
            w = w + 1;
            if (w == 4)
              w = 0;
            taken = taken + 1;
          end
        end
        r_tail <= w[1:0];
      end

      r_n      <= r_n - (g_pop ? 3'd1 : 3'd0) + g_admit[2:0];
      drop_cnt <= drop_cnt + g_dropn[DROP_W-1:0];
    end
  end

endmodule
