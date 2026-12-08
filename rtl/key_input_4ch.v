//==============================================================================
// key_input_4ch.v
//
// Four-channel key / button input module with N-cycle stable debounce and a
// small ordered event queue.
//
// Function contract (see README.md for the full specification):
//
//   1. Each of the 4 raw levels key_in[c] is sampled on clk. A new level is
//      CONFIRMED only after the new value has been seen on N consecutive
//      samples (parameter N). A sample equal to the last confirmed level
//      restarts the stability counter, so any bounce shorter than N beats
//      is rejected.
//
//   2. On the cycle a channel confirms, one event is produced:
//        evt_ch    = channel number (0..3)
//        evt_level = the newly confirmed level
//        evt_cycle = confirmation cycle stamp (value of cycle_cnt at the
//                    confirming edge, pre-increment)
//      Channels confirming in the SAME cycle form one batch that is ordered
//      by ascending channel number.
//
//   3. Confirmed events are stored in a 4-entry FIFO (q[0] is the head and
//      drives the evt_* outputs directly). The output is a standard
//      valid/ready handshake:
//        - evt_valid is high while the queue is non-empty;
//        - the head entry stays bit-for-bit unchanged while evt_ready is low
//          (no pop can occur, and pushes only append at the tail);
//        - with evt_ready high, exactly one entry is delivered per cycle.
//
//   4. The queue holds at most 4 events. On a cycle with new confirmations,
//      the free capacity is counted AFTER the cycle's own pop (a simultaneous
//      push+pop frees one slot). If the batch is larger than the free
//      capacity, the batch is admitted in ascending channel order and only
//      the smallest channel numbers are kept; the rest are discarded.
//      drop_cnt is the cumulative number of discarded events; drop_num and
//      drop_evt report the current cycle's discard count.
//
//   5. A channel's confirmed level is updated at confirmation time even when
//      its event is discarded. The discarded change can therefore never be
//      re-reported on a later cycle.
//
// Reset: asynchronous, active-low (rst_n). confirmed_lvl loads RST_LEVEL;
// drive key_in to the idle level matching RST_LEVEL during/after reset (or
// set RST_LEVEL to the button idle polarity).
//
// The design is fully synchronous except the async reset. Every always block
// is either clocked or has complete default assignments, so synthesis
// produces no latches.
//==============================================================================
`timescale 1ns/1ps

module key_input_4ch #(
  parameter integer N         = 3,    // required consecutive stable samples (>=1)
  parameter integer CYC_W     = 16,   // width of confirmation-cycle stamps
  parameter integer DROP_W    = 16,   // width of cumulative drop counter
  parameter [3:0]   RST_LEVEL = 4'h0   // assumed idle level at reset
)(
  input  wire             clk,
  input  wire             rst_n,       // asynchronous active-low reset

  input  wire [3:0]      key_in,      // raw levels; bit c belongs to channel c

  // Event output stream (valid/ready)
  output wire             evt_valid,   // head event is present
  output wire [1:0]       evt_ch,     // channel number 0..3
  output wire             evt_level,   // confirmed new level
  output wire [CYC_W-1:0]  evt_cycle,  // confirmation cycle stamp
  input  wire             evt_ready,   // consumer ready; low = data port stalled

  // Observable cycle time base (same counter used for evt_cycle stamps)
  output wire [CYC_W-1:0]  cycle_cnt,

  // Explicit drop accounting
  output reg  [DROP_W-1:0] drop_cnt,   // cumulative discarded events
  output wire             drop_evt,    // high in a cycle that drops >=1 event
  output wire [3:0]       drop_num     // events dropped this cycle (0..4)
);

  //--------------------------------------------------------------------------
  // Cycle time base.
  //--------------------------------------------------------------------------
  reg [CYC_W-1:0] cyc;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      cyc <= {CYC_W{1'b0}};
    else
      cyc <= cyc + 1'b1;
  end

  assign cycle_cnt = cyc;

  //--------------------------------------------------------------------------
  // Per-channel debounce state.
  //
  // db_cnt[c] = number of consecutive samples of the candidate (different
  // from confirmed_lvl[c]) seen so far. A confirmation is recognized when
  // the Nth such sample is present, i.e. when db_cnt[c] == N-1 before the
  // edge. For N=1 the first differing sample confirms immediately.
  //--------------------------------------------------------------------------
  localparam integer CNT_W = (N <= 1) ? 1 : $clog2(N);

  reg [3:0]               confirmed_lvl;
  reg [CNT_W-1:0]         db_cnt [0:3];

  // Combinational confirmation request for this cycle (evaluated from the
  // registered state and the current key_in).
  wire [3:0] ch_conf;

  genvar gc;
  generate
    for (gc = 0; gc < 4; gc = gc + 1) begin : g_confirm
      assign ch_conf[gc] = (key_in[gc] != confirmed_lvl[gc]) &&
                           (db_cnt[gc] == (N - 1));
    end
  endgenerate

  integer dc;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      confirmed_lvl <= RST_LEVEL;
      for (dc = 0; dc < 4; dc = dc + 1)
        db_cnt[dc] <= {CNT_W{1'b0}};
    end else begin
      for (dc = 0; dc < 4; dc = dc + 1) begin
        if (key_in[dc] == confirmed_lvl[dc]) begin
          // Level is back to (or still at) the last confirmed value:
          // the stability run restarts.
          db_cnt[dc] <= {CNT_W{1'b0}};
        end else if (db_cnt[dc] == (N - 1)) begin
          // Nth consecutive stable sample of the new level: confirm.
          // The baseline moves even if the event is later dropped.
          confirmed_lvl[dc] <= key_in[dc];
          db_cnt[dc]        <= {CNT_W{1'b0}};
        end else begin
          db_cnt[dc] <= db_cnt[dc] + 1'b1;
        end
      end
    end
  end

  //--------------------------------------------------------------------------
  // 4-entry ordered event queue (shift-register style).
  //
  // q[0] is the head and is presented directly on the evt_* outputs.
  // Entries are ordered oldest confirmation first; a same-cycle batch is
  // appended in ascending channel order.
  //--------------------------------------------------------------------------
  reg [1:0]        q_ch  [0:3];
  reg              q_lvl [0:3];
  reg [CYC_W-1:0]  q_cyc [0:3];
  reg [2:0]        q_cnt;            // number of valid entries, 0..4

  wire pop = (q_cnt != 3'd0) && evt_ready;

  assign evt_valid = (q_cnt != 3'd0);
  assign evt_ch    = q_ch[0];
  assign evt_level = q_lvl[0];
  assign evt_cycle = q_cyc[0];

  //--------------------------------------------------------------------------
  // Admission / drop accounting for the current cycle.
  //
  // free_slots counts the slot freed by this cycle's own pop, so a full
  // queue can accept the event(s) arriving in the same cycle. The batch is
  // traversed channel 0..3 and only the first admit_n confirmed channels
  // are taken -> smallest channel numbers win.
  //--------------------------------------------------------------------------
  integer n_new;
  integer free_slots;
  integer admit_n;
  integer drop_n;
  integer ac;

  always @(*) begin
    n_new = 0;
    for (ac = 0; ac < 4; ac = ac + 1)
      if (ch_conf[ac])
        n_new = n_new + 1;

    free_slots = 4 - q_cnt + (pop ? 1 : 0);

    if (n_new <= free_slots)
      admit_n = n_new;
    else
      admit_n = free_slots;

    drop_n = n_new - admit_n;
  end

  assign drop_evt = (drop_n != 0);
  assign drop_num = drop_n[3:0];

  wire [DROP_W-1:0] drop_add = drop_n;

  //--------------------------------------------------------------------------
  // Next-state queue contents (combinational, fully defaulted -> no latch).
  //--------------------------------------------------------------------------
  reg [1:0]        nq_ch  [0:3];
  reg              nq_lvl [0:3];
  reg [CYC_W-1:0]  nq_cyc [0:3];
  reg [2:0]        nq_cnt;

  always @(*) begin : q_next_comb
    integer mc;

    // Default: hold the whole queue.
    for (mc = 0; mc < 4; mc = mc + 1) begin
      nq_ch[mc]  = q_ch[mc];
      nq_lvl[mc] = q_lvl[mc];
      nq_cyc[mc] = q_cyc[mc];
    end
    nq_cnt = q_cnt;

    // Pop the head: shift surviving entries toward position 0.
    if (pop) begin
      for (mc = 0; mc < 3; mc = mc + 1) begin
        nq_ch[mc]  = q_ch[mc + 1];
        nq_lvl[mc] = q_lvl[mc + 1];
        nq_cyc[mc] = q_cyc[mc + 1];
      end
      nq_cnt = q_cnt - 3'd1;
    end

    // Append the admitted same-cycle batch in ascending channel order.
    begin : append_batch
      integer cur;
      integer taken;
      integer ch;

      cur   = nq_cnt;
      taken = 0;
      for (ch = 0; ch < 4; ch = ch + 1) begin
        if (ch_conf[ch] && (taken < admit_n)) begin
          nq_ch[cur]  = ch[1:0];
          nq_lvl[cur] = key_in[ch];
          nq_cyc[cur] = cyc;        // confirmation-cycle stamp
          cur   = cur + 1;
          taken = taken + 1;
        end
      end
      nq_cnt = cur[2:0];
    end
  end

  //--------------------------------------------------------------------------
  // Queue and drop-counter registers.
  //--------------------------------------------------------------------------
  integer          qc;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      q_cnt    <= 3'd0;
      drop_cnt <= {DROP_W{1'b0}};
      for (qc = 0; qc < 4; qc = qc + 1) begin
        q_ch[qc]  <= 2'd0;
        q_lvl[qc] <= 1'b0;
        q_cyc[qc] <= {CYC_W{1'b0}};
      end
    end else begin
      q_cnt    <= nq_cnt;
      drop_cnt <= drop_cnt + drop_add;
      for (qc = 0; qc < 4; qc = qc + 1) begin
        q_ch[qc]  <= nq_ch[qc];
        q_lvl[qc] <= nq_lvl[qc];
        q_cyc[qc] <= nq_cyc[qc];
      end
    end
  end

endmodule
