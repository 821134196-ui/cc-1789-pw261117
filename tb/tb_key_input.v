//==============================================================================
// tb_key_input.v
//
// Self-checking testbench for key_input_4ch. The N (stable-cycle count) is a
// top-level parameter overridden by sim/run.sh, so the same suite runs for
// N=1, N=2 and N=3.
//
// Coverage (each N run):
//   P1 reset idle -> no spurious events
//   P2 single channel rise/fall at exactly N stable beats, stamp checked
//   P3 bounce one beat short of N (N>=2) rejected; N=1 immediate confirm
//   P4 four channels change in the SAME cycle -> delivered ch0..ch3 with
//      identical confirmation stamp, one per cycle
//   P5 queue full + same-cycle pop/push -> capacity keeps smallest channel
//      (free=1), 3 drops counted, stall head held unchanged, recovery one
//      entry/cycle, dropped changes never re-reported and their baseline
//      effect is proven by a follow-up probe
//   P6 overflow with no pop and free=2 -> smallest two of a 4-event batch
//      kept, 2 drops, ordered delivery after release
//   P7 2500-cycle randomized waveform (random walks + 1-cycle glitches +
//      random ready stalls) with cycle-by-cycle DUT-vs-reference comparison
//
// Checks run continuously:
//   - every negedge: DUT vs ref valid/ch/level/cycle/drop counters;
//   - every negedge while stalled: presented head must be unchanged;
//   - every posedge handshake: delivery logged for DUT and ref;
//   - directed phases compare the exact ordered delivery list including
//     the confirmation-cycle stamp against hand-computed expectations.
//
// Pass criterion: the final line contains "RESULT N=<N>: PASSED".
//==============================================================================
`timescale 1ns/1ps

module tb_key_input #(
  parameter integer N     = 3,
  parameter integer CYC_W = 16,
  parameter integer DROP_W = 16
);

  //--------------------------------------------------------------------------
  // Clock / reset / stimulus
  //--------------------------------------------------------------------------
  reg               clk       = 1'b0;
  reg               rst_n     = 1'b0;
  reg [3:0]         key_in    = 4'h0;
  reg               evt_ready = 1'b0;

  always #5 clk = ~clk;          // 10 ns period

  integer           rseed;
  integer           rand_cycles;
  reg [1023:0]      vcd_path;

  initial begin
    rseed       = 12345;
    rand_cycles = 2500;
    $value$plusargs("seed=%d", rseed);
    $value$plusargs("randcycles=%d", rand_cycles);
    if ($value$plusargs("vcd=%s", vcd_path)) begin
      $dumpfile(vcd_path);
      // Dump the DUT hierarchy only (the TB keeps large scoreboard arrays).
      $dumpvars(0, tb_key_input.dut);
    end
  end

  //--------------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------------
  wire             evt_valid;
  wire [1:0]       evt_ch;
  wire             evt_level;
  wire [CYC_W-1:0] evt_cycle;
  wire [CYC_W-1:0] dut_cyc;
  wire [DROP_W-1:0] drop_cnt;
  wire             drop_evt;
  wire [3:0]       drop_num;

  key_input_4ch #(
`ifdef GATE_SIM
    // Gate-level netlist: parameters were baked in by Yosys (N=3, widths 16).
`else
    .N        (N),
    .CYC_W    (CYC_W),
    .DROP_W   (DROP_W),
    .RST_LEVEL(4'h0)
`endif
  ) dut (
    .clk       (clk),
    .rst_n     (rst_n),
    .key_in    (key_in),
    .evt_valid (evt_valid),
    .evt_ch    (evt_ch),
    .evt_level (evt_level),
    .evt_cycle (evt_cycle),
    .evt_ready (evt_ready),
    .cycle_cnt (dut_cyc),
    .drop_cnt  (drop_cnt),
    .drop_evt  (drop_evt),
    .drop_num  (drop_num)
  );

  //--------------------------------------------------------------------------
  // Independent golden reference (circular queue)
  //--------------------------------------------------------------------------
  wire             ref_valid;
  wire [1:0]       ref_ch;
  wire             ref_level;
  wire [CYC_W-1:0] ref_cyc;
  wire [CYC_W-1:0] ref_cyc_cnt;
  wire [DROP_W-1:0] ref_drop_cnt;
  wire             ref_drop_evt;
  wire [3:0]       ref_drop_num;

  ref_key_model #(
    .N        (N),
    .CYC_W    (CYC_W),
    .DROP_W   (DROP_W),
    .RST_LEVEL(4'h0)
  ) golden (
    .clk       (clk),
    .rst_n     (rst_n),
    .key_in    (key_in),
    .evt_valid (ref_valid),
    .evt_ch    (ref_ch),
    .evt_level (ref_level),
    .evt_cycle (ref_cyc),
    .evt_ready (evt_ready),
    .cycle_cnt (ref_cyc_cnt),
    .drop_cnt  (ref_drop_cnt),
    .drop_evt  (ref_drop_evt),
    .drop_num  (ref_drop_num)
  );

  //--------------------------------------------------------------------------
  // Error accounting
  //--------------------------------------------------------------------------
  integer err_cnt;
  integer cmp_shown;

  task check;
    input        cond;
    input [127:0] tag;
    begin
      if (!cond) begin
        err_cnt = err_cnt + 1;
        $display("  [FAIL] %0s", tag);
      end
    end
  endtask

  //--------------------------------------------------------------------------
  // Delivery logs captured at posedge. DUT/ref outputs are NBA registers, so
  // reading them in the posedge active region sees the entry transferred by
  // this handshake (the old head).
  //--------------------------------------------------------------------------
  localparam integer LOG_MAX = 16384;

  reg [1:0]        log_ch  [0:LOG_MAX-1];
  reg              log_lvl [0:LOG_MAX-1];
  reg [CYC_W-1:0]  log_cyc [0:LOG_MAX-1];
  integer          log_n;

  reg [1:0]        rlog_ch  [0:LOG_MAX-1];
  reg              rlog_lvl [0:LOG_MAX-1];
  reg [CYC_W-1:0]  rlog_cyc [0:LOG_MAX-1];
  integer          rlog_n;

  // Expected (hand-computed) delivery list for directed phases.
  reg [1:0]        exp_ch  [0:LOG_MAX-1];
  reg              exp_lvl [0:LOG_MAX-1];
  reg [CYC_W-1:0]  exp_cyc [0:LOG_MAX-1];
  integer          exp_n;

  always @(posedge clk) begin : monitor
    if (rst_n) begin
      if (evt_valid && evt_ready) begin
        if (log_n < LOG_MAX) begin
          log_ch[log_n]  = evt_ch;
          log_lvl[log_n] = evt_level;
          log_cyc[log_n] = evt_cycle;
        end else begin
          err_cnt = err_cnt + 1;
          $display("  [FAIL] DUT delivery log overflow");
        end
        log_n = log_n + 1;
        $display("  DEL DUT t=%0t ch=%0d lvl=%0d stamp=%0d",
                 $time, evt_ch, evt_level, evt_cycle);
      end
      if (ref_valid && evt_ready) begin
        if (rlog_n < LOG_MAX) begin
          rlog_ch[rlog_n]  = ref_ch;
          rlog_lvl[rlog_n] = ref_level;
          rlog_cyc[rlog_n] = ref_cyc;
        end
        rlog_n = rlog_n + 1;
      end
      if (drop_num != 4'd0)
        $display("  DROP   t=%0t this_cycle=%0d cum_reg=%0d",
                 $time, drop_num, drop_cnt);
    end
  end

  //--------------------------------------------------------------------------
  // Cycle-by-cycle DUT vs reference comparison (settled at negedge).
  //--------------------------------------------------------------------------
  always @(negedge clk) begin : cmp_monitor
    if (rst_n) begin
      if ((evt_valid !== ref_valid) ||
          (evt_valid &&
             ((evt_ch !== ref_ch) ||
              (evt_level !== ref_level) ||
              (evt_cycle !== ref_cyc))) ||
          (drop_cnt !== ref_drop_cnt) ||
          (drop_num !== ref_drop_num) ||
          (drop_evt !== ref_drop_evt) ||
          (dut_cyc !== ref_cyc_cnt)) begin
        err_cnt = err_cnt + 1;
        if (cmp_shown < 40) begin
          cmp_shown = cmp_shown + 1;
          $display("  [CMP-FAIL] t=%0t key=%b rdy=%b | DUT v=%b ch=%0d lv=%b cy=%0d dc=%0d dn=%0d | REF v=%b ch=%0d lv=%b cy=%0d dc=%0d dn=%0d",
                   $time, key_in, evt_ready,
                   evt_valid, evt_ch, evt_level, evt_cycle, drop_cnt, drop_num,
                   ref_valid, ref_ch, ref_level, ref_cyc, ref_drop_cnt, ref_drop_num);
        end
      end
    end
  end

  //--------------------------------------------------------------------------
  // Stall-hold property: while valid && !ready the presented head must not
  // change from the first stalled cycle to the next.
  //--------------------------------------------------------------------------
  reg             st_held;
  reg [1:0]       st_ch;
  reg             st_lv;
  reg [CYC_W-1:0] st_cy;

  always @(negedge clk) begin : stall_check
    if (!rst_n) begin
      st_held = 1'b0;
    end else if (evt_valid && !evt_ready) begin
      if (st_held) begin
        if ((evt_ch !== st_ch) || (evt_level !== st_lv) ||
            (evt_cycle !== st_cy)) begin
          err_cnt = err_cnt + 1;
          $display("  [STALL-FAIL] head changed while ready low at t=%0t", $time);
        end
      end else begin
        st_held = 1'b1;
        st_ch  = evt_ch;
        st_lv  = evt_level;
        st_cy  = evt_cycle;
      end
    end else begin
      st_held = 1'b0;
    end
  end

  //--------------------------------------------------------------------------
  // Tasks / helpers
  //--------------------------------------------------------------------------
  task do_reset;
    begin
      rst_n     = 1'b0;
      key_in    = 4'h0;
      evt_ready = 1'b0;
      repeat (3) @(posedge clk);
      @(negedge clk);
      rst_n = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  // Drive key vector at the next negedge (inputs change after a clock edge
  // and are first sampled at the following posedge). Returns the stamp the
  // DUT will assign if the new level survives N samples: at the drive
  // negedge the cycle counter reads j+1, and the Nth sample edge stamps
  // j+N = dut_cyc + N - 1.
  task drive_stamp;
    input  [3:0]            v;
    output [CYC_W-1:0]      s;
    begin
      @(negedge clk);
      key_in = v;
      s      = dut_cyc + N - 1;
    end
  endtask

  task expect_ev;
    input [1:0]            c;
    input                  l;
    input [CYC_W-1:0]      cy;
    begin
      exp_ch[exp_n]  = c;
      exp_lvl[exp_n] = l;
      exp_cyc[exp_n] = cy;
      exp_n = exp_n + 1;
    end
  endtask

  task wait_log;
    input  integer target;
    input  integer max_cyc;
    output integer ok;
    integer t;
    begin
      t  = 0;
      ok = 0;
      while ((log_n < target) && (t < max_cyc)) begin
        @(negedge clk);
        t = t + 1;
      end
      ok = (log_n >= target) ? 1 : 0;
    end
  endtask

  task wait_empty;
    input  integer max_cyc;
    output integer ok;
    integer t;
    begin
      t  = 0;
      ok = 0;
      while (evt_valid && (t < max_cyc)) begin
        @(negedge clk);
        t = t + 1;
      end
      ok = evt_valid ? 0 : 1;
    end
  endtask

  task check_log_range;
    input integer        base;
    input integer        cnt;
    input [127:0]        tag;
    integer i;
    begin
      for (i = 0; i < cnt; i = i + 1) begin
        if ((log_ch[base+i]  !== exp_ch[base+i]) ||
            (log_lvl[base+i] !== exp_lvl[base+i]) ||
            (log_cyc[base+i] !== exp_cyc[base+i])) begin
          err_cnt = err_cnt + 1;
          $display("  [FAIL] %0s [#%0d] got ch=%0d lvl=%b stamp=%0d | exp ch=%0d lvl=%b stamp=%0d",
                   tag, base+i,
                   log_ch[base+i], log_lvl[base+i], log_cyc[base+i],
                   exp_ch[base+i], exp_lvl[base+i], exp_cyc[base+i]);
        end
      end
    end
  endtask

  function integer count_event;
    input integer          b;
    input [1:0]            ch;
    input                  lvl;
    input [CYC_W-1:0]      cy;
    integer i;
    integer n;
    begin
      n = 0;
      for (i = b; i < log_n; i = i + 1)
        if ((log_ch[i] === ch) && (log_lvl[i] === lvl) &&
            (log_cyc[i] === cy))
          n = n + 1;
      count_event = n;
    end
  endfunction

  task compare_logs;
    integer i;
    begin
      check(log_n == rlog_n, "DUT and reference delivery counts equal");
      if (log_n == rlog_n) begin
        for (i = 0; i < log_n; i = i + 1) begin
          if ((log_ch[i]  !== rlog_ch[i]) ||
              (log_lvl[i] !== rlog_lvl[i]) ||
              (log_cyc[i] !== rlog_cyc[i])) begin
            err_cnt = err_cnt + 1;
            $display("  [FAIL] log mismatch #%0d DUT=(ch=%0d,l=%b,cy=%0d) REF=(ch=%0d,l=%b,cy=%0d)",
                     i, log_ch[i], log_lvl[i], log_cyc[i],
                     rlog_ch[i], rlog_lvl[i], rlog_cyc[i]);
          end
        end
      end
    end
  endtask

  // Randomized waveform: per-channel random walk, occasional one-cycle
  // glitches, and a ready signal with longish stalls.
  task run_random;
    input integer cycles;
    integer       i;
    integer       c;
    integer       r;
    integer       hold;
    reg [3:0]     rkey;
    begin
      rkey = key_in;
      hold = 0;
      for (i = 0; i < cycles; i = i + 1) begin
        @(negedge clk);
        for (c = 0; c < 4; c = c + 1)
          if (($random(rseed) & 32'h7) == 0)
            rkey[c] = ~rkey[c];
        key_in = rkey;
        // One-cycle glitch on a random channel (restored next negedge).
        if (($random(rseed) & 32'h1f) == 0) begin
          c = $random(rseed) & 3;
          key_in[c] = ~key_in[c];
        end
        if (hold > 0) begin
          hold = hold - 1;
        end else begin
          r = $random(rseed) & 32'h1f;
          if (r < 14) begin
            evt_ready = 1'b1;
            hold = 1 + ($random(rseed) & 3);     // ready for 1..4 cyc
          end else if (r < 24) begin
            evt_ready = 1'b0;
            hold = 2 + ($random(rseed) & 7);     // stall for 2..9 cyc
          end else begin
            evt_ready = $random(rseed) & 1;
            hold = 1;
          end
        end
      end
    end
  endtask

  // Global watchdog.
  initial begin : watchdog
    #2_000_000;
    $display("==== RESULT N=%0d: FAILED (watchdog timeout) ====", N);
    $finish(1);
  end

  //--------------------------------------------------------------------------
  // Directed + random stimulus
  //--------------------------------------------------------------------------
  initial begin : stim
    integer base;
    integer ebase;
    integer ok;
    integer bd;
    integer c;
    integer last_n;
    integer stable;
    reg [CYC_W-1:0] s;
    reg [CYC_W-1:0] s_old;
    reg [CYC_W-1:0] s_new;
    reg [CYC_W-1:0] sA;
    reg [CYC_W-1:0] sB;
    reg [1:0]       hc;
    reg             hl;
    reg [CYC_W-1:0] hcy;
    integer         k;

    err_cnt    = 0;
    cmp_shown  = 0;
    log_n      = 0;
    rlog_n     = 0;
    exp_n      = 0;

    do_reset();
    $display("==========================================================");
    $display(" TB key_input_4ch  N=%0d  CYC_W=%0d  seed=%0d", N, CYC_W, rseed);
    $display("==========================================================");

    //---- P1: idle after reset -------------------------------------------
    $display("--- P1 idle ---");
    @(negedge clk);
    evt_ready = 1'b1;
    repeat (N + 4) @(posedge clk);
    check(log_n == 0, "P1 no spurious delivery after reset");
    check(drop_cnt == 0, "P1 drop counter zero");

    //---- P2: ch0 rise then fall at exactly N stable beats ---------------
    $display("--- P2 single channel exact-N timing ---");
    base  = log_n;
    ebase = exp_n;
    check(base == ebase, "P2 expectation marker aligned");

    drive_stamp(4'b0001, s);
    expect_ev(2'd0, 1'b1, s);
    wait_log(base + 1, 10*N + 30, ok);
    check(ok == 1, "P2 ch0 rise delivered within timeout");
    check(log_n == base + 1, "P2 exactly one rise delivery");
    check_log_range(base, 1, "P2 ch0 rise ch/level/stamp");

    base = log_n;
    drive_stamp(4'b0000, s);
    expect_ev(2'd0, 1'b0, s);
    wait_log(base + 1, 10*N + 30, ok);
    check(ok == 1, "P2 ch0 fall delivered within timeout");
    check(log_n == base + 1, "P2 exactly one fall delivery");
    check_log_range(base, 1, "P2 ch0 fall ch/level/stamp");

    //---- P3: bounce one beat short of N ----------------------------------
    $display("--- P3 short bounce / N=1 immediate ---");
    if (N >= 2) begin
      base = log_n;
      drive_stamp(4'b0010, s);            // ch1 rises at drive negedge
      repeat (N - 1) @(negedge clk);     // only N-1 sampled stable beats
      key_in = 4'b0000;                   // bounce back one beat early
      repeat (N + 5) @(posedge clk);
      check(log_n == base, "P3 N-1-beat bounce confirms nothing");
      check(drop_cnt == 0, "P3 no drops during bounce");

      drive_stamp(4'b0010, s);          // now hold stable for N beats
      expect_ev(2'd1, 1'b1, s);
      wait_log(base + 1, 10*N + 30, ok);
      check(ok == 1, "P3 ch1 stable rise after bounce delivered");
      check(log_n == base + 1, "P3 exactly one event after stable hold");
      check_log_range(base, 1, "P3 ch1 stable rise fields");

      base = log_n;
      drive_stamp(4'b0000, s);
      expect_ev(2'd1, 1'b0, s);
      wait_log(base + 1, 10*N + 30, ok);
      check(ok == 1, "P3 ch1 fall delivered");
      check_log_range(base, 1, "P3 ch1 fall fields");
    end else begin
      // N=1: a change present at one sample confirms on that sample.
      base = log_n;
      @(negedge clk);
      key_in = 4'b0100;
      s = dut_cyc + N - 1;              // == dut_cyc
      expect_ev(2'd2, 1'b1, s);
      wait_log(base + 1, 30, ok);
      check(ok == 1, "P3N1 ch2 immediate confirm");
      check_log_range(base, 1, "P3N1 ch2 immediate stamp");

      base = log_n;
      drive_stamp(4'b0000, s);
      expect_ev(2'd2, 1'b0, s);
      wait_log(base + 1, 30, ok);
      check(ok == 1, "P3N1 ch2 fall");
      check_log_range(base, 1, "P3N1 ch2 fall stamp");
    end

    //---- P4: four channels confirm same cycle, ordered batch -------------
    $display("--- P4 four-channel same-cycle batch ---");
    @(negedge clk);
    evt_ready = 1'b1;
    wait_empty(40, ok);
    repeat (N + 2) @(posedge clk);

    base = log_n;
    drive_stamp(4'b1111, s);
    for (c = 0; c < 4; c = c + 1)
      expect_ev(c[1:0], 1'b1, s);
    wait_log(base + 4, 12*N + 40, ok);
    check(ok == 1, "P4 four-event batch delivered");
    check(log_n == base + 4, "P4 exactly four deliveries");
    check_log_range(base, 4, "P4 order ch0..3 with shared stamp");
    check(drop_cnt == 0, "P4 batch into empty queue: zero drops");

    // Drain the matching all-low fall batch to return baselines to 0.
    base = log_n;
    drive_stamp(4'b0000, s);
    for (c = 0; c < 4; c = c + 1)
      expect_ev(c[1:0], 1'b0, s);
    wait_log(base + 4, 12*N + 40, ok);
    check(ok == 1, "P4 fall batch delivered");
    check_log_range(base, 4, "P4 fall order ch0..3");
    wait_empty(40, ok);

    //---- P5: stall hold + full queue same-cycle push/pop -----------------
    $display("--- P5 full queue, same-cycle push/pop, drop priority ---");
    @(negedge clk);
    evt_ready = 1'b0;                    // stall the data port
    bd = drop_cnt;

    base = log_n;
    drive_stamp(4'b1111, s_old);         // fill queue with 4 rise events
    repeat (N + 2) @(posedge clk);
    check(evt_valid === 1'b1, "P5 queue full: valid");
    check((evt_ch === 2'd0) && (evt_level === 1'b1) &&
          (evt_cycle === s_old), "P5 presented head is old batch ch0");
    check(drop_cnt == bd, "P5 filling full queue drops nothing");

    // Head must remain identical while stalled.
    hc = evt_ch; hl = evt_level; hcy = evt_cycle;
    for (k = 0; k < 5; k = k + 1)
      @(negedge clk);
    check((evt_valid === 1'b1) && (evt_ch === hc) &&
          (evt_level === hl) && (evt_cycle === hcy),
          "P5 head held unchanged for 5 stalled cycles");

    // New all-low batch starts counting; release ready at the negedge just
    // before the Nth sample edge so pop and the 4 confirms coincide.
    base = log_n;
    drive_stamp(4'b0000, s_new);
    repeat (N - 1) @(negedge clk);
    evt_ready = 1'b1;

    @(posedge clk);                      // the simultaneous in/out edge
    check(drop_num == 4'd3, "P5 overflow edge reports 3 drops");
    check(drop_evt === 1'b1, "P5 drop_evt asserted");

    expect_ev(2'd0, 1'b1, s_old);        // pop of old head (same edge)
    expect_ev(2'd1, 1'b1, s_old);
    expect_ev(2'd2, 1'b1, s_old);
    expect_ev(2'd3, 1'b1, s_old);
    expect_ev(2'd0, 1'b0, s_new);        // free slot after pop: keep ch0

    wait_log(base + 5, 20*N + 60, ok);
    check(ok == 1, "P5 five events delivered after simultaneous in/out");
    check(log_n == base + 5, "P5 exactly five deliveries");
    check_log_range(base, 5, "P5 old ch0..3 then admitted new ch0");
    check(drop_cnt == bd + 3, "P5 cumulative drop count == 3");

    // Dropped larger-channel fall events must never appear.
    check(count_event(base, 2'd1, 1'b0, s_new) == 0,
          "P5 dropped ch1 change not re-reported");
    check(count_event(base, 2'd2, 1'b0, s_new) == 0,
          "P5 dropped ch2 change not re-reported");
    check(count_event(base, 2'd3, 1'b0, s_new) == 0,
          "P5 dropped ch3 change not re-reported");
    repeat (N + 5) @(posedge clk);
    check(log_n == base + 5, "P5 no late/re-reported events after settle");
    check(drop_cnt == bd + 3, "P5 drop count stays stable");

    // The dropped fall batch still updated every channel's confirmed level:
    // ch1 baseline is now 0, so driving ch1 high must confirm a fresh rise.
    base = log_n;
    drive_stamp(4'b0010, s);
    expect_ev(2'd1, 1'b1, s);
    wait_log(base + 1, 10*N + 30, ok);
    check(ok == 1, "P5 baseline absorbed dropped ch1 change (fresh rise)");
    check_log_range(base, 1, "P5 probe ch1 rise");

    base = log_n;
    drive_stamp(4'b0000, s);
    expect_ev(2'd1, 1'b0, s);
    wait_log(base + 1, 10*N + 30, ok);
    check(ok == 1, "P5 probe ch1 restore");
    check_log_range(base, 1, "P5 probe ch1 fall");
    wait_empty(40, ok);

    //---- P6: overflow without pop, free=2, smallest two kept --------------
    $display("--- P6 overflow no-pop, capacity priority free=2 ---");
    do_reset();
    @(negedge clk);
    evt_ready = 1'b0;
    bd = drop_cnt;

    base = log_n;
    drive_stamp(4'b0011, sA);            // ch0,ch1 rise: queue gets 2
    repeat (N + 2) @(posedge clk);
    check((evt_valid === 1'b1) && (evt_ch === 2'd0) &&
          (evt_level === 1'b1) && (evt_cycle === sA),
          "P6 two-event queue head is ch0/sA");

    // All four channels change 0011 -> 1100 in the same cycle batch.
    drive_stamp(4'b1100, sB);
    repeat (N) @(posedge clk);           // exactly the overflow edge
    check(drop_num == 4'd2, "P6 overflow edge reports 2 drops");
    @(negedge clk);
    check(drop_cnt == bd + 2, "P6 cumulative drops == 2");
    check((evt_ch === 2'd0) && (evt_cycle === sA),
          "P6 head remains old while stalled");
    for (k = 0; k < 4; k = k + 1)
      @(negedge clk);
    check((evt_valid === 1'b1) && (evt_ch === 2'd0) &&
          (evt_cycle === sA), "P6 head held through stall");

    @(negedge clk);
    evt_ready = 1'b1;
    base = log_n;
    expect_ev(2'd0, 1'b1, sA);           // old O0
    expect_ev(2'd1, 1'b1, sA);           // old O1
    expect_ev(2'd0, 1'b0, sB);          // admitted batch smallest ch
    expect_ev(2'd1, 1'b0, sB);          // admitted batch next ch
    wait_log(base + 4, 20*N + 60, ok);
    check(ok == 1, "P6 four deliveries after release");
    check(log_n == base + 4, "P6 exactly four deliveries");
    check_log_range(base, 4, "P6 order and smallest-channel priority");
    check(count_event(base, 2'd2, 1'b1, sB) == 0,
          "P6 dropped ch2 absent from stream");
    check(count_event(base, 2'd3, 1'b1, sB) == 0,
          "P6 dropped ch3 absent from stream");
    repeat (N + 5) @(posedge clk);
    check(log_n == base + 4, "P6 no re-report after settle");
    wait_empty(40, ok);

    //---- P7: randomized stress ------------------------------------------
    $display("--- P7 randomized stress (%0d cycles) ---", rand_cycles);
    do_reset();
    @(negedge clk);
    run_random(rand_cycles);

    // Drain: force all keys low and ready high, then wait for log settle.
    @(negedge clk);
    key_in    = 4'h0;
    evt_ready = 1'b1;
    repeat (2*N + 30) @(posedge clk);
    last_n  = log_n;
    stable  = 0;
    while (stable < 25) begin
      @(negedge clk);
      if (log_n == last_n)
        stable = stable + 1;
      else begin
        stable = 0;
        last_n = log_n;
      end
    end
    repeat (10) @(negedge clk);

    //---- Final cross-checks ---------------------------------------------
    $display("--- final comparison ---");
    compare_logs();
    check(drop_cnt === ref_drop_cnt, "final DUT/ref drop counters equal");
    check(dut_cyc === ref_cyc_cnt, "DUT/ref cycle counters equal");

    #20;  // let all monitor/checker evaluations settle
    if (err_cnt == 0)
      $display("==== RESULT N=%0d: PASSED (deliveries=%0d drops=%0d) ====",
               N, log_n, drop_cnt);
    else
      $display("==== RESULT N=%0d: FAILED errors=%0d (deliveries=%0d drops=%0d) ====",
               N, err_cnt, log_n, drop_cnt);
    $finish;
  end

endmodule
