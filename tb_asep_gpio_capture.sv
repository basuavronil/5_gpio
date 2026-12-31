// Compile with: 0_common/*.sv 5_gpio/*.sv
// Icarus: iverilog -g2012 -s tb_asep_gpio_capture -o sim 0_common/*.sv 5_gpio/*.sv 5_gpio/tb/tb_asep_gpio_capture.sv && vvp sim
`timescale 1ns/1ps
// Random pins; every coded section is compared with a model written from Tables 7-50..7-55
module tb_asep_gpio_capture;
// ---- clock, checks and reference packet builder (same text in every testbench)
reg clk = 0, rst_n = 0;
integer errors = 0, checks = 0;
always #5 clk = ~clk;
initial begin #(20_000_000); $display("FAIL: timeout"); $fatal; end

task tick(input integer n); repeat (n) @(posedge clk); endtask
task reset; begin rst_n = 0; tick(4); rst_n <= 1; tick(2); end endtask
task ck(input [255:0] name, input [159:0] got, input [159:0] exp);
  begin
    checks = checks + 1;
    if (got !== exp) begin errors = errors + 1; $display("%0t MISMATCH %0s: got %0h expected %0h", $time, name, got, exp); end
  end
endtask
task finish_tb(input integer extra);
  begin
    errors = errors + extra;
    if (errors == 0) $display("PASS");
    else             $display("FAIL errors=%0d", errors);
    $finish;
  end
endtask

// ---- reference packet: pk[0..pn-1]
reg [7:0] pk [0:131071]; integer pn = 0; integer mhb = 1;
// IEEE 802.3 CRC32, right-shifting form
function [31:0] ref_crc(input integer from, input integer to);
  reg [31:0] c; integer i, k;
  begin
    c = 32'hFFFFFFFF;
    for (i = from; i <= to; i = i + 1) begin
      c = c ^ {24'h0, pk[i]};
      for (k = 0; k < 8; k = k + 1) c = c[0] ? (c >> 1) ^ 32'hEDB88320 : (c >> 1);
    end
    ref_crc = ~c;
  end
endfunction
task b(input [7:0] v);   begin pk[pn] = v; pn = pn + 1; end endtask
task b2(input [15:0] v); begin b(v[15:8]); b(v[7:0]); end endtask
task b3(input [23:0] v); begin b(v[23:16]); b2(v[15:0]); end endtask
task b4(input [31:0] v); begin b2(v[31:16]); b2(v[15:0]); end endtask
task crc_from(input integer from); reg [31:0] c; begin c = ref_crc(from, pn - 1); b4(c); end endtask
task hdr(input [6:0] st, input fol, input [1:0] tsm, input [31:0] tsv);   // Tables 7-4 .. 7-7
  begin
    pn = 0; b({st, fol}); b({6'd0, tsm}); mhb = 1;
    if (tsm != 0) begin b4(tsv); mhb = 5; end
  end
endtask

  reg en = 0, eg = 0, tk = 0, ts = 0, dt = 0; reg [15:0] mask = 0, pins = 0; reg [12:0] per = 1; wire dv, de, pv, pr, pl, ovf; wire [9:0] dl; wire [15:0] dm; wire [31:0] pd; wire [2:0] pc;
  asep_gpio_capture dut (.clk(clk), .rst_n(rst_n), .en(en), .eg_mode(eg), .pin_mask(mask), .period(per), .tick(tk), .tdd_start(ts), .pins(pins),
    .d_valid(dv), .d_len(dl), .d_eg(de), .d_mask(dm), .d_take(dt), .p_valid(pv), .p_ready(pr), .p_data(pd), .p_cnt(pc), .p_last(pl), .ovf(ovf));
  tb_sink #(.NAME("section")) snk (clk, pv, pr, pd, pc, pl, 1'b0);
  integer lens[$], novf = 0, nsec = 0, g; always @(posedge clk) if (rst_n && ovf) novf = novf + 1;
  always @(posedge clk) begin
    dt <= 0;
    if (dv && !dt && !pv) begin
      dt <= 1; if (lens.size() == 0) ck("unexpected section", 1, 0);
      else begin g = lens.pop_front(); ck("header", {de, dm, dl}, {eg, mask, 10'd0 | g[9:0]}); nsec = nsec + 1; end
    end
  end
  // ---- model
  integer lim = 0;
  reg [15:0] smp [0:2047], prev, init; integer ns = 0, np, sec = 0, seen; integer i, j, w, nb, ne; reg [7:0] acc;
  function integer cnt1(input [15:0] m); integer q; begin cnt1 = 0; for (q = 0; q < 16; q = q + 1) cnt1 = cnt1 + m[q]; end endfunction
  task bit1(input v); begin acc = {acc[6:0], v}; nb = nb + 1; if (nb % 8 == 0) snk.ex(acc); end endtask
  task close; begin
      if (lim && ns > 1023) ns = 1023; np = cnt1(mask); nb = 0; acc = 0; ne = 0;
      if (!eg) begin
        w = np > 8 ? 16 : np > 4 ? 8 : np > 2 ? 4 : np;
        for (i = 0; i < ns; i = i + 1) begin
          for (j = 0; j < 16; j = j + 1) if (mask[j]) bit1(smp[i][j]);
          for (j = np; j < w; j = j + 1) bit1(1'b0);
        end
        while (nb % 8 != 0) bit1(1'b0); snk.ex_end(0); lens.push_back(ns);
      end else begin
        if (!seen) prev = smp[0]; init = prev;
        for (i = 0; i < ns; i = i + 1) begin
          for (j = 0; j < 16; j = j + 1) if (mask[j] && smp[i][j] != prev[j]) begin
            snk.ex({init[j], j[3:0], sec[5:3]}); snk.ex({sec[2:0], i[12:8]}); snk.ex(i[7:0]); ne = ne + 1; end
          prev = smp[i];
        end
        if (ne > 0) begin snk.ex_end(0); lens.push_back(ne); end
      end
      prev = smp[ns-1]; seen = 1; sec = (sec + 1) % 64; ns = 0;
  end endtask
  task run(input e, input [15:0] m, input integer p, input integer tdd, input integer sections, input integer rate);
    integer t, s;
    begin
      eg = e; mask = m; per = p; seen = 0; ns = 0; en <= 1; tick(1);
      for (s = 0; s <= sections; s = s + 1) for (t = 0; t < (s == sections ? 1 : tdd); t = t + 1) begin
        if (t == 0 && s > 0) close;
        for (i = 0; i < 16; i = i + 1) if ($urandom % rate == 0) pins[i] = ~pins[i];
        tk <= 1; ts <= (t == 0); if (t % p == 0) begin smp[ns] = pins & m; ns = ns + 1; end
        tick(1); #1; tk <= 0; ts <= 0; tick(3); #1;
      end
      en <= 0; tick(20); while (snk.left(0) > 0) tick(1); tick(10); ck("all sections sent", lens.size(), 0);
      sec = (sec + 1) % 64;                               // the unfinished section also used a number
    end
  endtask
  initial begin
    reset;
    run(0, 16'h0010, 1, 101, 4, 2);  run(0, 16'h8001, 1, 50, 4, 2);  run(0, 16'h0E00, 2, 77, 4, 2);  run(0, 16'h00F0, 1, 33, 4, 2);
    run(0, 16'h01F1, 3, 100, 4, 2);  run(0, 16'h01FF, 1, 64, 4, 2);  run(0, 16'hFFFF, 1, 1023, 3, 2);
    run(1, 16'h0001, 1, 400, 4, 9);  run(1, 16'h8421, 2, 700, 70, 40); run(1, 16'hFFFF, 4, 400, 4, 200);
    ck("overflow", novf, 0); ck("sections seen", nsec > 95, 1);
    lim = 1; run(0, 16'h0008, 1, 1100, 2, 2); ck("more than 1023 samples: cut and flagged", novf > 0, 1);
    finish_tb(snk.errors);
  end
endmodule
