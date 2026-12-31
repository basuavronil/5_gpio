// Compile with: 0_common/*.sv 5_gpio/*.sv
// Icarus: iverilog -g2012 -s tb_asep_gpio_ase -o sim 0_common/*.sv 5_gpio/*.sv 5_gpio/tb/tb_asep_gpio_ase.sv && vvp sim
`timescale 1ns/1ps
// Tables 7-42 .. 7-49; configuration commands and data sections share one ID sequence
module tb_asep_gpio_ase;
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

  reg cv = 0, fol = 0; wire cr; reg [1:0] tsm = 0; reg [31:0] tsv = 0; wire mv, mr, ml, le; wire [31:0] md; wire [2:0] mc;
  wire pv, pr, pl, pe; wire [31:0] pd; wire [2:0] pc; integer nle = 0;
  tb_src src (clk, pv, pr, pd, pc, pl, pe);
  tb_sink #(.NAME("packet")) snk (clk, mv, mr, md, mc, ml, 1'b0);
  always @(posedge clk) if (rst_n && le) nle = nle + 1;
  task go;                                       // issue the command, then compare with pk[]
    integer q; begin
      for (q = 0; q < pn; q = q + 1) snk.ex(pk[q]); snk.ex_end(0);
      cv <= 1; @(posedge clk); while (!cr) @(posedge clk); cv <= 0; #1;
    end
  endtask
  task rh(input [6:0] st); begin fol = $urandom; tsm = $urandom; tsv = $urandom; hdr(st, fol, tsm, tsv); end endtask
  task drain; begin while (snk.left(0) > 0) tick(1); tick(5); end endtask
  reg m2 = 0, cok = 0, smo = 0; reg [1:0] cc = 0; reg [3:0] np = 0; reg [12:0] per = 0; reg dv = 0, eg = 0; reg [9:0] dl = 0; reg [15:0] dm = 0; wire dtk;
  wire xv, xr, xl, xe; wire [31:0] xd; wire [2:0] xc; tb_src xs (clk, xv, xr, xd, xc, xl, xe);
  asep_gpio_ase dut (.clk(clk), .rst_n(rst_n), .c_valid(cv), .c_ready(cr), .c_follow(fol), .c_ts_mode(tsm), .c_ts(tsv), .c_mode2(m2), .c_cfg_cmd(cc), .c_cfg_ok(cok), .c_npins(np), .c_period(per), .c_smode(smo),
    .x_valid(xv), .x_ready(xr), .x_data(xd), .x_cnt(xc), .x_last(xl), .d_valid(dv), .d_len(dl), .d_eg(eg), .d_mask(dm), .d_take(dtk), .p_valid(pv), .p_ready(pr), .p_data(pd), .p_cnt(pc), .p_last(pl), .m_valid(mv), .m_ready(mr), .m_data(md), .m_cnt(mc), .m_last(ml), .len_err(le));
  integer k, i, n, a, eid = 1; reg [7:0] v;
  initial begin
    reset;
    for (k = 0; k < 400; k = k + 1) begin
      rh(7'h05); {cc, cok, smo, np, per} = $urandom; m2 = $urandom;
      if (k % 3 != 0) begin
        b({1'b0, eid[6:0]});
        if (cc == 1) b({m2, 7'h20});
        else if (!m2) begin b({1'b0, cc, cc == 2 && cok, np}); for (i = 0; i < 2*np; i = i + 1) begin v = $urandom; b(v); xs.put(v); end if (np > 0) xs.fin(0); end
        else begin b({1'b1, cc, per[12:8]}); b(per[7:0]); b({smo, cc == 2 && cok, 6'd0}); end
        crc_from(0); go;
      end else begin
        eg = $urandom; dm = $urandom | 1; dl = 1 + $urandom % 40; a = 0; for (i = 0; i < 16; i = i + 1) a = a + dm[i];
        if (k % 2) begin dm = 16'h0100 << ($urandom % 7); dm = dm | 1; a = 2; end
        n = eg ? 3*dl : a > 8 ? 2*dl : a > 4 ? dl : a > 2 ? (dl+1)/2 : a == 2 ? (dl+3)/4 : (dl+7)/8;
        b({1'b1, eid[6:0]}); b({eg, 5'd0, dl[9:8]}); b(dl[7:0]); b2(dm); for (i = 0; i < n; i = i + 1) begin v = $urandom; b(v); src.put(v); end src.fin(0); crc_from(0);
        for (i = 0; i < pn; i = i + 1) snk.ex(pk[i]); snk.ex_end(0);
        dv <= 1; @(posedge clk); while (!dtk) @(posedge clk); dv <= 0; #1;
      end
      eid = (eid == 127) ? 1 : eid + 1;
    end
    drain; ck("length errors", nle, 0); finish_tb(snk.errors);
  end
endmodule
