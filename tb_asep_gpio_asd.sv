// Compile with: 0_common/*.sv 5_gpio/*.sv
// Icarus: iverilog -g2012 -s tb_asep_gpio_asd -o sim 0_common/*.sv 5_gpio/*.sv 5_gpio/tb/tb_asep_gpio_asd.sv && vvp sim
`timescale 1ns/1ps
module tb_asep_gpio_asd;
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

  wire sv, sr, sl, se, hv, dn, ok, xc, xl, xt, xa, fo; wire [31:0] sd, tsq; wire [2:0] sc; wire [1:0] tsmq;
  wire pv, pr, pl; wire [31:0] pd; wire [2:0] pc; reg fol; reg [1:0] tsm; reg [31:0] tsv;
  tb_src src (clk, sv, sr, sd, sc, sl, se);
  integer nd = 0; reg [4:0] st; always @(posedge clk) if (dn) begin nd = nd + 1; st = {ok, xc, xl, xt, xa}; end
  task rh(input [6:0] s); begin fol = $urandom; tsm = $urandom; tsv = $urandom; hdr(s, fol, tsm, tsv); end endtask
  task go(input [4:0] exp);                      // send pk[], wait for done, check {ok,crc,len,type,abort}
    integer q, n0; begin
      n0 = nd; for (q = 0; q < pn; q = q + 1) src.put(pk[q]); src.fin(0);
      while (nd == n0) tick(1); #1; ck("status", st, exp);
      if (exp[4]) ck("common header", {fo, tsmq, tsq}, {fol, tsm, tsm == 0 ? 32'h0 : tsv});
    end
  endtask
  tb_sink #(.NAME("payload")) snk (clk, pv, pr, pd, pc, pl, 1'b0);
  wire isd, m2, cok, smo, eg, vv, vl, gv, gi, gl; wire [6:0] id; wire [1:0] cc; wire [3:0] np, gp; wire [12:0] per, gpos; wire [9:0] len; wire [15:0] mask, vp; wire [5:0] gs; reg vr = 0, gr = 0;
  asep_gpio_asd dut (.clk(clk), .rst_n(rst_n), .s_valid(sv), .s_ready(sr), .s_data(sd), .s_cnt(sc), .s_last(sl), .s_err(se), .h_valid(hv), .done(dn), .ok(ok),
    .e_crc(xc), .e_len(xl), .e_type(xt), .e_abort(xa), .follow(fo), .ts_mode(tsmq), .ts(tsq), .is_data(isd), .pkt_id(id), .mode2(m2), .cfg_cmd(cc), .cfg_ok(cok), .npins(np), .period(per), .smode(smo), .eg(eg),
    .length(len), .mask(mask), .p_valid(pv), .p_ready(pr), .p_data(pd), .p_cnt(pc), .p_last(pl), .v_valid(vv), .v_ready(vr), .v_pins(vp), .v_last(vl), .g_valid(gv), .g_ready(gr),
    .g_init(gi), .g_pin(gp), .g_section(gs), .g_pos(gpos), .g_last(gl));
  reg [16:0] vq[$], x; reg [24:0] gq[$], y; integer extra = 0;
  always @(posedge clk) begin vr <= $urandom % 4 != 0; gr <= $urandom % 3 != 0;
    if (vv && vr) begin if (vq.size() == 0) extra = extra + 1; else begin x = vq.pop_front(); ck("sample", {vl, vp}, x); end end
    if (gv && gr) begin if (gq.size() == 0) extra = extra + 1; else begin y = gq.pop_front(); ck("edge", {gl, gi, gp, gs, gpos}, y); end end end
  integer k, i, j, n, a, w, nb; reg [7:0] v, acc; reg [15:0] m, s; reg [23:0] g; reg [12:0] p;
  task bit1(input z); begin acc = {acc[6:0], z}; nb = nb + 1; if (nb % 8 == 0) b(acc); end endtask
  initial begin
    reset;
    for (k = 0; k < 240; k = k + 1) begin
      rh(7'h05); n = 1 + $urandom % 60; p = $urandom; v = $urandom; nb = 0; acc = 0;
      case (k % 4)
        0: begin b(8'h11); b({1'b0, 2'd0, 1'b1, v[3:0]}); for (i = 0; i < 2*v[3:0]; i = i + 1) begin acc = $urandom; b(acc); snk.ex(acc); end if (v[3:0] > 0) snk.ex_end(0);
             crc_from(0); go(5'b10000); ck("mode 1", {isd, id, m2, cc, cok, np}, {1'b0, 7'h11, 1'b0, 2'd0, 1'b1, v[3:0]}); end
        1: begin b(8'h12); b({1'b1, 2'd2, p[12:8]}); b(p[7:0]); b({v[1:0], 6'd0}); crc_from(0); go(5'b10000); ck("mode 2", {m2, cc, per, smo, cok}, {1'b1, 2'd2, p, v[1:0]}); end
        2: begin a = 1 + (k / 4) % 16; m = 0; while (a > 0) begin j = $urandom % 16; if (!m[j]) begin m[j] = 1; a = a - 1; end end a = 1 + (k / 4) % 16;
             w = a > 8 ? 16 : a > 4 ? 8 : a > 2 ? 4 : a; b(8'h93); b2(n); b2(m);
             for (i = 0; i < n; i = i + 1) begin s = $urandom; s = s & m; vq.push_back({i == n-1, s}); for (j = 0; j < 16; j = j + 1) if (m[j]) bit1(s[j]); for (j = a; j < w; j = j + 1) bit1(1'b1); end
             while (nb % 8 != 0) bit1(1'b1); crc_from(0); go(5'b10000); ck("FS header", {isd, eg, len, mask}, {1'b1, 1'b0, 10'd0 | n[9:0], m}); ck("samples complete", vq.size(), 0); end
        3: begin b(8'h94); b2(16'h8000 | n); b2(16'hFFFF); for (i = 0; i < n; i = i + 1) begin g = $urandom; b3(g); gq.push_back({i == n-1, g}); end
             crc_from(0); go(5'b10000); ck("EG header", {isd, eg, len}, {2'b11, 10'd0 | n[9:0]}); ck("edges complete", gq.size(), 0); end
      endcase
    end
    // FS packet with more payload than its length announces: error, no hang
    rh(7'h05); b(8'h95); b2(4); b2(16'h00FF); for (i = 0; i < 30; i = i + 1) b(8'h00); crc_from(0); for (i = 0; i < 4; i = i + 1) vq.push_back({i == 3, 16'h0}); go(5'b00100);
    ck("extra beats", extra, 0); finish_tb(snk.errors + snk.left(0));
  end
endmodule
