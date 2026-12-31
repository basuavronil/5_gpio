// asep_gpio_asd (7.8) : GPIO decapsulator.
//   configuration mode 1 pin pairs : raw bytes on p_*
//   FS data : one 16-bit pin vector per sample on s_pins_* (inactive pins read 0)
//   EG data : one edge group per beat on g_*
module asep_gpio_asd (
  input  wire        clk, rst_n,
  input  wire        s_valid,
  output wire        s_ready,
  input  wire [31:0] s_data,
  input  wire [2:0]  s_cnt,
  input  wire        s_last, s_err,
  // packet status: h_valid = fields valid, done = packet closed, ok = all checks passed
  output wire        h_valid, done, ok, e_crc, e_len, e_type, e_abort,
  output wire        follow,
  output wire [1:0]  ts_mode,
  output wire [31:0] ts,
  output wire        is_data,
  output wire [6:0]  pkt_id,
  output wire        mode2,
  output wire [1:0]  cfg_cmd,
  output wire        cfg_ok,
  output wire [3:0]  npins,
  output wire [12:0] period,
  output wire        smode,
  output wire        eg,
  output wire [9:0]  length,                   // samples or edge groups
  output wire [15:0] mask,
  output wire        p_valid,                  // configuration mode 1 payload
  input  wire        p_ready,
  output wire [31:0] p_data,
  output wire [2:0]  p_cnt,
  output wire        p_last,
  output wire        v_valid,                  // FS samples
  input  wire        v_ready,
  output reg  [15:0] v_pins,
  output wire        v_last,
  output wire        g_valid,                  // EG groups
  input  wire        g_ready,
  output wire        g_init,
  output wire [3:0]  g_pin,
  output wire [5:0]  g_section,
  output wire [12:0] g_pos,
  output wire        g_last
);
  wire [127:0] th; wire [20:0] u_pl; wire u_kn; wire [15:0] u_tl;
  wire kv, kr, kl; wire [31:0] kd; wire [2:0] kc;
  asep_pkt_rx #(.STYPE(asep_pkg::ST_GPIO)) u_rx (.clk(clk), .rst_n(rst_n), .s_valid(s_valid), .s_ready(s_ready),
    .s_data(s_data), .s_cnt(s_cnt), .s_last(s_last), .s_err(s_err), .hold(v_valid || g_valid),
    .h_valid(h_valid), .follow(follow), .ts_mode(ts_mode), .ts(ts), .thdr(th), .plen(u_pl), .plen_known(u_kn),
    .p_valid(kv), .p_ready(kr), .p_data(kd), .p_cnt(kc), .p_last(kl),
    .tail(u_tl), .done(done), .ok(ok), .e_crc(e_crc), .e_len(e_len), .e_type(e_type), .e_abort(e_abort));
  assign is_data = th[127];
  assign pkt_id  = th[126:120];
  assign mode2   = th[119];
  assign cfg_cmd = th[118:117];
  assign cfg_ok  = mode2 ? th[102] : th[116];
  assign npins   = th[115:112];
  assign period  = th[116:104];
  assign smode   = th[103];
  assign eg      = th[119];
  assign length  = th[113:104];
  assign mask    = th[103:88];
  wire [4:0] np  = asep_pkg::popcnt16(mask);

  wire is_fs = is_data && !eg, is_eg = is_data && eg;
  wire vr, gr, u_c;
  assign kr      = is_fs ? vr : is_eg ? gr : p_ready;
  assign p_valid = kv && !is_data;
  assign p_data  = kd; assign p_cnt = kc; assign p_last = kl;

  asep_sym_unpack #(.SYMW(24), .NS(1), .TW(10)) u_eg (.clk(clk), .rst_n(rst_n), .start(h_valid),
    .total(is_eg ? length : 10'd0), .drop(done), .s_valid(kv && is_eg), .s_ready(gr), .s_data(kd), .s_cnt(kc),
    .m_valid(g_valid), .m_ready(g_ready), .m_sym({g_init, g_pin, g_section, g_pos}), .m_cnt(u_c), .m_last(g_last));

  // FS: 32-bit shift register, symbol width 16 / 8 / 4 / 2 / 1 bits
  reg  [31:0] sr; reg [5:0] nb; reg [9:0] left;
  wire [4:0]  w = (np > 5'd8) ? 5'd16 : (np > 5'd4) ? 5'd8 : (np > 5'd2) ? 5'd4 : np;
  assign v_valid = (left != '0) && (nb != '0) && (np != '0);
  assign v_last  = (left == 10'd1);
  wire   vo  = v_valid && v_ready;
  assign vr  = !h_valid && ((left == '0) || (nb == '0) || (vo && nb == {1'b0, w}));
  integer i, j;
  always_comb begin
    v_pins = 16'h0; j = 31;
    for (i = 0; i < 16; i = i + 1)
      if (mask[i]) begin v_pins[i] = sr[j[4:0]]; j = j - 1; end
  end
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin sr <= '0; nb <= '0; left <= '0; end
    else if (h_valid) begin nb <= '0; left <= (is_fs && np != '0) ? length : 10'd0; end
    else if (done)    begin nb <= '0; left <= '0; end
    else begin
      if (vo) begin sr <= sr << w; nb <= nb - {1'b0, w}; left <= left - 10'd1; end
      if (kv && is_fs && vr) begin sr <= kd; nb <= {kc, 3'b000}; end
    end
endmodule
