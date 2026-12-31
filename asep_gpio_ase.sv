// asep_gpio_ase (7.8) : GPIO encapsulator - configuration and data packets, one packet ID
// sequence (1..127). Configuration commands win over captured data. For mode 1 write /
// ack / read response, c_npins pairs {pin ID byte, configuration byte} arrive on x_*.
// c_follow / c_ts_mode / c_ts are also applied to data packets.
module asep_gpio_ase (
  input  wire        clk, rst_n,
  input  wire        c_valid,
  output wire        c_ready,
  input  wire        c_follow,
  input  wire [1:0]  c_ts_mode,
  input  wire [31:0] c_ts,
  input  wire        c_mode2,                  // 0: mode 1 (pins), 1: mode 2 (sampling)
  input  wire [1:0]  c_cfg_cmd,                // 0 write, 1 read, 2 ack/nack, 3 read response
  input  wire        c_cfg_ok,
  input  wire [3:0]  c_npins,
  input  wire [12:0] c_period,
  input  wire        c_smode,
  input  wire        x_valid,
  output wire        x_ready,
  input  wire [31:0] x_data,
  input  wire [2:0]  x_cnt,
  input  wire        x_last,
  // coded data section, from asep_gpio_capture
  input  wire        d_valid,
  input  wire [9:0]  d_len,
  input  wire        d_eg,
  input  wire [15:0] d_mask,
  output wire        d_take,
  input  wire        p_valid,
  output wire        p_ready,
  input  wire [31:0] p_data,
  input  wire [2:0]  p_cnt,
  input  wire        p_last,
  output wire        m_valid,
  input  wire        m_ready,
  output wire [31:0] m_data,
  output wire [2:0]  m_cnt,
  output wire        m_last,
  output wire        len_err
);
  wire [6:0] id; wire rdy, kr;
  reg        sel;                              // payload source: 1 = configuration
  assign c_ready = rdy;
  assign d_take  = rdy && !c_valid && d_valid;
  asep_pkt_id #(.MAX(7'd127)) u_id (.clk(clk), .rst_n(rst_n), .clear(1'b0),
                                    .next(rdy && (c_valid || d_valid)), .id(id));
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) sel <= 1'b0; else if (rdy) sel <= c_valid;

  wire       ack = (c_cfg_cmd == 2'd2) && c_cfg_ok;
  reg [127:0] th;
  always_comb
    if (!c_valid)               th = {1'b1, id, d_eg, 5'd0, d_len, d_mask, 88'h0};
    else if (c_cfg_cmd == 2'd1) th = {1'b0, id, c_mode2, 2'd1, 5'd0, 112'h0};
    else if (!c_mode2)          th = {1'b0, id, 1'b0, c_cfg_cmd, ack, c_npins, 112'h0};
    else                        th = {1'b0, id, 1'b1, c_cfg_cmd, c_period, c_smode, ack, 6'd0, 96'h0};
  assign x_ready = sel && kr;
  assign p_ready = !sel && kr;
  wire known, hcrc, nocrc, tail2; wire [4:0] tlen; wire [20:0] plen;
  assign {known, hcrc, nocrc, tail2, tlen, plen} = asep_pkg::layout(asep_pkg::ST_GPIO, th);
  asep_pkt_tx u_tx (.clk(clk), .rst_n(rst_n), .d_valid(c_valid || d_valid), .d_ready(rdy),
    .d_stype(asep_pkg::ST_GPIO), .d_follow(c_follow), .d_ts_mode(c_ts_mode), .d_ts(c_ts),
    .d_thdr(th), .d_tlen(tlen), .d_hcrc(hcrc), .d_nocrc(nocrc), .d_has_pay(plen != 21'd0),
    .d_plen(plen), .d_plen_chk(known), .d_tail_en(tail2), .d_tail(16'h0),
    .p_valid(sel ? x_valid : p_valid), .p_ready(kr), .p_data(sel ? x_data : p_data), .p_cnt(sel ? x_cnt : p_cnt), .p_last(sel ? x_last : p_last),
    .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data), .m_cnt(m_cnt), .m_last(m_last), .len_err(len_err));
endmodule

