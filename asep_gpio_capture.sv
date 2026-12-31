// asep_gpio_capture (7.8.3) : samples up to 16 pins and codes one TDD cycle ("signal
// section") per data packet, in full sampling (FS) or edge position (EG) format.
// Two banks: one is filled while the other is sent.
//   FS: sample 0 is taken at tdd_start; active pins are compacted in ascending ID order.
//   EG: 3-byte groups {initial level, pin ID, section[5:0], position[12:0]}, ordered by
//       position, then pin ID. A transition at position p means sample p differs from
//       sample p-1 (for p=0: from the last sample of the previous section).
// The period must be long enough to write out all edges of a sample (<= 16 clocks);
// a 32-entry event queue absorbs bursts. Lost data raises 'ovf'.
module asep_gpio_capture (
  input  wire        clk, rst_n,
  input  wire        en,
  input  wire        eg_mode,                  // change mode/mask/period only while en=0
  input  wire [15:0] pin_mask,
  input  wire [12:0] period,                   // sampling period in ticks (0 acts as 1)
  input  wire        tick,                     // PTB tick
  input  wire        tdd_start,                // coincides with a tick
  input  wire [15:0] pins,                     // already synchronised to clk
  output wire        d_valid,                  // one coded section is ready
  output wire [9:0]  d_len,                    // samples or edge groups
  output wire        d_eg,
  output wire [15:0] d_mask,
  input  wire        d_take,                   // header accepted, start payload
  output wire        p_valid,
  input  wire        p_ready,
  output wire [31:0] p_data,
  output wire [2:0]  p_cnt,
  output wire        p_last,
  output reg         ovf
);
  // ---- sampling
  reg  [12:0] div, idx;
  reg         armed;
  wire        smp   = en && tick && (pin_mask != 16'h0) && (tdd_start || (armed && div >= (period == 0 ? 13'd0 : period - 13'd1)));
  wire [12:0] idx_c = tdd_start ? 13'd0 : idx;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin div <= '0; idx <= '0; armed <= 1'b0; end
    else if (!en) begin div <= '0; idx <= '0; armed <= 1'b0; end
    else if (tick) begin
      if (tdd_start) armed <= 1'b1;
      div <= smp ? 13'd0 : div + 13'd1;
      if (smp) idx <= idx_c + 13'd1;
    end

  wire        efull, ev;
  wire [29:0] eq;
  reg         epop;
  asep_fifo #(.DW(30), .AW(5)) u_ev (.clk(clk), .rst_n(rst_n), .wr(smp), .wdata({tdd_start, idx_c, pins & pin_mask}),
    .full(efull), .commit(1'b1), .rollback(1'b0), .rvalid(ev), .rdata(eq), .rd(epop));

  // ---- coding
  typedef enum logic [1:0] {GET, CLOSE, CODE, EDGES} st_t;
  st_t st;
  reg         running, seen, skip;
  reg  [5:0]  sect;
  reg  [15:0] prev, init, pend, cur;
  reg  [12:0] pos;
  reg  [9:0]  n;
  reg  [7:0]  acc;  reg [2:0] nacc;            // FS: partial byte for 1..4 pins
  wire [4:0]  npins = asep_pkg::popcnt16(pin_mask);
  wire        e_first = eq[29];

  reg  [15:0] cmp; integer j;                  // active pins, lowest ID at the MSB
  always_comb begin
    cmp = 16'h0; j = 15;
    for (int i = 0; i < 16; i = i + 1)
      if (pin_mask[i]) begin cmp[j[3:0]] = cur[i]; j = j - 1; end
  end
  wire [2:0]  w   = (npins > 5'd2) ? 3'd4 : npins[2:0];               // sub-byte symbol width
  wire [7:0]  acn = acc | ((cmp[15:8] & ~(8'hFF >> w)) >> nacc);
  wire        acf = ({1'b0, nacc} + {1'b0, w}) == 4'd8;
  reg  [3:0]  pin;                             // lowest pending edge
  always_comb begin pin = 4'd0; for (int i = 15; i >= 0; i = i - 1) if (pend[i]) pin = i[3:0]; end

  reg         k_valid, k_last; reg [31:0] k_data; reg [2:0] k_cnt; wire k_ready;
  wire        nfull = (n == 10'd1023);
  always_comb begin
    k_valid = 1'b0; k_last = 1'b0; k_data = 32'h0; k_cnt = 3'd0; epop = 1'b0;
    case (st)
      GET:   epop = ev && !(e_first && running);
      CLOSE: if (!skip) begin k_valid = 1'b1; k_last = 1'b1; k_data = {acc, 24'h0}; k_cnt = {2'b00, nacc != 3'd0}; end
      CODE:  if (!nfull && !skip) begin
               if (npins > 5'd8)      begin k_valid = 1'b1; k_data = {cmp, 16'h0}; k_cnt = 3'd2; end
               else if (npins > 5'd4) begin k_valid = 1'b1; k_data = {cmp[15:8], 24'h0}; k_cnt = 3'd1; end
               else if (acf)          begin k_valid = 1'b1; k_data = {acn, 24'h0}; k_cnt = 3'd1; end
             end
      default: if (!nfull && !skip && pend != 16'h0) begin
               k_valid = 1'b1; k_cnt = 3'd3; k_data = {init[pin], pin, sect, pos, 8'h0};
             end
    endcase
  end
  wire kgo = !k_valid || k_ready;

  // ---- banks
  reg         wb, rb;                          // write / read bank
  reg  [1:0]  full_b;
  reg  [9:0]  wa;
  reg  [26:0] len_b [0:1];                     // {format, pin mask, length}
  reg  [31:0] ram [0:2047];
  wire        q_valid, q_last, u_e; wire [31:0] q_data; wire [2:0] q_cnt;
  asep_byte_packer u_pk (.clk(clk), .rst_n(rst_n), .s_valid(k_valid), .s_ready(k_ready), .s_data(k_data), .s_cnt(k_cnt),
    .s_last(k_last), .s_err(1'b0), .m_valid(q_valid), .m_ready(1'b1), .m_data(q_data), .m_cnt(q_cnt), .m_last(q_last), .m_err(u_e));
  reg  [9:0]  n_q;                             // length of the section being closed
  wire        release_b;

  always_ff @(posedge clk) if (q_valid && q_cnt != 3'd0) ram[{wb, wa}] <= q_data;

  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin
      st <= GET; running <= 1'b0; seen <= 1'b0; skip <= 1'b0; sect <= '1; prev <= '0; init <= '0; pend <= '0;
      cur <= '0; pos <= '0; n <= '0; acc <= '0; nacc <= '0; wb <= 1'b0; rb <= 1'b0; full_b <= '0; wa <= '0;
      n_q <= '0; ovf <= 1'b0; len_b[0] <= '0; len_b[1] <= '0;
    end else begin
      ovf <= smp && efull;
      if (q_valid) wa <= q_last ? '0 : wa + 10'd1;
      if (q_valid && q_last && n_q != 10'd0) begin
        len_b[wb] <= {eg_mode, pin_mask, n_q}; full_b[wb] <= 1'b1; wb <= !wb;   // empty EG sections are not sent
      end
      if (release_b) begin full_b[rb] <= 1'b0; rb <= !rb; end

      case (st)
        GET: if (ev) begin
          if (e_first && running) st <= CLOSE;
          else if (e_first || running) begin
            cur <= eq[15:0]; pos <= eq[28:16];
            if (e_first) begin
              running <= 1'b1; sect <= sect + 6'd1; n <= '0; acc <= '0; nacc <= '0;
              init <= seen ? prev : eq[15:0];
              skip <= full_b[wb]; if (full_b[wb]) ovf <= 1'b1;
            end
            pend <= seen ? (eq[15:0] ^ prev) : 16'h0;
            prev <= eq[15:0]; seen <= 1'b1;
            st <= eg_mode ? EDGES : CODE;
          end
        end else if (!en) begin              // disabled: discard the unfinished section
          seen <= 1'b0;
          if (running) begin n <= '0; nacc <= '0; st <= CLOSE; end
        end
        CLOSE: if (kgo) begin n_q <= n; running <= 1'b0; st <= skip ? GET : EDGES; pend <= '0; end
        CODE: if (kgo) begin
          if (nfull) ovf <= 1'b1;
          else if (!skip) begin
            n <= n + 10'd1;
            if (npins <= 5'd4) begin acc <= acf ? 8'h0 : acn; nacc <= acf ? 3'd0 : nacc + w; end
          end
          st <= GET;
        end
        default: if (pend == 16'h0) st <= GET;             // EDGES (also one settle cycle after CLOSE)
          else if (kgo) begin
            pend[pin] <= 1'b0;
            if (nfull) ovf <= 1'b1; else if (!skip) n <= n + 10'd1;
          end
      endcase
    end

  // ---- read side
  reg         busy; reg [9:0] ra; reg [20:0] left;
  wire [20:0] plen; wire u_k, u_h, u_n, u_t; wire [4:0] u_l;
  assign {u_k, u_h, u_n, u_t, u_l, plen} = asep_pkg::layout(asep_pkg::ST_GPIO,
         {8'h81, d_eg, 5'd0, d_len, d_mask, 88'h0});
  assign d_valid = full_b[rb] && !busy;
  assign {d_eg, d_mask, d_len} = len_b[rb];
  assign p_valid = busy;
  assign p_data  = ram[{rb, ra}];
  assign p_last  = (left <= 21'd4);
  assign p_cnt   = p_last ? left[2:0] : 3'd4;
  assign release_b = busy && p_ready && p_last;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) begin busy <= 1'b0; ra <= '0; left <= '0; end
    else if (d_take && d_valid) begin busy <= 1'b1; ra <= '0; left <= plen; end
    else if (busy && p_ready) begin ra <= ra + 10'd1; left <= left - 21'd4; if (p_last) busy <= 1'b0; end
endmodule
