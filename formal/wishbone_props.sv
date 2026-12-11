module wishbone_props (
  input logic        clk,
  input logic        rst_n,
  input logic        wb_cyc,
  input logic        wb_stb,
  input logic        wb_we,
  input logic [7:0]  wb_adr,
  input logic [31:0] wb_dat,
  input logic [3:0]  wb_sel
);
  logic        wb_ack, wb_err, wb_stall;
  logic [31:0] wb_rdata;
  logic [2:0]  cyc;
  logic [31:0] shadow_word, exp_dat;
  logic        exp_ack, exp_err, exp_idle_prev;

  mkWishboneFormalTop dut (
    .CLK(clk),
    .RST_N(rst_n),
    .wbReq_cyc(wb_cyc),
    .wbReq_stb(wb_stb),
    .wbReq_we(wb_we),
    .wbReq_adr(wb_adr),
    .wbReq_dat(wb_dat),
    .wbReq_sel(wb_sel),
    .wbAck(wb_ack),
    .wbErr(wb_err),
    .wbStall(wb_stall),
    .wbRdata(wb_rdata)
  );

  function automatic logic [31:0] apply_strb(logic [31:0] o, logic [31:0] n, logic [3:0] s);
    apply_strb[7:0]   = s[0] ? n[7:0]   : o[7:0];
    apply_strb[15:8]  = s[1] ? n[15:8]  : o[15:8];
    apply_strb[23:16] = s[2] ? n[23:16] : o[23:16];
    apply_strb[31:24] = s[3] ? n[31:24] : o[31:24];
  endfunction

  initial cyc = 3'd0;
  always @(*) assume (rst_n == (cyc != 3'd0));

  always @(posedge clk) begin
    cyc <= (cyc == 3'd7) ? 3'd7 : (cyc + 3'd1);
    if (!rst_n) begin
      shadow_word   <= 32'd0;
      exp_dat       <= 32'd0;
      exp_ack       <= 1'b0;
      exp_err       <= 1'b0;
      exp_idle_prev <= 1'b0;
    end else begin
      exp_idle_prev <= !(wb_cyc && wb_stb);
      if (wb_cyc && wb_stb) begin
        if (wb_adr != 8'h00) begin
          exp_ack <= 1'b0;
          exp_err <= 1'b1;
          exp_dat <= 32'd0;
        end else begin
          exp_ack <= 1'b1;
          exp_err <= 1'b0;
          exp_dat <= shadow_word;
          if (wb_we) begin
            shadow_word <= apply_strb(shadow_word, wb_dat, wb_sel);
          end
        end
      end else begin
        exp_ack <= 1'b0;
        exp_err <= 1'b0;
      end
    end
  end

  always @(posedge clk) if (rst_n) begin
    p_ack_err_mutex:   assert (!(wb_ack && wb_err));
    p_idle_cyc_no_ack: assert (!(exp_idle_prev && (wb_ack || wb_err)));
    if (wb_err) p_err_zero_data: assert (wb_rdata == 32'd0);
    p_ack_match: assert (wb_ack == exp_ack);
    p_err_match: assert (wb_err == exp_err);
    if (exp_ack) p_read_data: assert (wb_rdata == exp_dat);
  end
endmodule
