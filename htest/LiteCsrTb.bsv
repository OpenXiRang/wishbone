package LiteCsrTb;

import WishboneCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Wishbone::*;
import LiteCsrCodec::*;
import LiteCsr::*;

module mkCsrBank(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    if (r.write && r.addr == 'h04)
      v <= csrSubWordMerge(v, r.wdata, r.wstrb);
    return csrRspPack(False, v);
  endmethod
endmodule

(* synthesize *)
module mkLiteCsrTb(Empty);
  RegIf#(AW, DW)           bank  <- mkCsrBank;
  RegIf#(AW, DW)           bank2 <- mkCsrBank;
  LiteCsrSlavePins#(AW, DW) sa  <- mkLiteCsrBind(bank);
  LiteCsrManager#(AW, DW)  lm   <- mkLiteCsrManager;

  // Signature check for Wishbone & LiteCsr BVI adapters
  WbMgrPins wbMgrStub = interface WbMgrPins;
    method Bit#(1)  cyc_o = 0; method Bit#(1) stb_o = 0; method Bit#(1) we_o = 0;
    method Bit#(32) adr_o = 0; method Bit#(32) dat_o = 0; method Bit#(4) sel_o = 0;
    method Action ack_i(Bit#(1) v); noAction; endmethod
    method Action err_i(Bit#(1) v); noAction; endmethod
    method Action stall_i(Bit#(1) v); noAction; endmethod
    method Action dat_i(Bit#(32) v); noAction; endmethod
  endinterface;
  RegManager#(32, 32) _wbm <- mkWbMgr(wbMgrStub);

  WbTgtPins wbTgtStub = interface WbTgtPins;
    method Action cyc_i(Bit#(1) v); noAction; endmethod
    method Action stb_i(Bit#(1) v); noAction; endmethod
    method Action we_i(Bit#(1) v); noAction; endmethod
    method Action adr_i(Bit#(32) v); noAction; endmethod
    method Action dat_i(Bit#(32) v); noAction; endmethod
    method Action sel_i(Bit#(4) v); noAction; endmethod
    method Bit#(1) ack_o = 0; method Bit#(1) err_o = 0; method Bit#(1) stall_o = 0;
    method Bit#(32) dat_o = 0;
  endinterface;
  RegTarget#(32, 32) _wbt <- mkWbTgtAdopt(wbTgtStub);

  LiteCsrTgtPins lcsrStub = interface LiteCsrTgtPins;
    method Action adr(Bit#(32) v); noAction; endmethod
    method Action we(Bit#(1) v); noAction; endmethod
    method Action re(Bit#(1) v); noAction; endmethod
    method Action dat_w(Bit#(32) v); noAction; endmethod
    method Bit#(32) dat_r = 0;
  endinterface;
  RegTarget#(32, 32) _lct <- mkLiteCsrTgtAdopt(lcsrStub);

  Reg#(Bool)     go   <- mkConfigReg(False);
  Reg#(Bool)     isWr <- mkConfigReg(False);
  Reg#(Bit#(AW)) adr  <- mkConfigReg(0);
  Reg#(Bit#(DW)) wd   <- mkConfigReg(0);
  Reg#(Bit#(DW)) rdV  <- mkConfigReg(0);
  Reg#(Bool)     done <- mkConfigReg(False);

  rule driveReq;
    sa.req(adr, go && isWr, go && !isWr, wd);
  endrule

  rule driveRsp (go);
    rdV  <= sa.dat_r;
    go   <= False;
    done <= True;
  endrule

  rule pipeLm;
    lm.mgr.ready(True);
    if (lm.mgr.valid) begin
      let x <- bank2.access(lm.mgr.req);
      lm.mgr.resp(True, x);
    end else begin
      lm.mgr.resp(False, unpack(0));
    end
  endrule

  Reg#(Bit#(16)) wdCyc <- mkConfigReg(0);
  rule watchdog;
    wdCyc <= wdCyc + 1;
    if (wdCyc > 500) begin $display("FAIL TIMEOUT LiteCsrTb"); $finish(1); end
  endrule

  mkAutoFSM(seq
    if (!csrAligned(8'h08) || csrAligned(8'h05) || !csrInWindow(8'h10, 8'h20)) action
      $display("FAIL LiteCsrCodec"); $finish(1);
    endaction
    action
      isWr <= True; adr <= 'h04; wd <= 'h44556677; done <= False; go <= True;
    endaction
    await(done);
    action
      isWr <= False; adr <= 'h04; wd <= 0; done <= False; go <= True;
    endaction
    await(done);
    if (rdV[31:0] != 32'h44556677) action
      $display("FAIL LiteCsr rd=%h", rdV); $finish(1);
    endaction
    $display("PASS LiteCsrTb");
  endseq);
endmodule

endpackage
