package WishboneMemTb;

import WishboneCfg::*;
import StmtFSM::*;
import Vector::*;
import MemIf::*;
import WishboneMem::*;

(* synthesize *)
module mkWishboneMemTb(Empty);
  Vector#(16, Reg#(Bit#(DW))) mem <- replicateM(mkReg(0));
  Reg#(Bool)         rspV <- mkReg(False);
  Reg#(MemRsp#(DW, 1)) rspR <- mkReg(unpack(0));
  Wire#(Bool)          inV <- mkDWire(False);
  Wire#(MemReq#(AW, DW, 1)) inR <- mkDWire(unpack(0));

  rule mem_step;
    if (inV) begin
      Bit#(AW) idx = inR.addr >> valueOf(TLog#(TDiv#(DW, 8)));
      Bool oob = idx >= 16;
      Bit#(4) idx4 = truncate(idx);
      if (inR.write && !oob) mem[idx4] <= inR.wdata;
      rspV <= True;
      rspR <= MemRsp { rdata: oob ? 0 : mem[idx4], err: oob, last: inR.last, id: 0, excl: False };
    end else begin
      rspV <= False;
    end
  endrule

  MemTarget#(AW, DW, 1) memT = interface MemTarget;
    method Action req(Bool valid, MemReq#(AW, DW, 1) r);
      inV <= valid;
      inR <= r;
    endmethod
    method Bool ready = True;
    method Bool rspValid = rspV;
    method MemRsp#(DW, 1) rsp = rspR;
  endinterface;

  WbBurstSlavePins#(AW, DW) wb <- mkWbMemBindT(memT);

  Reg#(Bool)               cyc <- mkReg(False);
  Reg#(Bool)               stb <- mkReg(False);
  Reg#(Bool)               we  <- mkReg(False);
  Reg#(Bit#(AW))           adr <- mkReg(0);
  Reg#(Bit#(DW))           dat <- mkReg(0);
  Reg#(Bit#(3))            cti <- mkReg(0);
  Reg#(Bool)               bad <- mkReg(False);
  Reg#(Bit#(4))            i   <- mkReg(0);
  Reg#(Bit#(DW))           got <- mkReg(0);
  Reg#(Bool)               gotErr <- mkReg(False);

  rule drive_wb;
    wb.req(cyc, stb, we, adr, dat, '1, cti, 2'b00);
  endrule

  rule cap_wb (wb.ack || wb.err);
    got <= wb.rdata;
    gotErr <= wb.err;
  endrule

  Bit#(AW) stepBytes = 1 << valueOf(TLog#(TDiv#(DW, 8)));

  function Stmt wbXfer(Bit#(AW) a, Bool w, Bit#(DW) d, Bit#(3) c);
    return (seq
      action
        cyc <= True; stb <= True; we <= w; adr <= a; dat <= d; cti <= c;
      endaction
      await(!wb.stall);
      action stb <= False; endaction
      await(wb.ack || wb.err);
      action cyc <= False; endaction
    endseq);
  endfunction

  Stmt test = seq
    // 1. Classic single write & read
    wbXfer(0, True, 'hCAFE_0001, 3'b000);
    if (gotErr) action $display("FAIL classic write err"); bad <= True; endaction
    wbXfer(0, False, 0, 3'b000);
    if (got != 'hCAFE_0001 || gotErr) action $display("FAIL classic read got=%08h", got); bad <= True; endaction

    // 2. 4-beat incrementing burst write & read
    for (i <= 0; i < 4; i <= i + 1)
      wbXfer((zeroExtend(i) + 4) * stepBytes, True, zeroExtend(i) + 'hB0, (i == 3) ? 3'b111 : 3'b010);
    for (i <= 0; i < 4; i <= i + 1) seq
      wbXfer((zeroExtend(i) + 4) * stepBytes, False, 0, (i == 3) ? 3'b111 : 3'b010);
      action
        Bit#(DW) exp = zeroExtend(i) + 'hB0;
        if (got != exp || gotErr) begin
          $display("FAIL burst read %0d got=%08h want=%08h", i, got, exp);
          bad <= True;
        end
      endaction
    endseq

    // 3. OOB error
    wbXfer(16 * stepBytes, False, 0, 3'b000);
    if (!gotErr) action $display("FAIL OOB did not assert err_o"); bad <= True; endaction

    action
      if (bad) $display("FAILED");
      else $display("PASS wishbone_mem: classic, 4-beat CTI incrementing burst, and err_o passed");
      $finish(bad ? 1 : 0);
    endaction
  endseq;

  FSM fsm <- mkFSM(test);
  Reg#(Bool) go <- mkReg(False);
  Reg#(UInt#(16)) tick <- mkReg(0);
  rule start (!go); go <= True; fsm.start; endrule
  rule wdt;
    tick <= tick + 1;
    if (tick > 5000) begin $display("TIMEOUT"); $finish(1); end
  endrule
endmodule

endpackage
