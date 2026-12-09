package LiteCsr;

import RegIf::*;
import Bus::*;
import LiteCsrCodec::*;

// LiteX CSR bus: single-cycle word-addressed control/status register interface.

interface LiteCsrSlavePins#(numeric type aw, numeric type dw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action req((* port = "adr" *)   Bit#(aw) adr,
                    (* port = "we" *)    Bool     we,
                    (* port = "re" *)    Bool     re,
                    (* port = "dat_w" *) Bit#(dw) dat_w);
  (* always_ready, result = "dat_r" *) method Bit#(dw) dat_r;
endinterface

module mkLiteCsrBind#(RegIf#(aw, dw) rf)(LiteCsrSlavePins#(aw, dw));
  Wire#(Bit#(dw)) rdataW <- mkDWire(0);

  method Action req(Bit#(aw) adr, Bool we, Bool re, Bit#(dw) dat_w);
    if (we || re) begin
      let x <- rf.access(RegReq { addr: adr, write: we, wdata: dat_w, wstrb: we ? '1 : 0 });
      rdataW <= x.err ? 0 : x.rdata;
    end
  endmethod
  method Bit#(dw) dat_r = rdataW;
endmodule

module mkLiteCsrBindT#(RegTarget#(aw, dw) t)(LiteCsrSlavePins#(aw, dw));
  method Action req(Bit#(aw) adr, Bool we, Bool re, Bit#(dw) dat_w);
    t.req(we || re, RegReq { addr: adr, write: we, wdata: dat_w, wstrb: we ? '1 : 0 });
  endmethod
  method Bit#(dw) dat_r = t.rspValid ? t.rsp.rdata : 0;
endmodule

module mkLiteCsrAdopt#(LiteCsrSlavePins#(aw, dw) sl)(RegTarget#(aw, dw));
  Reg#(Bit#(2))          st    <- mkReg(0); // 0=IDLE, 1=REQ, 2=RSP
  Reg#(RegReq#(aw, dw))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(dw))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(aw, dw)) takeR <- mkDWire(unpack(0));

  rule send;
    Bool go = st == 1;
    sl.req(held.addr, go && held.write, go && !held.write, held.write ? held.wdata : 0);
  endrule

  rule take;
    Bit#(2) nst = st;
    Bool    nan = False;
    RegRsp#(dw)     nax = ansX;
    RegReq#(aw, dw) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (st == 1) begin
      nst = 0;
      nan = True;
      nax = csrRspPack(False, sl.dat_r);
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(aw, dw) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(dw) rsp      = ansX;
endmodule

interface LiteCsrMasterPins#(numeric type aw, numeric type dw);
  (* always_ready, result = "adr" *)   method Bit#(aw) adr;
  (* always_ready, result = "we" *)    method Bool     we;
  (* always_ready, result = "re" *)    method Bool     re;
  (* always_ready, result = "dat_w" *) method Bit#(dw) dat_w;
  (* always_ready, always_enabled, prefix = "" *)
  method Action rsp((* port = "dat_r" *) Bit#(dw) dat_r);
endinterface

interface LiteCsrWire#(numeric type aw, numeric type dw);
  interface LiteCsrSlavePins#(aw, dw)  slave;
  interface LiteCsrMasterPins#(aw, dw) master;
endinterface

module mkLiteCsrWire(LiteCsrWire#(aw, dw));
  Wire#(Tuple4#(Bit#(aw), Bool, Bool, Bit#(dw))) reqW <- mkDWire(tuple4(0, False, False, 0));
  Wire#(Bit#(dw)) rspW <- mkDWire(0);

  interface LiteCsrSlavePins slave;
    method Action req(Bit#(aw) adr, Bool we, Bool re, Bit#(dw) dw_);
      reqW <= tuple4(adr, we, re, dw_);
    endmethod
    method Bit#(dw) dat_r = rspW;
  endinterface

  interface LiteCsrMasterPins master;
    method Bit#(aw) adr   = tpl_1(reqW);
    method Bool     we    = tpl_2(reqW);
    method Bool     re    = tpl_3(reqW);
    method Bit#(dw) dat_w = tpl_4(reqW);
    method Action rsp(Bit#(dw) dr); rspW <= dr; endmethod
  endinterface
endmodule

interface LiteCsrManager#(numeric type aw, numeric type dw);
  interface LiteCsrSlavePins#(aw, dw) pins;
  interface RegManager#(aw, dw)       mgr;
endinterface

module mkLiteCsrManager(LiteCsrManager#(aw, dw));
  Reg#(Bool)                     busy <- mkReg(False);
  Reg#(RegReq#(aw, dw))          held <- mkReg(unpack(0));
  Reg#(Bit#(dw))                 rdR  <- mkReg(0);
  Wire#(Bool)                    rspV <- mkDWire(False);
  Wire#(RegRsp#(dw))             rspX <- mkDWire(unpack(0));
  Wire#(Maybe#(RegReq#(aw, dw))) inW  <- mkDWire(tagged Invalid);

  rule step;
    if (busy) begin
      if (rspV) begin
        busy <= False;
        rdR  <= rspX.rdata;
      end
    end else if (inW matches tagged Valid .q) begin
      busy <= True;
      held <= q;
    end
  endrule

  interface LiteCsrSlavePins pins;
    method Action req(Bit#(aw) adr, Bool we, Bool re, Bit#(dw) dw_);
      if (!busy && (we || re))
        inW <= tagged Valid RegReq { addr: adr, write: we, wdata: dw_, wstrb: we ? '1 : 0 };
    endmethod
    method Bit#(dw) dat_r = rdR;
  endinterface

  interface RegManager mgr;
    method Bool            valid = busy;
    method RegReq#(aw, dw) req   = held;
    method Action ready(Bool r); noAction; endmethod
    method Action resp(Bool v, RegRsp#(dw) x);
      rspV <= v; rspX <= x;
    endmethod
  endinterface
endmodule

instance Bus#(LiteCsrSlavePins#(aw, dw), aw, dw);
  function Module#(LiteCsrSlavePins#(aw, dw)) bindT(RegTarget#(aw, dw) t) = mkLiteCsrBindT(t);
  function Module#(RegTarget#(aw, dw)) adopt(LiteCsrSlavePins#(aw, dw) p) = mkLiteCsrAdopt(p);
endinstance

// Flat 32-bit BVI adapter for LiteX CSR target.
interface LiteCsrTgtPins;
  (* always_ready, always_enabled *) method Action adr(Bit#(32) v);
  (* always_ready, always_enabled *) method Action we(Bit#(1) v);
  (* always_ready, always_enabled *) method Action re(Bit#(1) v);
  (* always_ready, always_enabled *) method Action dat_w(Bit#(32) v);
  (* always_ready *) method Bit#(32) dat_r;
endinterface

module mkLiteCsrTgtAdopt#(LiteCsrTgtPins p)(RegTarget#(32, 32));
  Reg#(Bit#(1))          st    <- mkReg(0);
  Reg#(RegReq#(32, 32))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(32))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(32, 32)) takeR <- mkDWire(unpack(0));

  rule send;
    Bool go = st == 1;
    p.adr(held.addr);
    p.we(pack(go && held.write));
    p.re(pack(go && !held.write));
    p.dat_w(held.write ? held.wdata : 0);
  endrule

  rule take;
    Bit#(1) nst = st;
    Bool    nan = False;
    RegRsp#(32)     nax = ansX;
    RegReq#(32, 32) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else begin
      nst = 0;
      nan = True;
      nax = csrRspPack(False, p.dat_r);
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(32, 32) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(32) rsp      = ansX;
endmodule

endpackage
