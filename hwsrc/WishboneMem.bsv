package WishboneMem;

import MemIf::*;

interface WbBurstSlavePins#(numeric type aw, numeric type dw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action req((* port = "cyc_i" *) Bool               cyc,
                    (* port = "stb_i" *) Bool               stb,
                    (* port = "we_i" *)  Bool               we,
                    (* port = "adr_i" *) Bit#(aw)           adr,
                    (* port = "dat_i" *) Bit#(dw)           dat,
                    (* port = "sel_i" *) Bit#(TDiv#(dw, 8)) sel,
                    (* port = "cti_i" *) Bit#(3)            cti,
                    (* port = "bte_i" *) Bit#(2)            bte);
  (* always_ready, result = "ack_o" *)   method Bool     ack;
  (* always_ready, result = "err_o" *)   method Bool     err;
  (* always_ready, result = "stall_o" *) method Bool     stall;
  (* always_ready, result = "dat_o" *)   method Bit#(dw) rdata;
endinterface

module mkWbMemBindT#(MemTarget#(aw, dw, iw) t)(WbBurstSlavePins#(aw, dw));
  Wire#(Maybe#(MemReq#(aw, dw, iw))) inW  <- mkDWire(tagged Invalid);
  Reg#(Maybe#(MemReq#(aw, dw, iw)))  pend <- mkReg(tagged Invalid);
  Reg#(Bool)                         sent <- mkReg(False);
  Reg#(Bool)                         ackR <- mkReg(False);
  Reg#(Bool)                         errR <- mkReg(False);
  Reg#(Bit#(dw))                     datR <- mkReg(0);

  rule send;
    t.req(isValid(pend) && !sent, fromMaybe(unpack(0), pend));
  endrule

  rule step;
    Maybe#(MemReq#(aw, dw, iw)) np = pend;
    Bool nSent = sent;
    Bool na = False;
    Bool ne = False;
    Bit#(dw) nd = datR;

    if (isValid(pend)) begin
      if (!sent && t.ready) nSent = True;
      if (t.rspValid) begin
        let x = t.rsp;
        na = !x.err;
        ne = x.err;
        nd = x.err ? 0 : x.rdata;
        np = tagged Invalid;
        nSent = False;
      end
    end else if (inW matches tagged Valid .r) begin
      np = tagged Valid r;
      nSent = False;
    end

    pend <= np;
    sent <= nSent;
    ackR <= na;
    errR <= ne;
    datR <= nd;
  endrule

  Bit#(3) sz = fromInteger(valueOf(TLog#(TDiv#(dw, 8))));

  method Action req(Bool cyc, Bool stb, Bool we, Bit#(aw) adr, Bit#(dw) dat,
                    Bit#(TDiv#(dw, 8)) sel, Bit#(3) cti, Bit#(2) bte);
    if (cyc && stb) begin
      Bool isLast = (cti == 3'b000) || (cti == 3'b111);
      Bit#(2) burst = (cti == 3'b010) ? 2'b01 : 2'b00;
      inW <= tagged Valid MemReq {
        addr: adr, write: we, wdata: dat, wstrb: sel,
        len: 0, size: sz, burst: burst, id: 0, last: isLast,
        lock: False, amo: 0, prot: 0, cache: 0 };
    end else begin
      inW <= tagged Invalid;
    end
  endmethod

  method Bool     ack   = ackR;
  method Bool     err   = errR;
  method Bool     stall = isValid(pend);
  method Bit#(dw) rdata = datR;
endmodule

endpackage
