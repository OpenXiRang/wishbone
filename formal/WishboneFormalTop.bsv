package WishboneFormalTop;

import RegIf::*;
import Wishbone::*;

interface WishboneFormalIfc;
  (* always_ready, always_enabled *)
  method Action wbReq(Bool cyc, Bool stb, Bool we, Bit#(8) adr, Bit#(32) dat, Bit#(4) sel);
  (* always_ready *) method Bool     wbAck;
  (* always_ready *) method Bool     wbErr;
  (* always_ready *) method Bool     wbStall;
  (* always_ready *) method Bit#(32) wbRdata;
endinterface

(* synthesize *)
module mkWishboneFormalTop(WishboneFormalIfc);
  Reg#(Bit#(32)) word <- mkReg(32'h0);

  RegIf#(8, 32) rf = interface RegIf;
      method ActionValue#(RegRsp#(32)) access(RegReq#(8, 32) r);
        if (r.addr != 0)
          return regErr;
        else begin
          if (r.write)
            word <= applyStrb(word, r.wdata, r.wstrb);
          return regOk(word);
        end
      endmethod
    endinterface;

  WbSlavePins#(8, 32) sl <- mkWbBind(rf);

  method Action wbReq(Bool cyc, Bool stb, Bool we, Bit#(8) adr, Bit#(32) dat, Bit#(4) sel) =
    sl.req(cyc, stb, we, adr, dat, sel);
  method Bool     wbAck   = sl.ack;
  method Bool     wbErr   = sl.err;
  method Bool     wbStall = sl.stall;
  method Bit#(32) wbRdata = sl.rdata;
endmodule

endpackage
