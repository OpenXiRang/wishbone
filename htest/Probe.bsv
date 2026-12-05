package Probe;

import WishboneCfg::*;
import RegIf::*;
import Wishbone::*;

(* synthesize *)
module mkWbBindProbe(WbSlavePins#(AW, DW));
  let stub = interface RegIf;
    method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
      return RegRsp { rdata: zeroExtend(r.addr), err: False };
    endmethod
  endinterface;
  let sl <- mkWbBind(stub);
  return sl;
endmodule

endpackage
