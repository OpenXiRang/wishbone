package WishboneTb;

import WishboneCfg::*;

import Vector::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Wishbone::*;

// 零等待假外设：0x04 读写（按选通合并）· 0x08 读回写过几次 · 0x0C 一律回错
module mkWbPeriph(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v  <- mkReg(0);
  Reg#(Bit#(16)) wc <- mkReg(0);

  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool     er = r.addr == 'h0C;
    Bit#(DW) rd = r.addr == 'h08 ? zeroExtend(wc) : v;
    if (r.write && !er) begin
      wc <= wc + 1;
      if (r.addr == 'h04) v <= applyStrb(v, r.wdata, r.wstrb);
    end
    return RegRsp { rdata: rd, err: er };
  endmethod
endmodule

// 会停顿的同一个外设，压 n 拍才答。端口 0 归规则，端口 1 归方法
module mkWbSlow#(Integer n)(RegTarget#(AW, DW));
  Reg#(Bit#(8))        cnt[2]  <- mkCReg(2, 0);
  Reg#(Bool)           busy[2] <- mkCReg(2, False);
  Reg#(Bool)           ansV[2] <- mkCReg(2, False);
  Reg#(RegReq#(AW, DW)) q[2]    <- mkCReg(2, unpack(0));
  Reg#(RegRsp#(DW))    ans[2]  <- mkCReg(2, unpack(0));
  Reg#(Bit#(DW))       v       <- mkReg(0);
  Reg#(Bit#(16))       wc      <- mkReg(0);

  rule tick;
    if (busy[0] && cnt[0] == 0) begin
      let r = q[0];
      Bool er = r.addr == 'h0C;
      busy[0] <= False;
      ansV[0] <= True;
      ans[0]  <= RegRsp { rdata: r.addr == 'h08 ? zeroExtend(wc) : v, err: er };
      if (r.write && !er) begin
        wc <= wc + 1;
        if (r.addr == 'h04) v <= applyStrb(v, r.wdata, r.wstrb);
      end
    end else begin
      if (busy[0]) cnt[0] <= cnt[0] - 1;
      ansV[0] <= False;
    end
  endrule

  method Action req(Bool valid, RegReq#(AW, DW) r);
    if (valid && !busy[1] && !ansV[1]) begin
      busy[1] <= True;
      cnt[1]  <= fromInteger(n);
      q[1]    <= r;
    end
  endmethod
  method Bool ready = !busy[1] && !ansV[1];
  method Bool rspValid = ansV[1];
  method RegRsp#(DW) rsp = ans[1];
endmodule

// 一个流水线模式的主机：STALL 为低就把下一笔摆上去，不等 ACK（3.1.3.2）。从设备输出都出自寄存器，
// 读 STALL/ACK 与驱动引脚写在同一条规则里。主机寄存器端口 0 归这条规则，端口 1 归命令序列。
(* synthesize *)
module mkWishboneTb(Empty);
  RegIf#(AW, DW)       dev  <- mkWbPeriph;
  RegTarget#(AW, DW)   sdev <- mkWbSlow(2);
  WbSlavePins#(AW, DW) sa   <- mkWbBind(dev);
  // 通过 mkWbAdopt -> mkWbBindT 往返，验证 Wishbone 从设备收编与绑定契约一致性
  WbSlavePins#(AW, DW) sb_raw <- mkWbBindT(sdev);
  RegTarget#(AW, DW)   sadopt <- mkWbAdopt(sb_raw);
  WbSlavePins#(AW, DW) sb     <- mkWbBindT(sadopt);

  Reg#(Bool)      onB      <- mkReg(False);
  Reg#(Bool)      cyc[2]   <- mkCReg(2, False);
  Reg#(Bool)      stb[2]   <- mkCReg(2, False);
  Reg#(UInt#(8))  begun[2] <- mkCReg(2, 0);
  Reg#(UInt#(8))  done[2]  <- mkCReg(2, 0);
  Reg#(Bool)      bad[2]   <- mkCReg(2, False);
  Reg#(Bool)      we       <- mkReg(False);
  Reg#(Bit#(AW))   adr      <- mkReg(0);
  Reg#(Bit#(DW))  dat      <- mkReg(0);
  Reg#(Bit#(TDiv#(DW, 8))) sel <- mkReg(0);
  // 主机规则写、命令序列读：用 ConfigReg，两边才排得出先后（否则 G0010，命令序列饿死）
  Vector#(8, Reg#(Bit#(DW))) got <- replicateM(mkConfigReg(0));
  Vector#(8, Reg#(Bool))     gotErr <- replicateM(mkConfigReg(False));
  Reg#(UInt#(16)) cycles   <- mkReg(0);
  Reg#(Bool)      saidOrphan <- mkReg(False);
  Reg#(Bool)      saidBoth   <- mkReg(False);

  rule master;
    Bool     st = onB ? sb.stall : sa.stall;
    Bool     ak = onB ? sb.ack   : sa.ack;
    Bool     er = onB ? sb.err   : sa.err;
    Bit#(DW) rd = onB ? sb.rdata : sa.rdata;
    sa.req(cyc[0] && !onB, stb[0] && !onB, we, adr, dat, sel);
    sb.req(cyc[0] && onB,  stb[0] && onB,  we, adr, dat, sel);

    if (cyc[0] && stb[0] && !st) begin
      stb[0] <= False;
      begun[0] <= begun[0] + 1;
    end
    Bool fail = False;
    if (ak || er) begin
      if (done[0] < 8) begin
        got[done[0]] <= rd;
        gotErr[done[0]] <= er;
      end
      done[0] <= done[0] + 1;
      if (done[0] >= begun[0] && !saidOrphan) begin
        $display("FAIL ACK or ERR came with no transfer outstanding");
        saidOrphan <= True; fail = True;
      end
    end
    if (ak && er && !saidBoth) begin
      $display("FAIL ACK and ERR were high in the same cycle");
      saidBoth <= True; fail = True;
    end
    if (fail) bad[0] <= True;
  endrule

  function Stmt put(Bool w, Bit#(AW) a, Bit#(DW) d, Bit#(TDiv#(DW, 8)) s) = seq
    action we <= w; adr <= a; dat <= d; sel <= s; stb[1] <= True; endaction
    await(!stb[1]);
  endseq;

  function Action fresh = action
    cyc[1] <= True; begun[1] <= 0; done[1] <= 0;
  endaction;

  function Stmt answers(UInt#(8) n, String what) = seq
    action cycles <= 0; endaction
    while (done[1] < n && cycles < 200) action cycles <= cycles + 1; endaction
    action
      if (done[1] != n) begin
        $display("FAIL %s: %0d of %0d transfers were answered", what, done[1], n);
        bad[1] <= True;
      end
      cyc[1] <= False;
    endaction
  endseq;

  function Stmt want(Integer i, Bit#(DW) v, Bool e, String what) = seq
    action
      if (got[i] != v || gotErr[i] != e) begin
        $display("FAIL %s: DAT_O %08h ERR %0d, want %08h and %0d", what, got[i], gotErr[i], v, e);
        bad[1] <= True;
      end
    endaction
  endseq;

  Stmt suite = seq
    // 四笔背靠背摆上去，下一笔不等上一笔的 ACK
    fresh;
    put(True,  'h04, 'h11111111, '1);
    put(True,  'h04, 'h22222222, '1);
    put(False, 'h04, 0, '1);
    put(False, 'h08, 0, '1);
    answers(4, "four pipelined transfers");
    want(2, 'h22222222, False, "a pipelined read after two pipelined writes");
    want(3, 2, False, "the write count after two writes");

    fresh;
    put(True,  'h0C, 'hFFFFFFFF, '1);
    put(False, 'h08, 0, '1);
    answers(2, "a write to the address that errors and a read");
    want(0, 0, True, "a write to the address that always errors");
    action
      if (got[1] != 2) begin $display("FAIL the errored write counted as a write: count %0d", got[1]); bad[1] <= True; end
    endaction

    fresh;
    put(True,  'h04, 'hAABBCCDD, 'b0101);
    put(False, 'h04, 0, '1);
    answers(2, "a half-strobed write and a read");
    want(1, 'h22BB22DD, False, "the read after a write strobing bytes 0 and 2");

    // CYC 为低时 STB 不算数
    action cyc[1] <= False; we <= True; adr <= 'h04; dat <= 'hDEADBEEF; sel <= '1; stb[1] <= True; endaction
    delay(4);
    action stb[1] <= False; endaction
    fresh;
    put(False, 'h04, 0, '1);
    put(False, 'h08, 0, '1);
    answers(2, "reads after STB was raised without CYC");
    want(0, 'h22BB22DD, False, "the register after STB without CYC");
    want(1, 3, False, "the write count after STB without CYC");
  endseq;

  Stmt test = seq
    suite;
    action onB <= True; endaction
    suite;
  endseq;

  FSM fsm <- mkFSM(test);
  Reg#(Bool) started <- mkReg(False);
  Reg#(UInt#(16)) cyc16 <- mkReg(0);

  rule go (!started);
    started <= True;
    fsm.start;
  endrule

  rule count;
    cyc16 <= cyc16 + 1;
    if (cyc16 > 5000) begin
      $display("TIMEOUT");
      $finish(1);
    end
  endrule

  rule fin (started && fsm.done);
    if (bad[1]) $display("FAILED");
    else $display("PASS wishbone: pipelined transfers start only with CYC, STB and STALL low, each gets one ACK "
                  + "or ERR in order, strobes merge, and a stalling target holds the next transfer with STALL");
    $finish(bad[1] ? 1 : 0);
  endrule
endmodule

endpackage
