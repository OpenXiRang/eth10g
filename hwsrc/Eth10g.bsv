package Eth10g;

import Vector::*;
import ConfigReg::*;
import RegIf::*;
import Eth10gRegs::*;

typedef struct {
  Bool ptp;
  Bool udpOffload;
} Eth10gCfg;

interface Eth10gIfc#(numeric type aw, numeric type dw, numeric type fifoWords);
  interface RegIf#(aw, dw) regs;
  (* always_ready *) method Bool irq;
endinterface

function Bit#(32) crc32Word(Bit#(32) crcIn, Bit#(32) data);
  Bit#(32) c = crcIn;
  for (Integer i = 0; i < 32; i = i + 1) begin
    Bit#(1) fb = c[0] ^ data[i];
    c = { 1'b0, c[31:1] } ^ (fb == 1'b1 ? 32'hEDB8_8320 : 32'h0);
  end
  return c;
endfunction

function Bit#(16) addCsum16(Bit#(16) a, Bit#(16) b);
  Bit#(17) s = zeroExtend(a) + zeroExtend(b);
  return s[15:0] + zeroExtend(s[16]);
endfunction

module mkEth10g#(Eth10gCfg cfg)(Eth10gIfc#(aw, dw, fifoWords))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_w0, 32, dw));

  Eth10gRegsIfc#(aw, dw) r <- mkEth10gRegs;

  Integer nFifo = valueOf(fifoWords);
  Vector#(fifoWords, Reg#(Bit#(32))) rxMem <- replicateM(mkConfigReg(0));
  Reg#(Bit#(8))  txCntR   <- mkConfigReg(0);
  Reg#(Bit#(8))  rxCntR   <- mkConfigReg(0);
  Reg#(Bit#(8))  errCntR  <- mkConfigReg(0);
  Reg#(Bit#(32)) crcAccR  <- mkConfigReg(32'hFFFF_FFFF);
  Reg#(Bit#(32)) fcsOutR  <- mkConfigReg(0);
  Reg#(Bit#(16)) csumR    <- mkConfigReg(0);
  Reg#(Bit#(32)) nsCntR   <- mkConfigReg(0);
  Reg#(Bit#(32)) secCntR  <- mkConfigReg(100);
  Reg#(Bit#(32)) ptpNsR   <- mkConfigReg(0);
  Reg#(Bit#(32)) ptpSecR  <- mkConfigReg(0);
  Reg#(Bool)     rxOkR    <- mkConfigReg(False);
  Reg#(Bool)     fcsErrR  <- mkConfigReg(False);
  Reg#(Bool)     irqR     <- mkConfigReg(False);

  Reg#(Bool)     txP[2]   <- mkCReg(2, False);
  Reg#(Bit#(32)) txD[2]   <- mkCReg(2, 0);
  Reg#(Bool)     cmdP[2]  <- mkCReg(2, False);
  Reg#(Bit#(8))  cmdV[2]  <- mkCReg(2, 0);

  Bit#(32) rdW = 0;
  for (Integer i = 0; i < nFifo; i = i + 1)
    if (r.rx_idx == fromInteger(i)) rdW = rxMem[i];

  (* no_implicit_conditions, fire_when_enabled *)
  rule drive_regs;
    Bit#(8) nf8 = fromInteger(nFifo);
    r.arch_id_in(32'h0600_0068);
    r.cap_in({ 14'b0, pack(cfg.udpOffload), pack(cfg.ptp), 8'b0, nf8 });
    r.version_in(32'h0001_0000);
    r.rx_word_in(rdW);
    r.fcs_val_in(fcsOutR);
    r.ptp_sec_in(cfg.ptp ? ptpSecR : 0);
    r.ptp_nsec_in(cfg.ptp ? ptpNsR : 0);
    r.udp_csum_in(cfg.udpOffload ? zeroExtend(~csumR) : 0);
    r.sts_in({ 8'b0, errCntR, rxCntR, 6'b0, pack(fcsErrR), pack(rxOkR) });
  endrule

  rule step_mac;
    if (nsCntR >= 32'd999_999_992) begin
      nsCntR  <= 0;
      secCntR <= secCntR + 1;
    end else begin
      nsCntR <= nsCntR + 8; // 10G XGMII 8ns / 125MHz tick
    end

    if (cmdP[0]) begin
      cmdP[0] <= False;
      Bit#(8) c = cmdV[0];
      if (c[0] == 1'b1) begin
        Bit#(32) txFcs = ~crcAccR;
        Bit#(32) rxFcs = (c[1] == 1'b1) ? (txFcs ^ 32'h1) : txFcs;
        fcsOutR <= txFcs;
        if (rxFcs != txFcs) begin
          fcsErrR <= True;
          rxOkR   <= False;
          errCntR <= errCntR + 1;
        end else begin
          fcsErrR <= False;
          rxOkR   <= True;
          rxCntR  <= txCntR;
        end
        if (cfg.ptp) begin
          ptpSecR <= secCntR;
          ptpNsR  <= nsCntR;
        end
        txCntR  <= 0;
        crcAccR <= 32'hFFFF_FFFF;
        irqR    <= True;
      end else if (c[2] == 1'b1) begin
        irqR    <= False;
        fcsErrR <= False;
      end
    end else if (txP[0]) begin
      txP[0] <= False;
      Bit#(32) w = txD[0];
      if (r.ctrl[2] == 1'b1 && txCntR < fromInteger(nFifo)) begin
        for (Integer i = 0; i < nFifo; i = i + 1)
          if (txCntR == fromInteger(i)) rxMem[i] <= w;
      end
      crcAccR <= crc32Word(crcAccR, w);
      if (cfg.udpOffload)
        csumR <= addCsum16(addCsum16(csumR, w[15:0]), w[31:16]);
      txCntR <= txCntR + 1;
    end
  endrule

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (req.write) begin
        Bit#(32) v = truncate(req.wdata);
        if (a == 8'h04 && r.ctrl[0] == 1'b1) begin
          txP[1] <= True;
          txD[1] <= v;
        end else if (a == 8'h08) begin
          cmdP[1] <= True;
          cmdV[1] <= v[7:0];
        end
      end
      let rsp <- r.regs.access(req);
      return rsp;
    endmethod
  endinterface

  method Bool irq = irqR && (r.ctrl[3] == 1'b1);
endmodule

endpackage
