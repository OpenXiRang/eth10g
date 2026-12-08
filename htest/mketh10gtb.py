"""Eth10g behavioral testbench: XGMII loopback, CRC-32 FCS good/bad detection, PTP capture, IRQ."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
fw = int(k.get("fifoWords", 16))
ptp = bool(k.get("ptp", True))
udp = bool(k.get("udpOffload", False))

(out / f"Eth10g{label}Tb.bsv").write_text(f'''package Eth10g{label}Tb;

import ConfigReg::*;
import RegIf::*;
import Eth10g::*;

(* synthesize *)
module mkEth10g{label}Tb(Empty);
  Eth10gIfc#(8, 32, {fw}) dut <- mkEth10g(Eth10gCfg {{ ptp: {str(ptp).title()}, udpOffload: {str(udp).title()} }});
  Reg#(Bit#(8)) step <- mkConfigReg(0);
  Reg#(Bool) bad <- mkReg(False);
  Reg#(Bool) irqObs <- mkConfigReg(False);

  rule obs_irq;
    irqObs <= dut.irq;
  endrule

  rule run;
    Bool failNow = False;
    case (step)
      0: noAction;
      1: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h00, write: True, wdata: 32'hF, wstrb: 4'hF }});
      end
      2: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'hAABB_CCDD, wstrb: 4'hF }});
      end
      4: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h04, write: True, wdata: 32'h1122_3344, wstrb: 4'hF }});
      end
      6: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: 32'h1, wstrb: 4'hF }}); // EOP valid
      end
      9: begin
        let st <- dut.regs.access(RegReq {{ addr: 8'h24, write: False, wdata: 0, wstrb: 4'hF }});
        let rw <- dut.regs.access(RegReq {{ addr: 8'h10, write: False, wdata: 0, wstrb: 4'hF }});
        let ps <- dut.regs.access(RegReq {{ addr: 8'h18, write: False, wdata: 0, wstrb: 4'hF }});
        if (!irqObs || st.rdata[0] != 1'b1 || rw.rdata != 32'hAABB_CCDD || ({str(ptp).title()} && ps.rdata < 100)) begin
          $display("FAIL eth10g st=%08h rw=%08h ps=%0d irq=%b", st.rdata, rw.rdata, ps.rdata, irqObs);
          failNow = True;
        end
      end
      10: begin
        let _ <- dut.regs.access(RegReq {{ addr: 8'h08, write: True, wdata: 32'h7, wstrb: 4'hF }}); // bad FCS inj
      end
      13: begin
        let st <- dut.regs.access(RegReq {{ addr: 8'h24, write: False, wdata: 0, wstrb: 4'hF }});
        if (st.rdata[1] != 1'b1) begin
          $display("FAIL bad fcs not flagged st=%08h", st.rdata);
          failNow = True;
        end
      end
      default: if (step >= 15) begin
        if (bad || failNow) $finish(1);
        else begin $display("PASS Eth10gTb"); $finish(0); end
      end
    endcase
    if (failNow) bad <= True;
    step <= step + 1;
  endrule
endmodule

endpackage
''', encoding="utf-8")
