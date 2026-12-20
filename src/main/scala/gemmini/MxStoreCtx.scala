package gemmini

import chisel3._
import chisel3.util._
import GemminiISA._

// MX store epochs (mx_store_epochs).
//
// The store path (StoreController, the Scratchpad's write side, AccumulatorScale, MxRequantizer) needs the output
// format and the requantizer's scale-output state of the program point where a store was issued. The
// ExecuteController applies a config as soon as the mesh is empty, which can be before older stores have run, so its
// registers are not that state.
//
// An epoch is a stretch of the program, in program order, during which the store-visible state does not change. That
// state is one MxStoreCtx. LoopMatmul keeps the newest context at its command input and gives each epoch a 2-bit id;
// every command carries the id in its mode tag (MxCmdMode.ep). The Controller holds the contexts of the live epochs
// in a 4-entry table. The StoreController loads its own copy of a store's context when a store of another epoch
// reaches it and the store path is empty, and every store-side reader uses that copy.
class MxStoreCtx extends Bundle {
  val out_fmt = UInt(2.W)       // config_ex output format: 3 = BF16, 0 = FP8 class, 1 = FP6 class, 2 = FP4 (0: direct FP6)
  val mxquant = Bool()          // the output is requantized
  val alt = Bool()              // config_ex alt sub-format bit, before the direct-FP6 mask
  val out_fp6 = UInt(2.W)       // direct FP6 output {direct, alt}
  val lut_en = Bool()           // codebooks enabled (MX_LOAD_LUT .. MX_LUT_DISABLE), before the direct-FP6 mask
  val scale_base = UInt(33.W)   // CONFIG_SCALE_MEM: host address of the output block scales
  val resident = Bool()         //   output scales also go to the act-scale window
  val act_sel = Bool()          //   act-scale half this matmul reads (resident scales go to the other); 0 unless resident
  val bound_i = UInt(9.W)       //   loop bounds in tiles
  val bound_j = UInt(9.W)
  val bound_k = UInt(9.W)
  val gran = UInt(16.W)         //   output codebook update granularity
  val reset = Bool()            // the epoch starts with a scale-counter reset (CONFIG_SCALE_MEM rs1[62]); an event

  def out_alt: Bool = alt && !out_fp6(1)
  def out_lut_en: Bool = lut_en && !out_fp6(1)
  def byte_codes: Bool = out_fmt === 0.U && !out_lut_en && !out_alt   // 8-bit requant codes, not 4-bit
}

object MxStoreCtx {
  val idBits = 2
  val entries = 1 << idBits

  // The fields a full config_ex (not strides only) sets; same decode as the ExecuteController.
  def configEx(c: MxStoreCtx, rs1: UInt, fp6_direct: Boolean): Unit = {
    val x = rs1.asTypeOf(new ConfigExRs1(16))   // only fields below bit 32 are read
    val d_o = MxCmdMode.fp6Direct(x.output_mx_format, x.uselut.asBool) && fp6_direct.B
    c.out_fmt := Mux(d_o, 0.U, x.output_mx_format)
    c.mxquant := x.output_mx_format =/= 3.U
    c.alt := x.mx_fp8_altfmt.asBool
    c.out_fp6 := Cat(d_o, d_o && x.mx_fp8_altfmt.asBool)
  }

  // The fields a CONFIG_SCALE_MEM sets; same decode as the ExecuteController.
  def configScaleMem(c: MxStoreCtx, rs1: UInt, rs2: UInt): Unit = {
    c.scale_base := rs1(32, 0)
    c.bound_i := rs1(41, 33)
    c.bound_j := rs1(50, 42)
    c.bound_k := rs1(59, 51)
    c.act_sel := rs1(60)
    c.resident := rs1(63)
    c.gran := rs2(15, 0)
  }
}
