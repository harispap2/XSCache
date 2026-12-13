/** *************************************************************************************
 * Copyright (c) 2020-2021 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2020-2021 Peng Cheng Laboratory
 *
 * XiangShan is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 *          http://license.coscl.org.cn/MulanPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 *
 * See the Mulan PSL v2 for more details.
 * *************************************************************************************
 */

package xscache.coupledL2

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xscache.coupledL2.utils._

class MSHRBufRead(implicit p: Parameters) extends L2Bundle {
  val id = Output(UInt(mshrBits.W))
}

class MSHRBufResp(implicit p: Parameters) extends L2Bundle {
  val data = Output(new DSBlock)
}

class MSHRBufWrite(implicit p: Parameters) extends L2Bundle {
  val id = Output(UInt(mshrBits.W))
  val data = Output(new DSBlock)
  val beatMask = Output(UInt(beatSize.W))
}

// MSHR Buffer is used when MSHR needs to save data, so each buffer entry corresponds to an MSHR
class MSHRBuffer(wPorts: Int = 1)(implicit p: Parameters) extends L2Module {
  val io = IO(new Bundle() {
    val r = Flipped(ValidIO(new MSHRBufRead))
    val resp = new MSHRBufResp
    val w = Vec(wPorts, Flipped(ValidIO(new MSHRBufWrite)))
  })

  val buffer = Reg(Vec(mshrsAll, Vec(beatSize, UInt((beatBytes * 8).W))))
  val poison = io.resp.data.poisonMask.map { mask =>
    val bitsPerBeat = (mask.getWidth / beatSize).max(1)
    Reg(Vec(mshrsAll, Vec(beatSize, UInt(bitsPerBeat.W))))
  }

  for ((block, id) <- buffer.zipWithIndex) {
    val writes = io.w.map(w => w.valid && w.bits.id === id.U)
    assert(PopCount(writes) <= 2.U, "triple write to the same MSHR buffer entry")

    for ((beat, index) <- block.zipWithIndex) {
      val select = io.w.zip(writes).map { case (w, valid) => valid && w.bits.beatMask(index) }
      val values = io.w.map(_.bits.data.data((index + 1) * beatBytes * 8 - 1, index * beatBytes * 8))
      when (select.reduce(_ || _)) {
        beat := PriorityMux(select, values)
        poison.foreach { masks =>
          val bitsPerBeat = masks(id)(index).getWidth
          val values = io.w.map { w =>
            val mask = w.bits.data.poisonMask.get
            if (mask.getWidth == 1) mask else mask((index + 1) * bitsPerBeat - 1, index * bitsPerBeat)
          }
          masks(id)(index) := PriorityMux(select, values)
        }
      }
    }
  }

  io.resp.data.poisonMask.zip(poison).foreach { case (out, masks) =>
    val lineMask = masks(io.r.bits.id(log2Ceil(mshrsAll) - 1, 0)).asUInt
    out := RegEnable(if (out.getWidth == 1) lineMask.orR.asUInt else lineMask, io.r.valid)
  }

  val rdata = buffer(io.r.bits.id).asUInt
  io.resp.data.data := RegEnable(rdata, 0.U.asTypeOf(rdata), io.r.valid)
}

// may consider just choose an empty entry to insert
// instead of using MSHRId to index
// by this, we can reduce the size of MSHRBuffer
// yet another problem, MSHR may be unable to insert because of FULL
