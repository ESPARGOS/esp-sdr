// Copyright 2024 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "dsps_fft2r_platform.h"

#if (dsps_fft2r_sc16_arp4_enabled == 1)

// S31 SIMD FFT, derived from ESP-DSP arp4. As in the S3 kernel,
// add one to each sum branch to counter truncation bias, and process every
// final-stage group (the upstream loop skips eight samples). Keep this
// routine on the SIMD-capable core (core 1); changing cores breaks cycle timing.
    .text
    .align  4
    .global s31_fft2r_sc16_rnd
    .type   s31_fft2r_sc16_rnd,@function

s31_fft2r_sc16_rnd:
//esp_err_t s31_fft2r_sc16_rnd(int16_t *data, int N, int16_t *w);

    add sp,sp,-32
    sw  s8, 4(sp)
    sw  s9, 8(sp)
    sw  s10, 12(sp)
    sw s11,20(sp)

    li  a4, 16
    esp.movx.w.sar  a4

    li  a4, 0x7fff
    sw  a4, 0(sp)
    mv  x26, sp
    esp.vldbc.16.ip     q6, x26, 0
    li a4,1
    sw a4,16(sp)
    addi x27,sp,16
    esp.vldbc.16.ip q7,x27,0
#
    srli t6, a1, 1 // t6 = N2 = N/2
    li   t0, 1     // t0 - ie
    li   t2, 8

// Two radix-2 stages per pass while N2 >= 8. Each stage keeps its own per-element
// operation sequence (cmul with the group twiddle, vmul by 0x7fff, sub, add, +1),
// so results are bit-identical to running the stages one after another; only the
// intermediate store/load between the two stages is removed. Stage s, group g uses
// w[g]; stage s+1 splits it into groups 2g (w[2g]) and 2g+1 (w[2g+1]).
//   A = x[base+k], B = x[base+k+N2/2], C = x[base+k+N2], D = x[base+k+3N2/2]
.Lr_pass:
        blt  t6, t2, .Lr_done
        mv   t1, t0                 // groups of stage s
        mv   x26, a2                // &w[g]
        mv   a5, a2                 // &w[2g]
        addi a4, a2, 4              // &w[2g+1]
        mv   x24, a0                // A
        slli t5, t6, 1              // quarter = (N2/2) complex = N2*2 bytes
        add  x25, x24, t5           // B
        add  t3, x25, t5            // C
        add  t4, t3, t5             // D
        sh1add a3, t5, t5           // 3 * quarter
        srli a7, t6, 3              // vectors per quarter
.Lr_group:
            esp.lp.setup 0, a7, .Lr_end
                esp.vldbc.32.ip q5, x26, 0      // w[g]
                esp.vld.128.ip  q1, t3, 0       // C
                esp.vld.128.ip  q0, x24, 0      // A
                esp.cmul.s16    q4, q5, q1, 2
                esp.vmul.s16    q0, q0, q6
                esp.cmul.s16    q4, q5, q1, 3
                esp.vld.128.ip  q3, t4, 0       // D
                esp.vsub.s16    q1, q0, q4      // C' (stage s, m)
                esp.vadd.s16    q0, q0, q4
                esp.vld.128.ip  q2, x25, 0      // B
                esp.vadd.s16    q0, q0, q7      // A' (stage s, ia)
                esp.cmul.s16    q4, q5, q3, 2
                esp.vmul.s16    q2, q2, q6
                esp.cmul.s16    q4, q5, q3, 3
                esp.vsub.s16    q3, q2, q4      // D'
                esp.vadd.s16    q2, q2, q4
                esp.vldbc.32.ip q5, a5, 0       // w[2g]
                esp.vadd.s16    q2, q2, q7      // B'
                esp.cmul.s16    q4, q5, q2, 2   // stage s+1, group 2g: (A', B')
                esp.vmul.s16    q0, q0, q6
                esp.cmul.s16    q4, q5, q2, 3
                esp.vsub.s16    q2, q0, q4      // B''
                esp.vadd.s16    q0, q0, q4
                esp.vst.128.ip  q2, x25, 16
                esp.vadd.s16    q0, q0, q7      // A''
                esp.vldbc.32.ip q5, a4, 0       // w[2g+1]
                esp.vst.128.ip  q0, x24, 16
                esp.cmul.s16    q4, q5, q3, 2   // stage s+1, group 2g+1: (C', D')
                esp.vmul.s16    q1, q1, q6
                esp.cmul.s16    q4, q5, q3, 3
                esp.vsub.s16    q3, q1, q4      // D''
                esp.vadd.s16    q1, q1, q4
                esp.vst.128.ip  q3, t4, 16
                esp.vadd.s16    q1, q1, q7      // C''
.Lr_end:        esp.vst.128.ip  q1, t3, 16
            addi x26, x26, 4
            addi a5, a5, 8
            addi a4, a4, 8
            add  x24, x24, a3
            add  x25, x25, a3
            add  t3, t3, a3
            add  t4, t4, a3
            addi t1, t1, -1
            bnez t1, .Lr_group
        slli t0, t0, 2
        srli t6, t6, 2
        j    .Lr_pass
.Lr_done:
    // An odd number of stages leaves N2 = 4 (then ie = N/8): one radix-2 pass with
    // one vector pair per group, as before.
    li   t2, 4
    bne  t6, t2, .Lr_final
    mv x26, a2
    mv x24, a0
    addi x25, a0, 16
    esp.lp.setup 0, t0, .Lfour_end
        esp.vldbc.32.ip q5, x26, 4
        esp.vld.128.ip q0, x25, 0
        esp.vld.128.ip q2, x24, 0
        esp.cmul.s16 q1, q5, q0, 2
        esp.vmul.s16 q2, q2, q6
        esp.cmul.s16 q1, q5, q0, 3
        esp.vsub.s16 q3, q2, q1
        esp.vadd.s16 q4, q2, q1
        esp.vst.128.ip q3, x25, 32
        esp.vadd.s16 q4, q4, q7
.Lfour_end: esp.vst.128.ip q4, x24, 32
.Lr_final:
    srli t0, a1, 3  // N/8 groups drive the two final passes

    mv      x26, a2         // x26 - pointer to w
    mv      x24, a0
    esp.lp.setup    0, t0, .fft2r_l2_1
        esp.vldbc.32.ip     q2, x26, 4
        esp.vldbc.32.ip     q7, x26, 4
        esp.vunzip.32       q2, q7
        esp.vldbc.16.ip q7,x27,0

        esp.vld.l.64.ip     q0, x24, 8
        esp.vld.l.64.ip     q1, x24, 8
        esp.vld.h.64.ip     q0, x24, 8
        esp.vld.h.64.ip     q1, x24, -24

        esp.vmul.s16        q0, q0, q6
        esp.cmul.s16        q3, q2, q1, 2
        esp.cmul.s16        q3, q2, q1, 3
        esp.vsub.s16        q4, q0, q3
        esp.vadd.s16        q5, q0, q3
        esp.vadd.s16        q5, q5, q7

        esp.vst.l.64.ip      q5, x24, 8
        esp.vst.l.64.ip      q4, x24, 8
        esp.vst.h.64.ip      q5, x24, 8
.fft2r_l2_1:        esp.vst.h.64.ip      q4, x24, 8

    mv      x26, a2  // x26 - pointer to w
    mv      x24, a0
    // lp.setup executes exactly t0 iterations. The upstream decrement skips
    // the final eight complex samples of the last radix-2 stage on S31.

    esp.lp.setup    0, t0, .fft2r_l2_0
        esp.vld.128.ip      q0, x24, 16  // q0 = ia
        esp.vld.128.ip      q1, x24,-16  // q1 = m
        esp.vld.128.ip      q2, x26, 16

        esp.vunzip.32       q0, q1

        esp.cmul.s16        q3, q2, q1, 2
        esp.vmul.s16        q0, q0, q6
        esp.cmul.s16        q3, q2, q1, 3

        esp.vsub.s16        q1, q0, q3
        esp.vadd.s16        q0, q0, q3
        esp.vadd.s16        q0, q0, q7

        esp.vzip.32         q0, q1

        esp.vst.128.ip      q0, x24, 16
.fft2r_l2_0: esp.vst.128.ip      q1, x24, 16

    lw  s8, 4(sp)
    lw  s9, 8(sp)
    lw  s10, 12(sp)
    lw s11,20(sp)
    add sp,sp,32
    li  a0,0
    ret

#endif // dsps_fft2r_sc16_arp4_enabled
