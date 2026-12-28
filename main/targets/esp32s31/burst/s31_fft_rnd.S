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
    li   t2, 4
    ble  t6, t2, .Lfour     // N = 8 starts with N2 = 4

// Each pass has ie groups. SIMD loads/stores walk both half-groups;
// only the remaining half-group stride is needed between groups.
.fft2r_l1:
        mv t1, t0
        mv x26, a2
        mv x24, a0
        slli t5, t6, 2
        add x25, x24, t5
        srli a7, t6, 2
.fft2r_l2:
            esp.vldbc.32.ip q5, x26, 4
            esp.lp.setup    0, a7, .fft2r_l3        // main butterfly loop
                esp.vld.128.ip      q0, x25, 0      // Load data[m  .. m + 3]
                esp.vld.128.ip      q2, x24, 0      // Load data[ia .. ia + 3]
                esp.cmul.s16        q1, q5, q0, 2
                esp.vmul.s16        q2, q2, q6      // q0 = in_data_ia*0x7fff
                esp.cmul.s16        q1, q5, q0, 3
                esp.vsub.s16        q3, q2, q1     // input[2 * m] = input[2 * ia] - re_temp;

                esp.vadd.s16.st.incp   q3, x25, q4, q2, q1
                esp.vadd.s16 q4,q4,q7
.fft2r_l3:      esp.vst.128.ip         q4, x24, 16

            add x24, x24, t5
            add x25, x25, t5
            addi t1, t1, -1
            bnez t1, .fft2r_l2

        slli t0, t0, 1
        srli t6, t6, 1
        bgt t6, t2, .fft2r_l1

    // N2=4: one vector pair per group. Advance both streams by eight
    // complex samples directly. t0 = N/8 also drives the two final passes.
.Lfour:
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
