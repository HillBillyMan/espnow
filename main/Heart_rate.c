/*
  Optical Heart Rate Detection — Maxim PBA Algorithm (SparkFun port to C)

  Based on SparkFun's heartRate.cpp (Maxim PBA algorithm).
  Copyright (C) 2016 Maxim Integrated.
  License: MIT (see original notice). Algorithm logic preserved; Arduino removed.
*/

#include <stdint.h>
#include <stdbool.h>
#include "heart_rate.h"

// ---------- SparkFun/Maxim beat detector (ported from heartRate.cpp) ----------
static int16_t IR_AC_Max = 20;
static int16_t IR_AC_Min = -20;
static int16_t IR_AC_Signal_Current = 0;
static int16_t IR_AC_Signal_Previous = 0;
static int16_t IR_AC_Signal_min = 0;
static int16_t IR_AC_Signal_max = 0;
static int16_t IR_Average_Estimated = 0;
static int16_t positiveEdge = 0;
static int16_t negativeEdge = 0;
static int32_t ir_avg_reg = 0;
static int16_t cbuf[32] = {0};
static uint8_t offset = 0;

static const uint16_t FIRCoeffs[12] = {
    172, 321, 579, 927, 1360, 1858, 2390, 2916, 3391, 3768, 4012, 4096
};

static int16_t averageDCEstimator(int32_t *p, uint16_t x) {
    *p += ((((int32_t)x << 15) - *p) >> 4);
    return (int16_t)(*p >> 15);
}

static int16_t lowPassFIRFilter(int16_t din) {
    cbuf[offset] = din;
    int32_t z = (int32_t)FIRCoeffs[11] * cbuf[(offset - 11) & 0x1F];
    for (uint8_t i = 0; i < 11; i++) {
        z += (int32_t)FIRCoeffs[i] *
             (int32_t)(cbuf[(offset - i) & 0x1F] + cbuf[(offset - 22 + i) & 0x1F]);
    }
    offset = (uint8_t)((offset + 1) & 0x1F);
    return (int16_t)(z >> 15);
}

static bool checkForBeat(int32_t sample)
{
    bool beatDetected = false;

    IR_AC_Signal_Previous = IR_AC_Signal_Current;

    IR_Average_Estimated = averageDCEstimator(&ir_avg_reg, (uint16_t)sample);
    IR_AC_Signal_Current = lowPassFIRFilter((int16_t)(sample - IR_Average_Estimated));

    if ((IR_AC_Signal_Previous < 0) && (IR_AC_Signal_Current >= 0)) {
        IR_AC_Max = IR_AC_Signal_max;
        IR_AC_Min = IR_AC_Signal_min;
        positiveEdge = 1;
        negativeEdge = 0;
        IR_AC_Signal_max = 0;

        if ((IR_AC_Max - IR_AC_Min) > 20 && (IR_AC_Max - IR_AC_Min) < 1000) {
            beatDetected = true;
        }
    }

    if ((IR_AC_Signal_Previous > 0) && (IR_AC_Signal_Current <= 0)) {
        positiveEdge = 0;
        negativeEdge = 1;
        IR_AC_Signal_min = 0;
    }

    if (positiveEdge && (IR_AC_Signal_Current > IR_AC_Signal_Previous)) {
        IR_AC_Signal_max = IR_AC_Signal_Current;
    }
    if (negativeEdge && (IR_AC_Signal_Current < IR_AC_Signal_Previous)) {
        IR_AC_Signal_min = IR_AC_Signal_Current;
    }
    return beatDetected;
}

// ---------- Minimal BPM wrapper (mirrors SparkFun-style rolling average) ----------
static uint32_t lastBeatMs = 0;
static int rates[4] = {0,0,0,0};
static int rspot = 0;
static volatile int g_bpm = 0;

void hr_init(void) {
    IR_AC_Max = 20; IR_AC_Min = -20;
    IR_AC_Signal_Current = IR_AC_Signal_Previous = 0;
    IR_AC_Signal_min = IR_AC_Signal_max = 0;
    IR_Average_Estimated = 0;
    positiveEdge = negativeEdge = 0;
    ir_avg_reg = 0;
    for (int i=0;i<32;i++) cbuf[i] = 0;
    offset = 0;

    lastBeatMs = 0;
    for (int i=0;i<4;i++) rates[i] = 0;
    rspot = 0;
    g_bpm = 0;
}

bool hr_process_sample(uint32_t ir_sample, uint32_t now_ms)
{
    if (checkForBeat((int32_t)ir_sample)) {
        uint32_t delta = (lastBeatMs == 0) ? 0 : (now_ms - lastBeatMs);
        lastBeatMs = now_ms;

        if (delta > 0) {
            float inst_bpm = 60.0f / (delta / 1000.0f);
            if (inst_bpm > 20.0f && inst_bpm < 255.0f) {
                rates[rspot++] = (int)inst_bpm;
                rspot &= 3;
                int sum = 0; for (int i=0;i<4;i++) sum += rates[i];
                g_bpm = sum / 4;
                return true;
            }
        }
    }
    return false;
}

int hr_get_bpm(void) {
    return g_bpm;
}