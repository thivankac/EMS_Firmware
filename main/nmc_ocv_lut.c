/**
 * @file nmc_ocv_lut.c
 * @brief Implementation of NMC Open Circuit Voltage Look-Up Tables and Interpolators
 */

#include "nmc_ocv_lut.h"
#include <math.h>

/* ========================================================================== */
/* Empirical NMC OCV Lookup Tables                                            */
/* ========================================================================== */

/**
 * 101-Point OCV Array (0% to 100% in 1% increments: index i corresponds to SOC = i/100.0)
 * Characterized empirically from GITT relaxation rest periods of 3.80 Ah NMC cell.
 */
static const float nmc_ocv_101_table[NMC_OCV_LUT_SIZE_101] = {
    2.80000f, /* [  0] SOC =   0.0% */
    2.96083f, /* [  1] SOC =   1.0% */
    3.01009f, /* [  2] SOC =   2.0% */
    3.04756f, /* [  3] SOC =   3.0% */
    3.07628f, /* [  4] SOC =   4.0% */
    3.10501f, /* [  5] SOC =   5.0% */
    3.12835f, /* [  6] SOC =   6.0% */
    3.14978f, /* [  7] SOC =   7.0% */
    3.17068f, /* [  8] SOC =   8.0% */
    3.18717f, /* [  9] SOC =   9.0% */
    3.20366f, /* [ 10] SOC =  10.0% */
    3.21914f, /* [ 11] SOC =  11.0% */
    3.23350f, /* [ 12] SOC =  12.0% */
    3.24786f, /* [ 13] SOC =  13.0% */
    3.26309f, /* [ 14] SOC =  14.0% */
    3.27848f, /* [ 15] SOC =  15.0% */
    3.29440f, /* [ 16] SOC =  16.0% */
    3.31226f, /* [ 17] SOC =  17.0% */
    3.33012f, /* [ 18] SOC =  18.0% */
    3.34891f, /* [ 19] SOC =  19.0% */
    3.36836f, /* [ 20] SOC =  20.0% */
    3.38782f, /* [ 21] SOC =  21.0% */
    3.40597f, /* [ 22] SOC =  22.0% */
    3.42406f, /* [ 23] SOC =  23.0% */
    3.44169f, /* [ 24] SOC =  24.0% */
    3.45833f, /* [ 25] SOC =  25.0% */
    3.47498f, /* [ 26] SOC =  26.0% */
    3.49039f, /* [ 27] SOC =  27.0% */
    3.50525f, /* [ 28] SOC =  28.0% */
    3.51980f, /* [ 29] SOC =  29.0% */
    3.52900f, /* [ 30] SOC =  30.0% */
    3.53819f, /* [ 31] SOC =  31.0% */
    3.54684f, /* [ 32] SOC =  32.0% */
    3.55475f, /* [ 33] SOC =  33.0% */
    3.56265f, /* [ 34] SOC =  34.0% */
    3.57422f, /* [ 35] SOC =  35.0% */
    3.58676f, /* [ 36] SOC =  36.0% */
    3.59939f, /* [ 37] SOC =  37.0% */
    3.61246f, /* [ 38] SOC =  38.0% */
    3.62553f, /* [ 39] SOC =  39.0% */
    3.63818f, /* [ 40] SOC =  40.0% */
    3.65045f, /* [ 41] SOC =  41.0% */
    3.66273f, /* [ 42] SOC =  42.0% */
    3.67548f, /* [ 43] SOC =  43.0% */
    3.68828f, /* [ 44] SOC =  44.0% */
    3.70106f, /* [ 45] SOC =  45.0% */
    3.71375f, /* [ 46] SOC =  46.0% */
    3.72644f, /* [ 47] SOC =  47.0% */
    3.73767f, /* [ 48] SOC =  48.0% */
    3.74804f, /* [ 49] SOC =  49.0% */
    3.75841f, /* [ 50] SOC =  50.0% */
    3.76692f, /* [ 51] SOC =  51.0% */
    3.77543f, /* [ 52] SOC =  52.0% */
    3.78367f, /* [ 53] SOC =  53.0% */
    3.79142f, /* [ 54] SOC =  54.0% */
    3.79917f, /* [ 55] SOC =  55.0% */
    3.80639f, /* [ 56] SOC =  56.0% */
    3.81342f, /* [ 57] SOC =  57.0% */
    3.82041f, /* [ 58] SOC =  58.0% */
    3.82710f, /* [ 59] SOC =  59.0% */
    3.83379f, /* [ 60] SOC =  60.0% */
    3.84022f, /* [ 61] SOC =  61.0% */
    3.84638f, /* [ 62] SOC =  62.0% */
    3.85253f, /* [ 63] SOC =  63.0% */
    3.85898f, /* [ 64] SOC =  64.0% */
    3.86548f, /* [ 65] SOC =  65.0% */
    3.87283f, /* [ 66] SOC =  66.0% */
    3.88335f, /* [ 67] SOC =  67.0% */
    3.89388f, /* [ 68] SOC =  68.0% */
    3.90718f, /* [ 69] SOC =  69.0% */
    3.92249f, /* [ 70] SOC =  70.0% */
    3.93781f, /* [ 71] SOC =  71.0% */
    3.94844f, /* [ 72] SOC =  72.0% */
    3.95881f, /* [ 73] SOC =  73.0% */
    3.96934f, /* [ 74] SOC =  74.0% */
    3.98021f, /* [ 75] SOC =  75.0% */
    3.99107f, /* [ 76] SOC =  76.0% */
    4.00189f, /* [ 77] SOC =  77.0% */
    4.01268f, /* [ 78] SOC =  78.0% */
    4.02341f, /* [ 79] SOC =  79.0% */
    4.03295f, /* [ 80] SOC =  80.0% */
    4.04248f, /* [ 81] SOC =  81.0% */
    4.05095f, /* [ 82] SOC =  82.0% */
    4.05794f, /* [ 83] SOC =  83.0% */
    4.06493f, /* [ 84] SOC =  84.0% */
    4.06937f, /* [ 85] SOC =  85.0% */
    4.07313f, /* [ 86] SOC =  86.0% */
    4.07675f, /* [ 87] SOC =  87.0% */
    4.07960f, /* [ 88] SOC =  88.0% */
    4.08245f, /* [ 89] SOC =  89.0% */
    4.08566f, /* [ 90] SOC =  90.0% */
    4.08919f, /* [ 91] SOC =  91.0% */
    4.09273f, /* [ 92] SOC =  92.0% */
    4.09772f, /* [ 93] SOC =  93.0% */
    4.10289f, /* [ 94] SOC =  94.0% */
    4.10907f, /* [ 95] SOC =  95.0% */
    4.11808f, /* [ 96] SOC =  96.0% */
    4.12708f, /* [ 97] SOC =  97.0% */
    4.14322f, /* [ 98] SOC =  98.0% */
    4.16351f, /* [ 99] SOC =  99.0% */
    4.18380f  /* [100] SOC = 100.0% */
};

/**
 * 21-Point OCV Array (0% to 100% in 5% increments)
 */
static const float nmc_ocv_21_table[NMC_OCV_LUT_SIZE_21] = {
    2.80000f, /* [ 0] SOC =   0.0% */
    3.10501f, /* [ 1] SOC =   5.0% */
    3.20366f, /* [ 2] SOC =  10.0% */
    3.27848f, /* [ 3] SOC =  15.0% */
    3.36836f, /* [ 4] SOC =  20.0% */
    3.45833f, /* [ 5] SOC =  25.0% */
    3.52900f, /* [ 6] SOC =  30.0% */
    3.57422f, /* [ 7] SOC =  35.0% */
    3.63818f, /* [ 8] SOC =  40.0% */
    3.70106f, /* [ 9] SOC =  45.0% */
    3.75841f, /* [10] SOC =  50.0% */
    3.79917f, /* [11] SOC =  55.0% */
    3.83379f, /* [12] SOC =  60.0% */
    3.86548f, /* [13] SOC =  65.0% */
    3.92249f, /* [14] SOC =  70.0% */
    3.98021f, /* [15] SOC =  75.0% */
    4.03295f, /* [16] SOC =  80.0% */
    4.06937f, /* [17] SOC =  85.0% */
    4.08566f, /* [18] SOC =  90.0% */
    4.10907f, /* [19] SOC =  95.0% */
    4.18380f  /* [20] SOC = 100.0% */
};

/* ========================================================================== */
/* Public API Functions                                                       */
/* ========================================================================== */

float nmc_ocv_from_soc(float soc) {
    if (soc <= 0.0f) {
        return nmc_ocv_101_table[0];
    }
    if (soc >= 1.0f) {
        return nmc_ocv_101_table[NMC_OCV_LUT_SIZE_101 - 1U];
    }

    /* Index calculation for 101 points (grid spacing = 0.01) */
    float index_f = soc * 100.0f;
    uint32_t idx = (uint32_t)index_f;
    if (idx >= (NMC_OCV_LUT_SIZE_101 - 1U)) {
        return nmc_ocv_101_table[NMC_OCV_LUT_SIZE_101 - 1U];
    }

    float frac = index_f - (float)idx;
    float v_low = nmc_ocv_101_table[idx];
    float v_high = nmc_ocv_101_table[idx + 1U];

    return v_low + frac * (v_high - v_low);
}

float nmc_docv_from_soc(float soc) {
    if (soc < 0.0f) {
        soc = 0.0f;
    } else if (soc > 1.0f) {
        soc = 1.0f;
    }

    /* Local derivative using adjacent grid points */
    float index_f = soc * 100.0f;
    uint32_t idx = (uint32_t)index_f;
    
    if (idx >= (NMC_OCV_LUT_SIZE_101 - 1U)) {
        idx = NMC_OCV_LUT_SIZE_101 - 2U;
    }

    float delta_v = nmc_ocv_101_table[idx + 1U] - nmc_ocv_101_table[idx];
    /* Grid spacing delta_soc = 0.01 */
    float docv_dsoc = delta_v / 0.01f;

    /* Safeguard against negative or near-zero slopes in flat NMC regions */
    if (docv_dsoc < 0.05f) {
        docv_dsoc = 0.05f;
    }

    return docv_dsoc;
}

float nmc_soc_from_ocv(float ocv_voltage) {
    if (ocv_voltage <= nmc_ocv_101_table[0]) {
        return 0.0f;
    }
    if (ocv_voltage >= nmc_ocv_101_table[NMC_OCV_LUT_SIZE_101 - 1U]) {
        return 1.0f;
    }

    /* Binary search for bounding interval */
    uint32_t low = 0U;
    uint32_t high = NMC_OCV_LUT_SIZE_101 - 1U;

    while ((high - low) > 1U) {
        uint32_t mid = low + ((high - low) >> 1U);
        if (nmc_ocv_101_table[mid] <= ocv_voltage) {
            low = mid;
        } else {
            high = mid;
        }
    }

    float v_low = nmc_ocv_101_table[low];
    float v_high = nmc_ocv_101_table[high];
    float delta = v_high - v_low;

    if (delta < 1e-6f) {
        return (float)low / 100.0f;
    }

    float frac = (ocv_voltage - v_low) / delta;
    float soc = ((float)low + frac) / 100.0f;

    if (soc < 0.0f) {
        soc = 0.0f;
    } else if (soc > 1.0f) {
        soc = 1.0f;
    }

    return soc;
}

float nmc_pack_ocv_from_soc(float soc) {
    /* 20 Series Cells */
    return 20.0f * nmc_ocv_from_soc(soc);
}

float nmc_pack_soc_from_ocv(float pack_voltage) {
    /* Average cell voltage */
    float cell_v = pack_voltage / 20.0f;
    return nmc_soc_from_ocv(cell_v);
}

const float* nmc_ocv_get_table_101(void) {
    return nmc_ocv_101_table;
}

const float* nmc_ocv_get_table_21(void) {
    return nmc_ocv_21_table;
}
