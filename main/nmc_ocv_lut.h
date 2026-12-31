/**
 * @file nmc_ocv_lut.h
 * @brief Open Circuit Voltage (OCV) vs State of Charge (SOC) Look-Up Tables
 *
 * Derived from empirical GITT characterization of 3.80 Ah NMC single cell.
 * Provides high-speed linear interpolation, analytical derivatives, and
 * inverse OCV->SOC lookup for resting state initialization.
 */

#ifndef NMC_OCV_LUT_H
#define NMC_OCV_LUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define NMC_OCV_LUT_SIZE_101  (101U) /**< 0% to 100% in 1.0% steps */
#define NMC_OCV_LUT_SIZE_21   (21U)  /**< 0% to 100% in 5.0% steps */

/**
 * @brief Get single-cell Open Circuit Voltage (OCV) from State of Charge (SOC).
 *
 * Performs fast piecewise-linear interpolation on the 101-point characterization curve.
 * Input is automatically clamped to [0.0, 1.0].
 *
 * @param soc State of Charge as a fraction [0.0 to 1.0] (0% to 100%).
 * @return float Equilibrium Open Circuit Voltage in Volts (e.g. 2.80V to 4.1838V).
 */
float nmc_ocv_from_soc(float soc);

/**
 * @brief Get derivative of OCV with respect to SOC: d(OCV)/d(SOC).
 *
 * Used to compute the observation matrix Jacobian H = [d(OCV)/d(SOC), 1.0]
 * in the Extended Kalman Filter measurement update step.
 *
 * @param soc State of Charge as a fraction [0.0 to 1.0].
 * @return float Derivative d(OCV)/d(SOC) in Volts per unit SOC (V/1).
 */
float nmc_docv_from_soc(float soc);

/**
 * @brief Inverse lookup: Estimate State of Charge (SOC) from a rested OCV reading.
 *
 * Used at BMS boot / power-on to establish initial SOC without prior history,
 * provided the cell has rested (current == 0 for >= 60 seconds).
 *
 * @param ocv_voltage Measured cell terminal voltage at rest in Volts.
 * @return float Estimated SOC as a fraction [0.0 to 1.0].
 */
float nmc_soc_from_ocv(float ocv_voltage);

/**
 * @brief Get 20S Pack OCV from SOC.
 *
 * @param soc Pack SOC as a fraction [0.0 to 1.0].
 * @return float Expected 20S pack open circuit voltage in Volts (e.g. 56.0V to 83.68V).
 */
float nmc_pack_ocv_from_soc(float soc);

/**
 * @brief Inverse lookup for full 20S pack: Estimate SOC from rested pack voltage.
 *
 * @param pack_voltage Total measured pack voltage at rest in Volts.
 * @return float Estimated pack SOC as a fraction [0.0 to 1.0].
 */
float nmc_pack_soc_from_ocv(float pack_voltage);

/**
 * @brief Access raw 101-point OCV table pointer.
 */
const float* nmc_ocv_get_table_101(void);

/**
 * @brief Access raw 21-point OCV table pointer.
 */
const float* nmc_ocv_get_table_21(void);

#ifdef __cplusplus
}
#endif

#endif /* NMC_OCV_LUT_H */
