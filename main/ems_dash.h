#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create all Clavda dashboard widgets and register control callbacks.
 *        Must be called from the same task that calls clavda_loop() (app_main).
 */
void ems_dash_init(void);

/**
 * @brief Push latest meter, battery, and relay states to the Clavda dashboard.
 *        Must be called from the same task that calls clavda_loop() (app_main).
 */
void ems_dash_update(void);

#ifdef __cplusplus
}
#endif
