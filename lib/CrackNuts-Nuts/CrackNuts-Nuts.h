#ifndef __CRACKNUTS_NUTS_H__
#define __CRACKNUTS_NUTS_H__

#include "CrackNuts-Types.h"

/* Commonly used definitions and declarations */

/* Communication-related declarations - Should be defined based on device hardware configuration */
NutStatus_e Nut_HW_Init(void);
NutStatus_e Nut_HW_Transmit_IT(NutInterface_e interface, uint8_t *data, uint32_t length);
void Nut_HW_Tx_Abort(NutInterface_e interface);

/* GPIO-related declarations - Should be defined based on device hardware configuration */
NutStatus_e Nut_HW_GPIO_Set(void *gpio, uint8_t pin, uint8_t state);
uint8_t Nut_HW_GPIO_Get(void *gpio, uint8_t pin);

/* Timeout-related declarations - Should be defined based on device hardware configuration */
NutStatus_e Nut_TimerIT_Enable(void);
NutStatus_e Nut_TimerIT_Disable(void);

/* Communication-related declarations - Already defined in CrackNuts-Nuts.c */
NutStatus_e Nut_Init(void);
NutStatus_e Nut_HW_Rx_Start(NutInterface_e interface);
NutStatus_e Nut_HW_Rx_Cplt(NutInterface_e interface);
NutStatus_e Nut_HW_Received(NutInterface_e interface, uint8_t *data, uint32_t length);
NutStatus_e Nut_HW_Tx_Complete(NutInterface_e interface);

/* GPIO-related declarations - Already defined in CrackNuts-Nuts.c */
NutStatus_e Nut_LED(uint8_t state);
NutStatus_e Nut_Trigger_Set(void);
uint8_t Nut_UserKey_Get(void);
uint8_t Nut_Cfg_Get(void);
NutStatus_e Nut_IO_Set(uint8_t gp, uint8_t state);
uint8_t Nut_IO_Get(uint8_t gp);

/* Timeout-related declarations - Already defined in CrackNuts-Nuts.c */
NutStatus_e Nut_Tick(void);

#endif /* __CRACKNUTS_NUTS_H__ */