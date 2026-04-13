#include "CrackNuts-Types.h"

void Nut_Log(Nut_Event_e this_event, NutStatus_e new_status, Nut_State_e next_state, NutInterface_e new_interface);

uint8_t Nut_Log_GetCount(void);

uint32_t Nut_Log_Read(void);
