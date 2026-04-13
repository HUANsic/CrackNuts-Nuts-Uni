#include "CrackNuts-NutsLogger.h"
/*
    This file implements the logging functionality for the CrackNuts-Nuts library.
    It provides a simple interface for logging messages, which can be used for debugging and monitoring purposes.
    The logging mechanism can be customized to suit different platforms and requirements.
*/

static uint8_t log_read_idx = 0, log_write_idx = 0;
static uint32_t log_buffer[256]; // Circular buffer for logs

void Nut_Log(Nut_Event_e this_event, NutStatus_e new_status, Nut_State_e next_state, NutInterface_e new_interface)
{
    if (log_write_idx + 1 == log_read_idx)
    {
        // Buffer is full, overwrite the oldest entry
        log_read_idx++;
    }
    // Store the log entry
    log_buffer[log_write_idx++] = ((uint32_t)this_event << 24) | ((uint32_t)new_status << 16) | ((uint32_t)next_state << 8) | (uint32_t)new_interface;
}

uint8_t Nut_Log_GetCount(void)
{
    return log_write_idx - log_read_idx;
}

uint32_t Nut_Log_Read(void)
{
    if (log_read_idx == log_write_idx)
    {
        // Buffer is empty
        return 0;
    }
    else
    {
        // Read the next log entry
        return log_buffer[log_read_idx++];
    }
}
