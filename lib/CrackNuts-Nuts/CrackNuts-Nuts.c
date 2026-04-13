#include "CrackNuts-Nuts.h"
#include "HW_Config.h"
#include <string.h>

#include "CrackNuts-NutsLogger.h"

/*
    This file handles the processing of incoming packages from the CrackNuts-Nuts device.
    It implements a state machine to manage the different stages of package processing,
        including reading the header and payload of each package.
    The state machine ensures that the data is processed correctly and efficiently,
        allowing for smooth communication with the device.
*/

/*
Cracker -> Nut:
    ┌───────────────────┬───────┐
    │---Request Header--│-------│
    │Command│ RFU│Length│PayLoad│
    │-------------------│-------│
    │  2B   │ 2B │  4B  │$Length│
    └───────┴────┴──────┴───────┘

Nut -> Cracker:
    ┌───────────────────┬───────┐
    │--Response Header--│-------│
    │ Status │  Length  │PayLoad│
    │-------------------│-------│
    │   2B   │    4B    │$Length│
    └────────┴──────────┴───────┘
*/

/*
    Note that this version of Nut library requries Cracker to end transmission between header and payload.
    For example:

Cracker -> Nut:
    ┌───────────────────┐  ┌───────┐
    │---Request Header--│  │-------│
    │Command│ RFU│Length│  │PayLoad│
    │-------------------│  │-------│
    │  2B   │ 2B │  4B  │  │$Length│
    └───────┴────┴──────┘  └───────┘

Nut -> Cracker:
    ┌───────────────────┐  ┌───────┐
    │--Response Header--│  │-------│
    │ Status │  Length  │  │PayLoad│
    │-------------------│  │-------│
    │   2B   │    4B    │  │$Length│
    └────────┴──────────┘  └───────┘
*/

/* Internal functions */
NutStatus_e Nut_DecodeHeader();
// State machine
static NutStatus_e current_status;
static Nut_State_e current_state;
static NutInterface_e current_interface;
// Buffers
static const uint32_t NUT_BUFFER_SIZE = 256;
__attribute__((aligned(4))) static uint8_t rx_buffer[NUT_BUFFER_SIZE + 4]; // +4 to prevent potential overflow when receiving 4 bytes of payload length in header
__attribute__((aligned(4))) static uint8_t tx_buffer[NUT_BUFFER_SIZE];
__attribute__((aligned(4))) static uint8_t input_buffer[NUT_BUFFER_SIZE];
__attribute__((aligned(4))) static uint8_t output_buffer[NUT_BUFFER_SIZE];
static uint8_t tx_header[6];
static uint32_t rx_index;
static uint32_t tx_index;
// Command processing
static CmdFunction_t cmd_program;
static uint32_t input_length;
static uint32_t output_length;
static NutStatus_e cmdStatus;
// timeout control
static const uint16_t TIMEOUT_THRESHOLD_DEFAULT = 1000; // timeout after 1000ms (1 second)
static uint16_t timeout_counter;
static uint8_t timeout_enabled;

static NutStatus_e Nut_UpdateState(Nut_Event_e event)
{
    switch (current_state)
    {
    case STATE_IDLE:
        // Wait for incoming data
        if (event == EVENT_RECEPTION_BEGIN)
        {
            current_status = Nut_TimerIT_Enable();
            if (current_status > NUT_WARNING_CRITICAL)
            {
                current_state = STATE_ERROR;
            }
            else
            {
                current_status = Nut_TimerIT_Enable();
                if (current_status > NUT_WARNING_CRITICAL)
                {
                    current_state = STATE_ERROR;
                }
                else
                {
                    timeout_enabled = 1;
                    timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                    rx_index = 0; // reset index for header reception
                    current_state = STATE_RX_HEADER;
                }
            }
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_RX_HEADER:
        // Process received header
        if (event == EVENT_RECEIVED_BYTE)
        {
            if (rx_index > 8)
            {
                current_status = NUT_ERROR_HEADER_TOO_LONG;
                current_state = STATE_ERROR;
            }
            else
            {
                // reset timeout for each received byte
                current_status = NUT_OK;
                timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
            }
        }
        else if (event == EVENT_RECEPTION_COMPLETE)
        {
            if (rx_index < 8)
            {
                current_status = NUT_ERROR_HEADER_TOO_SHORT;
                current_state = STATE_ERROR;
            }
            else if (rx_index > 8)
            {
                current_status = NUT_ERROR_HEADER_TOO_LONG; // should never happen
                current_state = STATE_ERROR;
            }
            else // rx_index == 8, header reception complete, decode the header to get command and payload length
            {
                current_status = Nut_DecodeHeader();
                if (current_status > NUT_WARNING_CRITICAL)
                {
                    current_state = STATE_ERROR;
                }
                else
                {
                    timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                    current_state = STATE_RX_PENDING_PAYLOAD;
                }
            }
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_RX_PENDING_PAYLOAD:
        // Wait for payload reception to begin
        if (event == EVENT_RECEPTION_BEGIN)
        {
            rx_index = 0; // reset index for payload reception
            current_status = NUT_OK;
            timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
            current_state = STATE_RX_PAYLOAD;
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_RX_PAYLOAD:
        // Process received payload
        if (event == EVENT_RECEIVED_BYTE)
        {
            if (rx_index > input_length)
            {
                current_status = NUT_ERROR_PAYLOAD_TOO_LONG;
                rx_index = 0; // prevent potential overflow in next reception
                current_state = STATE_ERROR;
            }
            else
            {
                // reset timeout for each received byte
                current_status = NUT_OK;
                timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
            }
        }
        else if (event == EVENT_RECEPTION_COMPLETE)
        {
            // Process the complete payload
            if (!cmd_program)
            {
                current_status = NUT_ERROR_CMD_UNKNOWN;
                current_state = STATE_ERROR;
            }
            if (rx_index < input_length)
            {
                current_status = NUT_ERROR_PAYLOAD_TOO_SHORT;
                current_state = STATE_ERROR;
            }
            else if (rx_index > input_length)
            {
                current_status = NUT_ERROR_PAYLOAD_TOO_LONG; // should never happen
                rx_index = 0;                                // prevent potential overflow in next reception
                current_state = STATE_ERROR;
            }
            else
            {
                memcpy(input_buffer, rx_buffer, input_length); // copy received payload to input buffer
                rx_index = 0;                                  // reset index for next reception
                cmdStatus = cmd_program(input_buffer, input_length, output_buffer, &output_length, sizeof(output_buffer));
                if (output_length > NUT_BUFFER_SIZE)
                {
                    current_status = NUT_ERROR_OUTPUT_TOO_LONG;
                    current_state = STATE_ERROR;
                }
                else
                {
                    if (cmdStatus != NUT_OK)
                    {
                        current_status = NUT_WARNING_CMD_RESULT_NOT_OK;
                    }
                    else
                    {
                        current_status = NUT_OK;
                    }
                    timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                    current_state = STATE_TX_PENDING_HEADER;
                }
            }
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_TX_PENDING_HEADER:
        // Wait for a "read" from the Cracker to start transmitting the response header
        if (event == EVENT_TRANSMISSION_BEGIN)
        {
            tx_index = 0; // reset index for header transmission
            if (cmdStatus == NUT_OK)
                tx_header[0] = NUT_OK; // Status OK
            else if (cmdStatus < NUT_WARNING_CRITICAL)
                tx_header[0] = NUT_WARNING_UNKNOWN; // Warning
            else if (cmdStatus < NUT_ERROR_UNKNOWN)
                tx_header[0] = NUT_WARNING_CRITICAL; // Critical Warning
            else
                tx_header[0] = NUT_ERROR_UNKNOWN;
            tx_header[1] = cmdStatus;                    // Detailed status code
            tx_header[2] = (output_length >> 24) & 0xFF; // Length (4 bytes)
            tx_header[3] = (output_length >> 16) & 0xFF;
            tx_header[4] = (output_length >> 8) & 0xFF;
            tx_header[5] = output_length & 0xFF;
            // Send the response header in interrupt mode
            current_status = Nut_HW_Transmit_IT(current_interface, tx_header, 6);
            if (current_status > NUT_WARNING_CRITICAL)
            {
                current_state = STATE_ERROR;
            }
            else
            {
                timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                current_state = STATE_TX_HEADER;
            }
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_TX_HEADER:
        // Wait for the Cracker to finish reading the response header
        if (event == EVENT_TRANSMISSION_COMPLETE)
        {
            if (output_length > 0)
            {
                current_status = NUT_OK;
                timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                current_state = STATE_TX_PENDING_PAYLOAD;
            }
            else
            {
                timeout_enabled = 0; // Disable timeout after transmission is complete
                current_status = Nut_TimerIT_Disable();
                if (current_status > NUT_WARNING_CRITICAL)
                {
                    current_state = STATE_ERROR;
                }
                else
                {
                    current_interface = NUT_IF_NONE;
                    current_state = STATE_IDLE; // No payload to send, go back to idle
                }
            }
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_TX_PENDING_PAYLOAD:
        // Wait for the Cracker to start reading the response payload
        if (event == EVENT_TRANSMISSION_BEGIN)
        {
            memcpy(tx_buffer, output_buffer, output_length);                                  // copy output buffer to tx buffer for transmission
            current_status = Nut_HW_Transmit_IT(current_interface, tx_buffer, output_length); // Send the response payload in interrupt mode
            if (current_status > NUT_WARNING_CRITICAL)
            {
                current_state = STATE_ERROR;
            }
            else
            {
                timeout_counter = TIMEOUT_THRESHOLD_DEFAULT;
                tx_index = 0; // reset index for payload transmission
                current_state = STATE_TX_PAYLOAD;
            }
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_TX_PAYLOAD:
        // Wait for the Cracker to finish reading the response payload
        if (event == EVENT_TRANSMISSION_COMPLETE)
        {
            timeout_enabled = 0; // Disable timeout after transmission is complete
            current_status = Nut_TimerIT_Disable();
            if (current_status > NUT_WARNING_CRITICAL)
            {
                current_state = STATE_ERROR;
            }
            else
            {
                current_interface = NUT_IF_NONE;
                current_state = STATE_IDLE; // Go back to idle after transmission is complete
            }
        }
        else if (event == EVENT_TIMEOUT)
        {
            current_status = NUT_ERROR_TIMEOUT;
            current_state = STATE_ERROR;
        }
        else
        {
            // if any other event occurs during header transmission, consider it as unknown error
            current_status = NUT_ERROR_UNKNOWN;
            current_state = STATE_ERROR;
        }
        break;
    case STATE_ERROR:
        // Reset to idle after handling the error
        if (event == EVENT_RECEPTION_COMPLETE || event == EVENT_TRANSMISSION_COMPLETE || event == EVENT_TRANSACTION_COMPLETE)
        {
            // Command processing
            cmd_program = NULL;
            input_length = 0;
            output_length = 0;
            cmdStatus = NUT_OK;
            // Abort any ongoing transmission
            Nut_HW_Tx_Abort(current_interface);
            // Timeout control
            timeout_counter = 0;
            timeout_enabled = 0;
            current_status = Nut_TimerIT_Disable();
            if (current_status > NUT_WARNING_CRITICAL)
            {
                // something went wrong even in error state, maybe we can only reset the device in this case, but for now just stay in error state
                current_state = STATE_ERROR;
            }
            else
            {
                // Reset variables and state
                current_interface = NUT_IF_NONE;
                rx_index = 0;
                tx_index = 0;
                current_state = STATE_IDLE; // Go back to idle after transmission is complete
            }
        }
        break;
    default:
        current_status = NUT_ERROR_INVALID_STATE;
        current_state = STATE_ERROR;
        break;
    }
    return current_status;
}

/* Command */
extern NutAction_t command_list[];
extern uint16_t command_count;

static NutStatus_e Nut_DecodeHeader()
{
    NutStatus_e status = NUT_OK;
    uint32_t length;
    uint8_t i;
    uint16_t command, reserved;
    /* Decode the header */
    command = (rx_buffer[0] << 8) | rx_buffer[1];
    reserved = (rx_buffer[2] << 8) | rx_buffer[3];
    length = (rx_buffer[4] << 24) | (rx_buffer[5] << 16) | (rx_buffer[6] << 8) | rx_buffer[7];
    /* Parse command */
    cmd_program = 0;
    for (i = 0; i < command_count; i++)
    {
        if (command_list[i].command == command)
        {
            cmd_program = command_list[i].function;
            break;
        }
    }
    /* If the command is not found, then continue to receive the payload if possible */
    if (!cmd_program)
    {
        status = NUT_WARNING_CMD_UNKNOWN;
    }
    if (length > NUT_BUFFER_SIZE)
    {
        status = NUT_ERROR_RX_BUFFER_TOO_SMALL;
    }
    else
    {
        input_length = length;
    }
    return status;
}

/* Communication-related declarations */
NutStatus_e Nut_Init(void)
{
    NutStatus_e status = NUT_OK;
    status = Nut_HW_Init();
    if (status != NUT_OK)
    {
        return status;
    }
    // Initialize state machine
    current_status = NUT_OK;
    current_state = STATE_IDLE;
    current_interface = NUT_IF_NONE;
    rx_index = 0;
    tx_index = 0;
    // Command processing
    cmd_program = NULL;
    input_length = 0;
    output_length = 0;
    cmdStatus = NUT_OK;
    // Timeout control
    timeout_counter = 0;
    timeout_enabled = 0;
    return status;
}

NutStatus_e Nut_HW_Rx_Start(NutInterface_e interface)
{
    NutStatus_e status = NUT_OK;
    if (current_interface != NUT_IF_NONE)
    {
        // if another interface is still in transaction, return conflict error
        status = NUT_ERROR_IF_CONFLICT;
    }
    else
    {
        // otherwise, start reception on the specified interface
        current_interface = interface;
        status = Nut_UpdateState(EVENT_RECEPTION_BEGIN);
    }
    return status;
}

NutStatus_e Nut_HW_Rx_Cplt(NutInterface_e interface)
{
    NutStatus_e status = NUT_OK;
    if (current_interface != interface)
    {
        // if the completed interface is not the current interface, return conflict error
        status = NUT_ERROR_IF_CONFLICT;
    }
    else
    {
        // otherwise, complete reception on the specified interface
        status = Nut_UpdateState(EVENT_RECEPTION_COMPLETE);
        // current_interface = NUT_IF_NONE; // reset current interface after reception is complete
        // no, reset interface when the entire transaction is complete, which is when the response payload transmission is complete
    }
    return status;
}
NutStatus_e Nut_HW_Received(NutInterface_e interface, uint8_t *data, uint32_t length)
{
    NutStatus_e status = NUT_OK;
    if (current_interface != interface)
    {
        // if the received interface is not the current interface, return conflict error
        status = NUT_ERROR_IF_CONFLICT;
    }
    else
    {
        // otherwise, process the received data
        uint8_t i;
        for (i = 0; i < length; i++)
        {
            rx_buffer[rx_index++] = data[i];
            status = Nut_UpdateState(EVENT_RECEIVED_BYTE);
        }
    }
    return status;
}
NutStatus_e Nut_Tick(void)
{
    // used for handling timeouts, should be called periodically (e.g., every 1ms)
    NutStatus_e status = NUT_OK;
    if (timeout_enabled)
    {
        if (timeout_counter > 0)
        {
            timeout_counter--;
        }
        else
        {
            // Timeout occurred
            status = Nut_UpdateState(EVENT_TIMEOUT);
        }
    }
    return status;
}
NutStatus_e Nut_HW_Tx_Complete(NutInterface_e interface)
{
    if (current_interface != interface)
    {
        // if the completed interface is not the current interface, return conflict error
        return NUT_ERROR_IF_CONFLICT;
    }
    else
    {
        // otherwise, complete transmission on the specified interface
        NutStatus_e status = Nut_UpdateState(EVENT_TRANSMISSION_COMPLETE);
        return status;
    }
}

/* GPIO-related definitions */
NutStatus_e Nut_LED(uint8_t state)
{
    return Nut_HW_GPIO_Set(NUT_LED_PORT, NUT_LED_PIN, state);
}
uint8_t Nut_UserKey_Get(void)
{
    return Nut_HW_GPIO_Get(NUT_IO_USER_PORT, NUT_IO_USER_PIN);
}
uint8_t Nut_Cfg_Get(void)
{
    uint8_t cfg = 0;
    cfg |= Nut_HW_GPIO_Get(NUT_IO1_PORT, NUT_IO1_PIN) << 0;
    cfg |= Nut_HW_GPIO_Get(NUT_IO2_PORT, NUT_IO2_PIN) << 1;
    cfg |= Nut_HW_GPIO_Get(NUT_IO3_PORT, NUT_IO3_PIN) << 2;
    return cfg;
}
NutStatus_e Nut_IO_Set(uint8_t gp, uint8_t state)
{
    gp %= 3; // Only support IO1, IO2, IO3
    if (gp == 1)
        return Nut_HW_GPIO_Set(NUT_IO1_PORT, NUT_IO1_PIN, state);
    else if (gp == 2)
        return Nut_HW_GPIO_Set(NUT_IO2_PORT, NUT_IO2_PIN, state);
    else
        return Nut_HW_GPIO_Set(NUT_IO3_PORT, NUT_IO3_PIN, state);
}
uint8_t Nut_IO_Get(uint8_t gp)
{
    gp %= 3; // Only support IO1, IO2, IO3
    if (gp == 1)
        return Nut_HW_GPIO_Get(NUT_IO1_PORT, NUT_IO1_PIN);
    else if (gp == 2)
        return Nut_HW_GPIO_Get(NUT_IO2_PORT, NUT_IO2_PIN);
    else
        return Nut_HW_GPIO_Get(NUT_IO3_PORT, NUT_IO3_PIN);
}
