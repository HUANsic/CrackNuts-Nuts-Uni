#ifndef __CRACKNUTS_NUTS_TYPES_H__
#define __CRACKNUTS_NUTS_TYPES_H__

#include <stdint.h>

typedef enum
{
    // 0x00 -> OK
    NUT_OK = 0,
    // 0x01~0x7F -> Warning
    NUT_WARNING_UNKNOWN = 0x01,
    NUT_WARNING_CMD_UNKNOWN = 0x70,
    NUT_WARNING_CMD_RESULT_NOT_OK = 0x71,
    // 0x80 -> Critical Warning
    NUT_WARNING_CRITICAL = 0x80,
    // 0x81~0xFF -> Error
    NUT_ERROR_UNKNOWN = 0x81,
    NUT_ERROR_HEADER_TOO_LONG = 0x82,
    NUT_ERROR_HEADER_TOO_SHORT = 0x83,
    NUT_ERROR_PAYLOAD_TOO_LONG = 0x84,
    NUT_ERROR_PAYLOAD_TOO_SHORT = 0x85,
    NUT_ERROR_OUTPUT_TOO_LONG = 0x86,
    NUT_ERROR_IF_CONFLICT = 0x87,
    NUT_ERROR_IF_INTERNAL_ERROR = 0x88,
    NUT_ERROR_RX_BUFFER_TOO_SMALL = 0x89,
    NUT_ERROR_TX_BUFFER_TOO_SMALL = 0x8A,
    NUT_ERROR_TIMEOUT_ENABLE_FAILED = 0xA1,
    NUT_ERROR_TIMEOUT_DISABLE_FAILED = 0xA2,
    NUT_ERROR_CMD_UNKNOWN = 0xF0,
    NUT_ERROR_INVALID_STATE = 0xF1,
    NUT_ERROR_TIMEOUT = 0xFF
} NutStatus_e;

typedef enum
{
    NUT_IF_NONE = 0,
    NUT_IF_UART = 1,
    NUT_IF_SPI = 2,
    NUT_IF_I2C = 3,
    NUT_IF_CAN = 4,
} NutInterface_e;

typedef enum
{
    STATE_IDLE = 0x00,
    STATE_RX_HEADER = 0x01,
    STATE_RX_PENDING_PAYLOAD = 0x02,
    STATE_RX_PAYLOAD = 0x03,
    STATE_TX_PENDING_HEADER = 0x04,
    STATE_TX_HEADER = 0x05,
    STATE_TX_PENDING_PAYLOAD = 0x06,
    STATE_TX_PAYLOAD = 0x07,
    STATE_ERROR = 0xFF
} Nut_State_e;

typedef enum
{
    EVENT_NONE = 0,
    EVENT_RECEIVED_BYTE = 1,         // when a byte is received from the interface
    EVENT_TRANSACTION_BEGIN = 2,     // when the interface detects the start of a new transaction (e.g., the Cracker starts sending the header or starts reading the response header)
    EVENT_TRANSACTION_COMPLETE = 3,  // when the interface has finished a transaction (e.g., the Cracker has finished sending the payload or has finished reading the response header)
    EVENT_RECEPTION_BEGIN = 4,       // when the interface detects the start of a new reading transaction (e.g., the Cracker starts sending the header)
    EVENT_RECEPTION_COMPLETE = 5,    // when the interface has finished a reading transaction
    EVENT_TRANSMISSION_BEGIN = 6,    // when the interface detects the start of a new writing transaction (e.g., the Cracker reads the response header)
    EVENT_TRANSMISSION_COMPLETE = 7, // when the interface has finished a writing transaction
    EVENT_TIMEOUT,                   // when a timeout occurs during communication
    EVENT_IF_CONFLICT,               // when an interface starts transactioni while another interface is still in transaction

} Nut_Event_e;

typedef NutStatus_e (*CmdFunction_t)(uint8_t *input_data_ptr, uint32_t input_data_length, uint8_t *output_buffer_ptr, uint32_t *output_length, uint32_t output_buffer_MAX_size);

typedef struct
{
    uint16_t command;
    uint16_t reserved;
    CmdFunction_t function;
} NutAction_t;

#endif /* __CRACKNUTS_NUTS_TYPES_H__ */