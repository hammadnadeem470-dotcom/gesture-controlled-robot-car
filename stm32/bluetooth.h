#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include <stdint.h>

typedef enum
{
    BT_RX_NONE,
    BT_RX_BYTE,
    BT_RX_ERROR
} BluetoothRxStatus;

void Bluetooth_Init(void);
BluetoothRxStatus Bluetooth_Read(uint8_t *byte);

#endif
