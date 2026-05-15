#ifndef CAN_RING_H
#define CAN_RING_H

#include <stdint.h>
#include "MyCAN.h"

#ifdef __cplusplus
extern "C" {
#endif

void CAN_Ring_Init(void);
void CAN_Ring_Push_FromISR(const CAN_Rx_Msg *msg);
void CAN_Rx_Process_from_Ring(void);

#ifdef __cplusplus
}
#endif

#endif
