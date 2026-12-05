#ifndef __CONTROL_H__
#define __CONTROL_H__

typedef struct {
    uint32_t tick;
    uint32_t bigind;
    int32_t hall_speed;
    uint16_t curr_1;
    uint16_t curr_2;
    uint16_t amp;

    uint8_t ready;
} logdata_t;

extern volatile logdata_t logdata;

void CONTROL_Initialize();

#endif /*__CONTROL_H__*/