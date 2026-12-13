#ifndef PAQUET_H
#define PAQUET_H

#include <stdint.h>

#define PKT_MAGIC   0xA5
#define PKT_VERSION 1

#pragma pack(push, 1)

typedef struct {
    uint8_t magic;
    uint8_t version;
    uint8_t nodeId;
    uint8_t seq;
    uint8_t alarmFlags;
    uint8_t nodeStatus;
    uint16_t lostCan;
    int16_t i_avg;
    int16_t i_min;
    int16_t i_max;
    uint16_t v_avg;
    uint16_t v_min;
    uint16_t v_max;
    int16_t t_avg;
    int16_t t_min;
    int16_t t_max;
} Paquet;

#pragma pack(pop)

static_assert(sizeof(Paquet) == 26, "Packet size error");

#endif
