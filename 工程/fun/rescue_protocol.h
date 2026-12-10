#ifndef RESCUE_PROTOCOL_H
#define RESCUE_PROTOCOL_H
#include <stdint.h>

/* V2 command: AA 55 02 0C seq motion ttlLE16 claw camera CRC16-CCITT-LE.
   All actuator targets are one transaction. Logs and legacy single bytes
   cannot command the car. Motion leases are limited to 20..500 ms. */
#define RESCUE_CMD_SIZE 12
#define RESCUE_REPORT_SIZE 32
typedef struct {
    uint8_t seq, motion, claw, camera;
    uint16_t ttl;
} RescueCommand;
typedef struct { uint8_t data[RESCUE_CMD_SIZE], used; } RescueParser;

static uint16_t Rescue_CRC(const uint8_t *p, unsigned int n)
{
    uint16_t crc = 0xFFFF;
    unsigned int i;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static int Rescue_Parse(RescueParser *p, uint8_t value, RescueCommand *cmd)
{
    uint16_t crc, ttl;
    unsigned int i;
    p->data[p->used++] = value;
    while (p->used && (p->data[0] != 0xAA ||
           (p->used > 1 && p->data[1] != 0x55))) {
        for (i = 1; i < p->used; i++) p->data[i-1] = p->data[i];
        p->used--;
    }
    if (p->used < RESCUE_CMD_SIZE) return 0;
    crc = Rescue_CRC(p->data, 10);
    ttl = (uint16_t)(p->data[6] | ((uint16_t)p->data[7] << 8));
    if (p->data[2] == 2 && p->data[3] == RESCUE_CMD_SIZE &&
        p->data[10] == (uint8_t)crc && p->data[11] == (uint8_t)(crc >> 8) &&
        ((p->data[5] >= '0' && p->data[5] <= '5') || p->data[5] == '8' || p->data[5] == '9') &&
        (p->data[8] == '6' || p->data[8] == '7') &&
        (p->data[9] == 'b' || p->data[9] == 'c') && ttl >= 20 && ttl <= 500) {
        cmd->seq = p->data[4]; cmd->motion = p->data[5]; cmd->ttl = ttl;
        cmd->claw = p->data[8]; cmd->camera = p->data[9];
        p->used = 0;
        return 1;
    }
    /* Bad frame: retain potential embedded header for resynchronization. */
    for (i = 1; i < RESCUE_CMD_SIZE; i++) p->data[i-1] = p->data[i];
    p->used = RESCUE_CMD_SIZE-1;
    return 0;
}
#endif
