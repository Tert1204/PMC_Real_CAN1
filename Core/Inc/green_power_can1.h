#ifndef GREEN_POWER_CAN1_H
#define GREEN_POWER_CAN1_H
#include <stdint.h>
#include <stdbool.h>

#define GP_MODULE_ADDRESS_MAX 127U
#define GP_LOCAL_GROUP_COUNT 4U
#define GP_GROUP_REQUEST_ID 0x02200000UL
#define GP_GROUP_NUMBER_SHIFT 4U

typedef struct {
    uint32_t voltage_mV;
    uint32_t current_mA;
    uint32_t voltageReference_mV;
    uint32_t currentLimit_mA;
    uint32_t statusFlags;
    uint32_t faultFlags;
    int32_t temperature_mC;
    uint8_t moduleCount;
    uint8_t statusModuleCount;
    uint8_t voltageValid;
    uint8_t currentValid;
    uint8_t statusValid;
    uint8_t temperatureValid;
    uint8_t highVoltageMode; /* 1=1000 V, 2=500 V */
    uint8_t modeValid;
    uint8_t voltageReferenceValid;
    uint8_t currentLimitValid;
    uint8_t allModulesOff;
    uint8_t allModulesOn;
} GpGroupFeedback;
typedef struct {
    uint8_t payload[7][8]; /* V, I, status, temp, mode, Vref, Ilimit */
    uint32_t receivedAt[7];
    uint8_t seenMask;
} GpModuleRawFeedback;
typedef struct {
    uint32_t accepted, rejected, unknownCommand;
} GpCan1Diagnostics;
extern GpCan1Diagnostics gpCan1Diagnostics;

void GpCan1_Init(void);
/* Reserved hook: module-to-group discovery is intentionally not implemented yet. */
void GpCan1_SearchModules(void);
/* Build a group-level protocol frame. Type 2 is read; type 0 is write. */
bool GpCan1_EncodeGroupFrame(uint8_t group, uint8_t messageType,
                             uint8_t command, uint32_t value,
                             uint32_t *id, uint8_t data[8]);
bool GpCan1_Observe(uint32_t id, bool extended, bool remote,
                   uint8_t dlc, const uint8_t *data, uint32_t now);
void GpCan1_Tick(uint32_t now);
bool GpCan1_GetRaw(uint8_t module, uint8_t command, uint32_t now, uint8_t out[8]);
bool GpCan1_GetGroupFeedback(uint8_t group, uint32_t now, GpGroupFeedback *out);
/* True only while all four numbered groups provide fresh, fault-free telemetry. */
bool GpCan1_ControlReady(void);
#endif
