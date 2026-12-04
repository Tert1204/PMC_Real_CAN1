#include "green_power_can1.h"
#include <string.h>

/* Raw responses are retained per module; group address comes from Data[0]. */
static GpModuleRawFeedback modules[GP_MODULE_ADDRESS_MAX + 1U];
static uint8_t moduleGroup[GP_MODULE_ADDRESS_MAX + 1U];
static uint32_t lastTick;
GpCan1Diagnostics gpCan1Diagnostics;

static int fieldIndex(uint8_t command)
{
    switch (command) {
    case 0x00U: return 0;
    case 0x01U: return 1;
    case 0x08U: return 2;
    case 0x1EU: return 3;
    case 0x60U: return 4;
    case 0x02U: return 5;
    case 0x03U: return 6;
    default: return -1;
    }
}
static uint32_t expiryMs(unsigned field)
{
    return field == 3U ? 80000U : (field == 4U ? 30000U : 15000U);
}
void GpCan1_Init(void)
{
    memset(modules, 0, sizeof(modules));
    memset(moduleGroup, 0, sizeof(moduleGroup));
    memset(&gpCan1Diagnostics, 0, sizeof(gpCan1Diagnostics));
    lastTick = 0U;
}
void GpCan1_SearchModules(void)
{
    /* Intentionally empty. Existing group numbers are used as supplied; this
     * hook will later discover module addresses and map them to those groups. */
}
bool GpCan1_EncodeGroupFrame(uint8_t group, uint8_t messageType,
                             uint8_t command, uint32_t value,
                             uint32_t *id, uint8_t data[8])
{
    if (group == 0U || group > GP_LOCAL_GROUP_COUNT || id == 0 || data == 0 ||
        (messageType != 0U && messageType != 2U))
        return false;

    memset(data, 0, 8U);
    data[0] = (uint8_t)((group << GP_GROUP_NUMBER_SHIFT) | messageType);
    data[1] = command;
    data[4] = (uint8_t)(value >> 24U);
    data[5] = (uint8_t)(value >> 16U);
    data[6] = (uint8_t)(value >> 8U);
    data[7] = (uint8_t)value;
    *id = GP_GROUP_REQUEST_ID;
    return true;
}
bool GpCan1_Observe(uint32_t id, bool extended, bool remote,
                   uint8_t dlc, const uint8_t *data, uint32_t now)
{
    const uint8_t protocol = (uint8_t)((id >> 25U) & 7U);
    const uint8_t module = (uint8_t)((id >> 14U) & 0x7FU);
    const uint8_t group = (uint8_t)(data != 0 ? data[0] >> GP_GROUP_NUMBER_SHIFT : 0U);
    const uint8_t messageType = (uint8_t)(data != 0 ? data[0] & 0x0FU : 0xFFU);
    if (!extended || remote || dlc != 8U || data == 0 ||
        id > 0x1FFFFFFFU || protocol != 1U || module == 0U) {
        ++gpCan1Diagnostics.rejected;
        return false;
    }
    /* UUGreenPower byte 0 contains group/type nibbles; byte 1 is command type.
     * Decode only response message types, and retain the complete wire payload. */
    if (group == 0U || group > GP_LOCAL_GROUP_COUNT ||
        (messageType != 1U && messageType != 3U && messageType != 4U)) {
        ++gpCan1Diagnostics.rejected;
        return false;
    }
    const int field = fieldIndex(data[1]);
    if (field < 0) { ++gpCan1Diagnostics.unknownCommand; return false; }
    memcpy(modules[module].payload[field], data, 8U);
    modules[module].receivedAt[field] = now;
    modules[module].seenMask |= (uint8_t)(1U << field);
    moduleGroup[module] = group;
    ++gpCan1Diagnostics.accepted;
    return true;
}
void GpCan1_Tick(uint32_t now)
{
    lastTick = now;
    for (unsigned module = 1U; module <= GP_MODULE_ADDRESS_MAX; ++module)
        for (unsigned field = 0U; field < 7U; ++field)
            if ((modules[module].seenMask & (1U << field)) != 0U &&
                (uint32_t)(now - modules[module].receivedAt[field]) >= expiryMs(field))
                modules[module].seenMask &= (uint8_t)~(1U << field);
}
bool GpCan1_GetRaw(uint8_t module, uint8_t command, uint32_t now, uint8_t out[8])
{
    const int field = fieldIndex(command);
    if (module == 0U || module > GP_MODULE_ADDRESS_MAX || field < 0 || out == 0 ||
        (modules[module].seenMask & (1U << field)) == 0U ||
        (uint32_t)(now - modules[module].receivedAt[field]) >= expiryMs((unsigned)field))
        return false;
    memcpy(out, modules[module].payload[field], 8U);
    return true;
}
static uint32_t readU32BE(const uint8_t data[8])
{
    return ((uint32_t)data[4] << 24U) | ((uint32_t)data[5] << 16U) |
           ((uint32_t)data[6] << 8U) | (uint32_t)data[7];
}
bool GpCan1_GetGroupFeedback(uint8_t group, uint32_t now, GpGroupFeedback *out)
{
    if (group == 0U || group > GP_LOCAL_GROUP_COUNT || out == 0)
        return false;
    memset(out, 0, sizeof(*out));
    uint8_t offModules = 0U;
    uint8_t modeCount = 0U, refCount = 0U, limitCount = 0U;
    bool modeMismatch = false, refMismatch = false, limitMismatch = false;
    for (uint16_t module = 1U; module <= GP_MODULE_ADDRESS_MAX; ++module) {
        if (moduleGroup[module] != group)
            continue;
        const uint8_t mask = modules[module].seenMask;
        const bool freshVoltage = (mask & (1U << 0U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[0]) < expiryMs(0U);
        const bool freshCurrent = (mask & (1U << 1U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[1]) < expiryMs(1U);
        const bool freshStatus = (mask & (1U << 2U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[2]) < expiryMs(2U);
        const bool freshTemp = (mask & (1U << 3U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[3]) < expiryMs(3U);
        const bool freshMode = (mask & (1U << 4U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[4]) < expiryMs(4U);
        if (!freshVoltage && !freshCurrent && !freshStatus && !freshTemp && !freshMode)
            continue;
        if (out->moduleCount != UINT8_MAX)
            ++out->moduleCount;
        if (freshVoltage) {
            uint32_t value = readU32BE(modules[module].payload[0]);
            if (!out->voltageValid || value > out->voltage_mV)
                out->voltage_mV = value;
            out->voltageValid = 1U;
        }
        if (freshCurrent) {
            uint32_t value = readU32BE(modules[module].payload[1]);
            if (UINT32_MAX - out->current_mA < value)
                out->current_mA = UINT32_MAX;
            else
                out->current_mA += value;
            out->currentValid = 1U;
        }
        if (freshStatus) {
            const uint32_t flags = readU32BE(modules[module].payload[2]);
            out->statusFlags |= flags;
            if ((flags & (1UL << 25U)) != 0U) ++offModules;
            ++out->statusModuleCount;
            out->statusValid = 1U;
        }
        if (freshTemp) {
            out->temperature_mC = (int32_t)readU32BE(modules[module].payload[3]);
            out->temperatureValid = 1U;
        }
        if (freshMode) {
            uint8_t value = (uint8_t)readU32BE(modules[module].payload[4]);
            if (modeCount != 0U && value != out->highVoltageMode) modeMismatch = true;
            if (modeCount == 0U) out->highVoltageMode = value;
            ++modeCount;
        }
        if ((mask & (1U << 5U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[5]) < expiryMs(5U)) {
            uint32_t value = readU32BE(modules[module].payload[5]);
            if (refCount != 0U && value != out->voltageReference_mV) refMismatch = true;
            if (refCount == 0U) out->voltageReference_mV = value;
            ++refCount;
        }
        if ((mask & (1U << 6U)) != 0U &&
            (uint32_t)(now - modules[module].receivedAt[6]) < expiryMs(6U)) {
            uint32_t value = readU32BE(modules[module].payload[6]);
            if (limitCount != 0U && value != out->currentLimit_mA) limitMismatch = true;
            if (limitCount == 0U) out->currentLimit_mA = value;
            ++limitCount;
        }
    }
    out->modeValid = (uint8_t)(modeCount == out->moduleCount && !modeMismatch &&
        (out->highVoltageMode == 1U || out->highVoltageMode == 2U));
    out->voltageReferenceValid = (uint8_t)(refCount == out->moduleCount && !refMismatch);
    out->currentLimitValid = (uint8_t)(limitCount == out->moduleCount && !limitMismatch);
    out->faultFlags = out->statusFlags & 0xB037FBFFUL;
    out->allModulesOff = (uint8_t)(out->moduleCount != 0U &&
        out->statusModuleCount == out->moduleCount && offModules == out->statusModuleCount);
    out->allModulesOn = (uint8_t)(out->moduleCount != 0U &&
        out->statusModuleCount == out->moduleCount && offModules == 0U);
    return out->moduleCount != 0U;
}
bool GpCan1_ControlReady(void)
{
    /* Require live voltage, status and mode responses, with no module faults. */
    for (uint8_t group = 1U; group <= GP_LOCAL_GROUP_COUNT; ++group) {
        GpGroupFeedback feedback;
        if (!GpCan1_GetGroupFeedback(group, lastTick, &feedback) ||
            !feedback.voltageValid || !feedback.currentValid || !feedback.statusValid ||
            !feedback.modeValid || feedback.faultFlags != 0U)
            return false;
    }
    return true;
}
