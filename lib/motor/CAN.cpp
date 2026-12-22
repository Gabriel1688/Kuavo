#include "CAN.h"
#include "CanBus.h"
#include "common/Config.h"
#include "spdlog/spdlog.h"
#include <atomic>

CAN::CAN(int deviceId) {
    int32_t status = 0;
    m_handle = HAL_InitializeCAN(kTeamManufacturer, deviceId, kTeamDeviceType, &status);
}

CAN::CAN(int deviceId, int deviceManufacturer, int deviceType) {
    int32_t status = 0;
    m_handle = HAL_InitializeCAN(
        static_cast<HAL_CANManufacturer>(deviceManufacturer), deviceId,
        static_cast<HAL_CANDeviceType>(deviceType), &status);
}

void CAN::registrateCallback(const int32_t deviceId, const client_observer_t<uint8_t> &observer) {
    // The bus is the one the device's leg names as server_id (config motor.legs).
    const int busId = Config::instance().busForDevice(deviceId);
    if (busId < 0) {
        SPDLOG_ERROR("CAN::registrateCallback: device {} is not listed by any leg in config motor.legs; "
                     "no bus subscription", deviceId);
        return;
    }
    CanBus::getInstance(busId).subscribe(deviceId, observer);
    CanBus::getInstance(busId).bindDevice(deviceId);
}

void CAN::writePacket(const uint8_t *data, int length, int apiId, bool reply) {
    int32_t status = 0;
    HAL_WriteCANPacket(m_handle, data, length, apiId, &status, reply);
}

void CAN::writePacketRepeating(const uint8_t *data, int length, int apiId, int repeatMs) {
    int32_t status = 0;
    HAL_WriteCANPacketRepeating(m_handle, data, length, apiId, repeatMs, &status);
}

void CAN::stopPacketRepeating(int apiId) {
    int32_t status = 0;
    HAL_StopCANPacketRepeating(m_handle, apiId, &status);
}

bool CAN::readPacketNew(int apiId, CANData *data) {
    int32_t status = 0;
    HAL_ReadCANPacketNew(m_handle, apiId, data->data, &data->length, &data->timestamp, &status);
    if (status != 0) {
        return false;
    }
    return true;
}

bool CAN::readPacketLatest(int apiId, CANData *data) {
    int32_t status = 0;
    HAL_ReadCANPacketLatest(m_handle, apiId, data->data, &data->length, &data->timestamp, &status);
    if (status != 0) {
        return false;
    } else {
        return true;
    }
}

bool CAN::readPacketTimeout(int apiId, int timeoutMs, CANData *data) {
    int32_t status = 0;
    HAL_ReadCANPacketTimeout(m_handle, apiId, data->data, &data->length, &data->timestamp, timeoutMs, &status);
    if (status != 0) {
        return false;
    } else {
        return true;
    }
}
