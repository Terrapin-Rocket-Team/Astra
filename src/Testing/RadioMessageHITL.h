#ifndef RADIO_MESSAGE_HITL_H
#define RADIO_MESSAGE_HITL_H

#include <stddef.h>
#include <string.h>

#include "HITL/HITLData.h" // from the RadioMessage library
#include "../Sensors/HITL/HITLSensorBuffer.h"
#include "../RecordData/Logging/EventLogger.h"

namespace astra
{
    /**
     * RadioMessageHITL: decodes a RadioMessage HITLData payload and injects it
     * into HITLSensorBuffer, the same buffer the CSV HITLParser fills.
     *
     * RadioMessage is used unmodified. Differences from the CSV packet:
     * - HITLData has no GPS fix flag, so the fix is taken as fixqual > 0.
     * - HITLData carries floats, so lat/lon resolve to about 1 m.
     * - HITLData always carries every field, so all validity flags are set.
     */
    class RadioMessageHITL
    {
    public:
        // Largest payload accepted; HITLData JSON is about 340 bytes.
        static constexpr size_t MAX_PAYLOAD = 480;

        static bool inject(const char *payload, size_t payloadLen, double &timestamp)
        {
            if (!payload || payloadLen == 0)
            {
                LOGE("RM HITL: empty payload");
                return false;
            }
            if (payloadLen > MAX_PAYLOAD)
            {
                LOGE("RM HITL: payload too large (%u bytes)", static_cast<unsigned>(payloadLen));
                return false;
            }

            // HITLData::decode takes a mutable, NUL-terminated buffer.
            char json[MAX_PAYLOAD + 1];
            memcpy(json, payload, payloadLen);
            json[payloadLen] = '\0';

            HITLData decoded;
            int status = decoded.decode(reinterpret_cast<uint8_t *>(json), static_cast<uint16_t>(payloadLen));
            if (status <= 0)
            {
                LOGE("RM HITL: HITLData decode failed (%d)", status);
                return false;
            }

            HITLSensorBuffer &buffer = HITLSensorBuffer::instance();
            buffer.data.timestamp = decoded.timestamp_s;
            buffer.data.accel = Vector<3>(decoded.ax, decoded.ay, decoded.az);
            buffer.data.gyro = Vector<3>(decoded.gx, decoded.gy, decoded.gz);
            buffer.data.mag = Vector<3>(decoded.mx, decoded.my, decoded.mz);
            buffer.data.pressure = decoded.pressure_hPa;
            buffer.data.temperature = decoded.temp_C;
            buffer.data.gps_lat = decoded.lat_deg;
            buffer.data.gps_lon = decoded.lon_deg;
            buffer.data.gps_alt = decoded.alt_m;
            buffer.data.gps_fix_quality = decoded.fixqual;
            buffer.data.gps_fix = decoded.fixqual > 0;
            buffer.data.gps_heading = decoded.heading_deg;

            buffer.imu_valid = true;
            buffer.mag_valid = true;
            buffer.baro_valid = true;
            buffer.gps_valid = true;
            buffer.dataReady = true;

            timestamp = buffer.data.timestamp;
            return true;
        }
    };
} // namespace astra

#endif // RADIO_MESSAGE_HITL_H
