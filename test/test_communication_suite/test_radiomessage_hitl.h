#pragma once

#include <unity.h>
#include <cstring>
#include <string>
#include "Testing/RadioMessageEnvelope.h"
#include "Testing/RadioMessageHITL.h"
#include "Sensors/HITL/HITLSensorBuffer.h"

using namespace astra;

namespace test_radiomessage_hitl {

// Produced by Astra-Support's encoder; the same line is asserted in
// Astra-Support/tests/test_radiomessage.py. Change both together.
static const char *GOLDEN_LINE =
    "RM/1,1,9,0,334,554A|{\"type\":\"HITLData\",\"deviceId\":0,\"data\":{\"t\":1.2340000,"
    "\"ax\":0.5000000,\"ay\":1.0000000,\"az\":9.8100000,\"gx\":0.1000000,\"gy\":0.2000000,\"gz\":0.3000000,"
    "\"mx\":20.0000000,\"my\":10.0000000,\"mz\":-45.0000000,\"pressure_hPa\":1013.2500000,"
    "\"temp_C\":25.5000000,\"lat\":38.9869000,\"lon\":-76.9426000,\"alt_m\":100.5000000,"
    "\"fixqual\":8,\"heading_deg\":90.0000000}}";

// The router strips "RM/" before handing the line over.
static const char *goldenAfterPrefix() { return GOLDEN_LINE + 3; }

static void resetBuffer()
{
    HITLSensorBuffer &buffer = HITLSensorBuffer::instance();
    buffer.dataReady = false;
    buffer.imu_valid = false;
    buffer.mag_valid = false;
    buffer.baro_valid = false;
    buffer.gps_valid = false;
    memset(&buffer.data, 0, sizeof(buffer.data));
}

void test_crc16_check_value()
{
    const char *check = "123456789";
    TEST_ASSERT_EQUAL_HEX16(0x29B1, RadioMessageEnvelope::crc16(reinterpret_cast<const uint8_t *>(check), 9));
}

void test_parse_golden_header()
{
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::Ok),
                      static_cast<int>(RadioMessageEnvelope::parse(goldenAfterPrefix(), header, payload, len)));
    TEST_ASSERT_EQUAL_UINT8(1, header.version);
    TEST_ASSERT_EQUAL_UINT8(RadioMessageEnvelope::SYSTEM_ASTRA, header.target);
    TEST_ASSERT_EQUAL_UINT8(HITLData::type, header.type);
    TEST_ASSERT_EQUAL_UINT16(0, header.seq);
    TEST_ASSERT_EQUAL_UINT16(334, header.length);
    TEST_ASSERT_EQUAL(334, (int)len);
    TEST_ASSERT_EQUAL_CHAR('{', payload[0]);
}

void test_parse_ignores_trailing_carriage_return()
{
    std::string line = std::string(goldenAfterPrefix()) + "\r";
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::Ok),
                      static_cast<int>(RadioMessageEnvelope::parse(line.c_str(), header, payload, len)));
}

void test_parse_rejects_corrupted_payload()
{
    std::string line = goldenAfterPrefix();
    line.replace(line.find("9.8100000"), 9, "9.8200000");
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::CrcMismatch),
                      static_cast<int>(RadioMessageEnvelope::parse(line.c_str(), header, payload, len)));
    TEST_ASSERT_NULL(payload);
}

void test_parse_rejects_truncated_payload()
{
    std::string line = goldenAfterPrefix();
    line.resize(line.size() - 10);
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::LengthMismatch),
                      static_cast<int>(RadioMessageEnvelope::parse(line.c_str(), header, payload, len)));
}

void test_parse_rejects_bad_version_and_header()
{
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::BadVersion),
                      static_cast<int>(RadioMessageEnvelope::parse("2,1,9,0,1,0000|x", header, payload, len)));
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::BadHeader),
                      static_cast<int>(RadioMessageEnvelope::parse("1,1,9,0|x", header, payload, len)));
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::BadHeader),
                      static_cast<int>(RadioMessageEnvelope::parse("1,-1,9,0,1,0000|x", header, payload, len)));
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::BadHeader),
                      static_cast<int>(RadioMessageEnvelope::parse("1,300,9,0,1,0000|x", header, payload, len)));
    TEST_ASSERT_EQUAL(static_cast<int>(RadioMessageEnvelope::Status::NullInput),
                      static_cast<int>(RadioMessageEnvelope::parse(nullptr, header, payload, len)));
}

void test_is_for_system()
{
    TEST_ASSERT_TRUE(RadioMessageEnvelope::isForSystem(1, 1));
    TEST_ASSERT_TRUE(RadioMessageEnvelope::isForSystem(RadioMessageEnvelope::SYSTEM_ANY, 1));
    TEST_ASSERT_FALSE(RadioMessageEnvelope::isForSystem(2, 1));
}

void test_inject_golden_payload_fills_buffer()
{
    resetBuffer();
    RadioMessageEnvelope::Header header;
    const char *payload = nullptr;
    size_t len = 0;
    RadioMessageEnvelope::parse(goldenAfterPrefix(), header, payload, len);

    double t = 0.0;
    TEST_ASSERT_TRUE(RadioMessageHITL::inject(payload, len, t));

    HITLSensorBuffer &b = HITLSensorBuffer::instance();
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 1.234, t);
    TEST_ASSERT_TRUE(b.dataReady);
    TEST_ASSERT_TRUE(b.imu_valid && b.mag_valid && b.baro_valid && b.gps_valid);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.5, b.data.accel.x());
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 9.81, b.data.accel.z());
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.3, b.data.gyro.z());
    TEST_ASSERT_FLOAT_WITHIN(1e-4, -45.0, b.data.mag.z());
    TEST_ASSERT_FLOAT_WITHIN(1e-2, 1013.25, b.data.pressure);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 25.5, b.data.temperature);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 38.9869, b.data.gps_lat); // float precision: ~1e-5 deg
    TEST_ASSERT_FLOAT_WITHIN(1e-4, -76.9426, b.data.gps_lon);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.5, b.data.gps_alt);
    TEST_ASSERT_TRUE(b.data.gps_fix);
    TEST_ASSERT_EQUAL(8, b.data.gps_fix_quality);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 90.0, b.data.gps_heading);
}

void test_inject_fixqual_zero_means_no_fix()
{
    resetBuffer();
    std::string json = goldenAfterPrefix();
    json = json.substr(json.find('|') + 1);
    json.replace(json.find("\"fixqual\":8"), 11, "\"fixqual\":0");
    double t = 0.0;
    TEST_ASSERT_TRUE(RadioMessageHITL::inject(json.c_str(), json.size(), t));
    TEST_ASSERT_FALSE(HITLSensorBuffer::instance().data.gps_fix);
}

void test_inject_rejects_incomplete_json()
{
    resetBuffer();
    const char *json = "{\"type\":\"HITLData\",\"deviceId\":0,\"data\":{\"t\":1.0}}";
    double t = 0.0;
    TEST_ASSERT_FALSE(RadioMessageHITL::inject(json, strlen(json), t));
    TEST_ASSERT_FALSE(HITLSensorBuffer::instance().dataReady);
}

void test_inject_rejects_oversized_payload()
{
    std::string big(RadioMessageHITL::MAX_PAYLOAD + 1, 'x');
    double t = 0.0;
    TEST_ASSERT_FALSE(RadioMessageHITL::inject(big.c_str(), big.size(), t));
}

void run_test_radiomessage_hitl_tests()
{
    RUN_TEST(test_crc16_check_value);
    RUN_TEST(test_parse_golden_header);
    RUN_TEST(test_parse_ignores_trailing_carriage_return);
    RUN_TEST(test_parse_rejects_corrupted_payload);
    RUN_TEST(test_parse_rejects_truncated_payload);
    RUN_TEST(test_parse_rejects_bad_version_and_header);
    RUN_TEST(test_is_for_system);
    RUN_TEST(test_inject_golden_payload_fills_buffer);
    RUN_TEST(test_inject_fixqual_zero_means_no_fix);
    RUN_TEST(test_inject_rejects_incomplete_json);
    RUN_TEST(test_inject_rejects_oversized_payload);
}

} // namespace test_radiomessage_hitl
