/**
 * @file test_mapping_check.cpp
 * @brief Register read-back decode and MIT mapping check (Controller_Bip tech_debt 5.4, 7e.3). Runs anywhere,
 *        no bus: builds 0x33 reply frames as the DM-J8009P-2EC manual lays them out (D[4..7] float or uint32
 *        little-endian by register id) and checks Motor::decodeParamFrame and Motor::mappingMatches.
 */
#include "motor/Motor.h"
#include <cstdio>
#include <cstring>
#include <cstdint>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static void floatFrame(uint8_t* d, uint8_t rid, float v) { d[0] = 1; d[1] = 0; d[2] = 0x33; d[3] = rid; std::memcpy(d + 4, &v, 4); }
static void uintFrame(uint8_t* d, uint8_t rid, uint32_t v) { d[0] = 1; d[1] = 0; d[2] = 0x33; d[3] = rid; std::memcpy(d + 4, &v, 4); }

int main() {
    uint8_t f[8]; int rid; double v;
    // PMAX 12.5 decodes as a float, not truncated to 12 (the old int store did that)
    floatFrame(f, 21, 12.5f); CHECK(Motor::decodeParamFrame(f, 8, rid, v) && rid == 21 && v == 12.5);
    floatFrame(f, 23, 54.f);  CHECK(Motor::decodeParamFrame(f, 8, rid, v) && rid == 23 && v == 54.);
    floatFrame(f, 1, 0.1234f); CHECK(Motor::decodeParamFrame(f, 8, rid, v) && rid == 1 && v > 0.1233 && v < 0.1235);
    // uint32 registers: sw_ver (14), sub_ver (36), NPP (16), CTRL_MODE (10)
    uintFrame(f, 14, 7301u); CHECK(Motor::decodeParamFrame(f, 8, rid, v) && v == 7301.);
    uintFrame(f, 36, 3u);    CHECK(Motor::decodeParamFrame(f, 8, rid, v) && v == 3.);
    uintFrame(f, 16, 21u);   CHECK(Motor::decodeParamFrame(f, 8, rid, v) && v == 21.);
    uintFrame(f, 10, 1u);    CHECK(Motor::decodeParamFrame(f, 8, rid, v) && v == 1.);
    // a write echo (0x55) decodes the same way; a state feedback frame does not decode as a parameter
    f[2] = 0x55; CHECK(Motor::decodeParamFrame(f, 8, rid, v));
    f[2] = 0x00; CHECK(!Motor::decodeParamFrame(f, 8, rid, v));
    CHECK(!Motor::decodeParamFrame(f, 7, rid, v));
    // mapping check against the DM8009 table (12.5 / 45 / 54)
    const LimitParam table = Motor::getLimitParam(MotorType::DM8009);
    CHECK(table.pMax == 12.5 && table.vMax == 45 && table.tMax == 54);
    CHECK(Motor::mappingMatches(table, 12.5, 45., 54.));
    CHECK(Motor::mappingMatches(table, 12.5000001, 45., 54.));
    CHECK(!Motor::mappingMatches(table, 12.5, 45., 18.));    // the old simulator default: torques scaled by 3
    CHECK(!Motor::mappingMatches(table, 12.5, 30., 54.));
    CHECK(!Motor::mappingMatches(table, 3.14, 45., 54.));
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
