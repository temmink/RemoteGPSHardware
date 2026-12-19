#include <string.h>
#include <unity.h>
#include "ride_format.h"

using namespace ride;

void setUp() {}
void tearDown() {}

static void test_crc32_check_value() {
    const uint8_t* s = reinterpret_cast<const uint8_t*>("123456789");
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926, crc32(0, s, 9));
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926, crc32(crc32(0, s, 4), s + 4, 5));
}

static void test_point_roundtrip() {
    Point p{100, -338765432, 1512345678, -3943, 512, 0xFFFF, 9, 0xFF};
    uint8_t buf[POINT_SIZE];
    encodePoint(p, buf);
    Point q = decodePoint(buf);
    TEST_ASSERT_EQUAL_UINT32(p.ms, q.ms);
    TEST_ASSERT_EQUAL_INT32(p.lat, q.lat);
    TEST_ASSERT_EQUAL_INT32(p.lon, q.lon);
    TEST_ASSERT_EQUAL_INT32(p.altMm, q.altMm);
    TEST_ASSERT_EQUAL_UINT16(p.speedCms, q.speedCms);
    TEST_ASSERT_EQUAL_UINT16(p.course, q.course);
    TEST_ASSERT_EQUAL_UINT8(p.sats, q.sats);
    TEST_ASSERT_EQUAL_UINT8(p.hdop10, q.hdop10);

    Point r{0x01020304, 0, 0, 0, 0, 0, 0, 0};
    encodePoint(r, buf);
    const uint8_t expected[4] = {0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, 4);
}

static void test_header_roundtrip_and_magic() {
    Header h{7, 3, 1792400000, 250};
    uint8_t buf[HEADER_SIZE];
    encodeHeader(h, buf);
    TEST_ASSERT_EQUAL_MEMORY("X5R\x01", buf, 4);
    Header g{};
    TEST_ASSERT_TRUE(decodeHeader(buf, HEADER_SIZE, g));
    TEST_ASSERT_EQUAL_UINT16(7, g.ride);
    TEST_ASSERT_EQUAL_UINT8(3, g.part);
    TEST_ASSERT_EQUAL_UINT32(1792400000, g.startUnix);
    TEST_ASSERT_EQUAL_UINT16(250, g.startMs);

    TEST_ASSERT_FALSE(decodeHeader(buf, HEADER_SIZE - 1, g));
    buf[3] = 0x02;
    TEST_ASSERT_FALSE(decodeHeader(buf, HEADER_SIZE, g));
}

static void test_keep_point() {
    TEST_ASSERT_FALSE(keepPoint(55, 999));
    TEST_ASSERT_TRUE(keepPoint(55, 1000));
    TEST_ASSERT_TRUE(keepPoint(56, 100));
}

static void test_part_path() {
    char path[20];
    partPath({12, 3}, path);
    TEST_ASSERT_EQUAL_STRING("/r/00012_003.bin", path);
    PartId id{};
    TEST_ASSERT_TRUE(parsePartPath(path, id));
    TEST_ASSERT_EQUAL_UINT16(12, id.ride);
    TEST_ASSERT_EQUAL_UINT8(3, id.part);
    TEST_ASSERT_FALSE(parsePartPath("/r/x.bin", id));
}

static void test_pick_eviction() {
    PartId a[] = {{2, 0}, {1, 1}, {1, 0}, {2, 1}};
    TEST_ASSERT_EQUAL_INT(2, pickEviction(a, 4, {2, 1}));
    PartId b[] = {{2, 1}};
    TEST_ASSERT_EQUAL_INT(-1, pickEviction(b, 1, {2, 1}));
    PartId c[] = {{3, 0}, {3, 1}};
    TEST_ASSERT_EQUAL_INT(0, pickEviction(c, 2, {3, 1}));
}

static void test_unix_time() {
    TEST_ASSERT_EQUAL_UINT32(1792396946, unixTime(2026, 10, 19, 8, 2, 26));
    TEST_ASSERT_EQUAL_UINT32(946684800, unixTime(2000, 1, 1, 0, 0, 0));
    TEST_ASSERT_EQUAL_UINT32(1835481599, unixTime(2028, 2, 29, 23, 59, 59));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_crc32_check_value);
    RUN_TEST(test_point_roundtrip);
    RUN_TEST(test_header_roundtrip_and_magic);
    RUN_TEST(test_keep_point);
    RUN_TEST(test_part_path);
    RUN_TEST(test_pick_eviction);
    RUN_TEST(test_unix_time);
    return UNITY_END();
}
