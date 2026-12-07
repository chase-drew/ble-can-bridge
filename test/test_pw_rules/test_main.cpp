#include <unity.h>
#include "pw_rules.h"

void setUp() {}
void tearDown() {}

static void test_password_rules() {
    TEST_ASSERT_FALSE(passwordOk(nullptr));
    TEST_ASSERT_FALSE(passwordOk(""));
    TEST_ASSERT_FALSE(passwordOk("1234567"));                       // 7: too short
    TEST_ASSERT_TRUE(passwordOk("12345678"));                       // 8
    TEST_ASSERT_TRUE(passwordOk("miata-can"));
    TEST_ASSERT_TRUE(passwordOk(
        "123456789012345678901234567890123456789012345678901234567890123"));   // 63
    TEST_ASSERT_FALSE(passwordOk(
        "1234567890123456789012345678901234567890123456789012345678901234"));  // 64
    TEST_ASSERT_FALSE(passwordOk("abcdefg\nh"));                    // control char
    TEST_ASSERT_FALSE(passwordOk("abcdefg\xc3\xa9"));               // non-ASCII
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_password_rules);
    return UNITY_END();
}
