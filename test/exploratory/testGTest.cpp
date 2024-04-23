/**
 * Example test suite showing basic GoogleTest functionality.
 * Not intended to test anything or even to be included in the test suite.
 * Serves merely as an example, making sure the initial setup works.
 *
 * See https://google.github.io/googletest/primer.html
 */

#include <gtest/gtest.h>

TEST(ExampleSuiteName, ExampleTestName) {
    // non-fatal assertion
    EXPECT_EQ(1+1, 2);
    // fatal assertion, aborts test on failure
    ASSERT_EQ(2*2, 4);

    // test really failing
    // ASSERT_TRUE(false);
}
