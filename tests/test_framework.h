// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef SC16IS750_TEST_FRAMEWORK_H
#define SC16IS750_TEST_FRAMEWORK_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TF_COLOR_GREEN "\033[32m"
#define TF_COLOR_RED   "\033[31m"
#define TF_COLOR_RESET "\033[0m"

static int gTestsRun = 0;
static int gTestsFailed = 0;
static int gCurrentFailed = 0;

#define ASSERT_TRUE(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_TRUE failed" TF_COLOR_RESET \
                " at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define ASSERT_FALSE(cond) do { \
    if ((cond)) { \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_FALSE failed" TF_COLOR_RESET \
                " at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define ASSERT_EQ(actual, expected) do { \
    unsigned long long tfGot = (unsigned long long)(actual); \
    unsigned long long tfExp = (unsigned long long)(expected); \
    if (tfGot != tfExp) { \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_EQ failed" TF_COLOR_RESET \
                " at %s:%d: %s == %llu (0x%llx), expected %s == %llu (0x%llx)\n", \
                __FILE__, __LINE__, #actual, tfGot, tfGot, \
                #expected, tfExp, tfExp); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define ASSERT_I64_EQ(actual, expected) do { \
    long long tfGot = (long long)(actual); \
    long long tfExp = (long long)(expected); \
    if (tfGot != tfExp) { \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_I64_EQ failed" TF_COLOR_RESET \
                " at %s:%d: %s == %lld, expected %s == %lld\n", \
                __FILE__, __LINE__, #actual, tfGot, #expected, tfExp); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define ASSERT_U64_EQ(actual, expected) do { \
    uint64_t tfGot = (uint64_t)(actual); \
    uint64_t tfExp = (uint64_t)(expected); \
    if (tfGot != tfExp) { \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_U64_EQ failed" TF_COLOR_RESET \
                " at %s:%d: %s == %llu (0x%llx), expected %s == %llu (0x%llx)\n", \
                __FILE__, __LINE__, #actual, \
                (unsigned long long)tfGot, (unsigned long long)tfGot, \
                #expected, \
                (unsigned long long)tfExp, (unsigned long long)tfExp); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define ASSERT_MEM_EQ(actual, expected, len) do { \
    const void *tfA = (const void *)(actual); \
    const void *tfB = (const void *)(expected); \
    size_t tfLen = (size_t)(len); \
    if (memcmp(tfA, tfB, tfLen) != 0) { \
        const uint8_t *tfBytesA = (const uint8_t *)tfA; \
        const uint8_t *tfBytesB = (const uint8_t *)tfB; \
        size_t tfIdx = 0u; \
        for (; tfIdx < tfLen; tfIdx++) { \
            if (tfBytesA[tfIdx] != tfBytesB[tfIdx]) { \
                break; \
            } \
        } \
        fprintf(stderr, "  " TF_COLOR_RED "ASSERT_MEM_EQ failed" TF_COLOR_RESET \
                " at %s:%d: %s vs %s (%zu bytes), first diff at byte %zu: 0x%02x != 0x%02x\n", \
                __FILE__, __LINE__, #actual, #expected, tfLen, tfIdx, \
                tfBytesA[tfIdx], tfBytesB[tfIdx]); \
        gCurrentFailed = 1; \
        return; \
    } \
} while (0)

#define RUN_TEST(fn) do { \
    gTestsRun++; \
    gCurrentFailed = 0; \
    fn(); \
    if (gCurrentFailed) { \
        gTestsFailed++; \
        printf("[" TF_COLOR_RED "FAIL" TF_COLOR_RESET "] %s\n", #fn); \
    } else { \
        printf("[" TF_COLOR_GREEN "PASS" TF_COLOR_RESET "] %s\n", #fn); \
    } \
} while (0)

#define TEST_SUMMARY() do { \
    int tfPassed = gTestsRun - gTestsFailed; \
    if (gTestsFailed == 0) { \
        printf("\n" TF_COLOR_GREEN "ALL %d TESTS PASSED" TF_COLOR_RESET "\n", tfPassed); \
    } else { \
        printf("\n" TF_COLOR_RED "%d/%d TESTS FAILED" TF_COLOR_RESET " (%d passed)\n", \
               gTestsFailed, gTestsRun, tfPassed); \
    } \
} while (0)

#endif /* SC16IS750_TEST_FRAMEWORK_H */
