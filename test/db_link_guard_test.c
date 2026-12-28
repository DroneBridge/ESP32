/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *   See the License for the specific language governing permissions and
 *   limitations under the License.
 *
 */

#include <stdint.h>
#include <stdio.h>

#include "db_link_guard.h"

static int failures = 0;

/**
 * Print the outcome of one selection check and count a mismatch.
 * Failures accumulate so the test can report all cases before returning an exit status.
 *
 * @param[in] actual Slot index returned by the selection helper, or -1 for no candidate.
 * @param[in] expected Required slot index, or -1 when every client should be kept.
 * @param[in] name Null-terminated description printed alongside the result.
 */
static void expect(const int actual, const int expected, const char *name) {
    printf("%s %s: %d (expected %d)\n", actual == expected ? "ok  " : "FAIL", name, actual, expected);
    failures += actual != expected;
}

/**
 * Check client selection with fixed timestamps and eligibility masks.
 * Cover protected clients, the silence boundary, clock wraparound and an empty list.
 *
 * @return Zero if every selection matches its expected slot, or one if any check failed.
 */
int main(void) {
    const uint8_t all[] = {1, 1, 1}, none[] = {0, 0, 0}, keep_second[] = {1, 0, 1};
    const uint32_t mixed[] = {9000, 1000, 5000}, active[] = {9000, 7000, 9999};
    const uint32_t wrapped[] = {UINT32_MAX - 499, UINT32_MAX - 3999, 100};

    expect(db_longest_silent_client(mixed, all, 3, 10000), 1, "longest silent client is replaced");
    expect(db_longest_silent_client(active, all, 3, 10000), -1, "active clients are never replaced");
    expect(db_longest_silent_client(mixed, keep_second, 3, 10000), 2, "protected client is kept");
    expect(db_longest_silent_client(mixed, none, 3, 10000), -1, "nothing to replace");
    expect(db_longest_silent_client(wrapped, all, 3, 200), 1, "clock wrap");
    expect(db_longest_silent_client(mixed, all, 0, 10000), -1, "empty list");
    return failures ? 1 : 0;
}
