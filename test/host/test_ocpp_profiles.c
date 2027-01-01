/* Host test. From the project root:
 *   gcc -Wall -Wextra -Imain test/host/test_ocpp_profiles.c main/ocpp_profiles.c -lm -o test_profiles && ./test_profiles
 */
#include "ocpp_profiles.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 0.05f)

#define T0 1800000000LL

static ocpp_profile_t mk(int id, ocpp_purpose_t pu, int stack, float amps)
{
    ocpp_profile_t p;
    memset(&p, 0, sizeof(p));
    p.id = id; p.purpose = pu; p.stack_level = stack;
    p.connector_id = (pu == OCPP_PURPOSE_CP_MAX) ? 0 : 1;
    p.received_at = T0;
    p.period_count = 1;
    p.periods[0].limit = amps;
    p.periods[0].phases = 3;
    return p;
}

int main(void)
{
    ocpp_profile_store_t s;
    ocpp_session_t idle = {0}, tx = { true, 42, T0 };
    ocpp_limit_t l;

    /* empty store = unlimited */
    memset(&s, 0, sizeof(s));
    CHECK(!ocpp_profiles_limit_at(&s, &tx, T0, 3).active);

    /* min(ChargePointMax, Tx), TxProfile overrides TxDefault, only during a transaction */
    ocpp_profile_t p = mk(1, OCPP_PURPOSE_CP_MAX, 0, 20);   CHECK(ocpp_profiles_set(&s, &p));
    p = mk(2, OCPP_PURPOSE_TX_DEFAULT, 5, 10);              CHECK(ocpp_profiles_set(&s, &p));
    p = mk(3, OCPP_PURPOSE_TX, 0, 32); p.tx_id = 42;        CHECK(ocpp_profiles_set(&s, &p));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0, 3).amps, 10));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &tx, T0, 3).amps, 20));
    ocpp_session_t other = { true, 43, T0 };
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &other, T0, 3).amps, 10));

    /* fail-safe: short high profile expires to the low permanent one */
    memset(&s, 0, sizeof(s));
    p = mk(1, OCPP_PURPOSE_CP_MAX, 0, 6);                                 ocpp_profiles_set(&s, &p);
    p = mk(2, OCPP_PURPOSE_CP_MAX, 1, 25); p.start_schedule = T0; p.duration_s = 60; ocpp_profiles_set(&s, &p);
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0 + 59, 3).amps, 25));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0 + 60, 3).amps, 6));

    /* periods, validity window, daily recurrence */
    memset(&s, 0, sizeof(s));
    p = mk(1, OCPP_PURPOSE_TX_DEFAULT, 0, 16);
    p.kind = OCPP_KIND_RECURRING; p.recurrence_s = 86400; p.start_schedule = T0;
    p.period_count = 2; p.periods[1].start_s = 3600; p.periods[1].limit = 8; p.periods[1].phases = 3;
    p.valid_from = T0; p.valid_to = T0 + 3 * 86400;
    CHECK(ocpp_profiles_set(&s, &p));
    CHECK(!ocpp_profiles_limit_at(&s, &idle, T0 - 1, 3).active);
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0 + 3599, 3).amps, 16));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0 + 3600, 3).amps, 8));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0 + 86400 + 10, 3).amps, 16));
    CHECK(!ocpp_profiles_limit_at(&s, &idle, T0 + 3 * 86400, 3).active);

    /* relative profile counts from the start of the transaction */
    memset(&s, 0, sizeof(s));
    p = mk(1, OCPP_PURPOSE_TX, 0, 32); p.kind = OCPP_KIND_RELATIVE;
    p.period_count = 2; p.periods[1].start_s = 600; p.periods[1].limit = 10; p.periods[1].phases = 3;
    ocpp_profiles_set(&s, &p);
    ocpp_session_t later = { true, 7, T0 + 1000 };
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &later, T0 + 1599, 3).amps, 32));
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &later, T0 + 1600, 3).amps, 10));

    /* watts conversion and single-phase site; a zero limit is a real limit */
    memset(&s, 0, sizeof(s));
    p = mk(1, OCPP_PURPOSE_CP_MAX, 0, 6900); p.unit_watts = true; ocpp_profiles_set(&s, &p);
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0, 3).amps, 10));
    l = ocpp_profiles_limit_at(&s, &idle, T0, 1);
    CHECK(NEAR(l.amps, 30) && l.phases == 1);
    p = mk(1, OCPP_PURPOSE_CP_MAX, 0, 0); ocpp_profiles_set(&s, &p);
    l = ocpp_profiles_limit_at(&s, &idle, T0, 3);
    CHECK(l.active && NEAR(l.amps, 0));

    /* rejection of bad profiles */
    p = mk(9, OCPP_PURPOSE_CP_MAX, 0, 10); p.connector_id = 1;                 CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(9, OCPP_PURPOSE_TX, 0, 10); p.connector_id = 0;                     CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(9, OCPP_PURPOSE_TX_DEFAULT, OCPP_MAX_STACK_LEVEL + 1, 10);          CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(9, OCPP_PURPOSE_TX_DEFAULT, 0, -1);                                 CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(9, OCPP_PURPOSE_TX_DEFAULT, 0, NAN);                                CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(9, OCPP_PURPOSE_TX_DEFAULT, 0, 10); p.periods[0].start_s = 5;       CHECK(!ocpp_profiles_set(&s, &p));

    /* a full store refuses new profiles instead of overwriting one */
    memset(&s, 0, sizeof(s));
    for (int i = 0; i < OCPP_MAX_PROFILES; i++) { p = mk(i, OCPP_PURPOSE_CP_MAX, i, 10 + i); CHECK(ocpp_profiles_set(&s, &p)); }
    p = mk(99, OCPP_PURPOSE_TX_DEFAULT, 0, 10);                                CHECK(!ocpp_profiles_set(&s, &p));
    p = mk(50, OCPP_PURPOSE_CP_MAX, 3, 5);                                     CHECK(ocpp_profiles_set(&s, &p));

    /* clear filters */
    memset(&s, 0, sizeof(s));
    p = mk(1, OCPP_PURPOSE_CP_MAX, 0, 20);     ocpp_profiles_set(&s, &p);
    p = mk(2, OCPP_PURPOSE_TX_DEFAULT, 0, 10); ocpp_profiles_set(&s, &p);
    ocpp_purpose_t pu = OCPP_PURPOSE_TX_DEFAULT;
    CHECK(ocpp_profiles_clear(&s, NULL, NULL, &pu, NULL) == 1);
    CHECK(NEAR(ocpp_profiles_limit_at(&s, &idle, T0, 3).amps, 20));
    int32_t id = 77;
    CHECK(ocpp_profiles_clear(&s, &id, NULL, NULL, NULL) == 0);
    CHECK(ocpp_profiles_clear(&s, NULL, NULL, NULL, NULL) == 1);

    /* timestamps */
    CHECK(ocpp_parse_iso8601("1970-01-01T00:00:00Z") == 0);
    CHECK(ocpp_parse_iso8601("2024-02-29T12:00:00Z") == 1709208000);
    CHECK(ocpp_parse_iso8601("2024-02-29T17:30:00.123+05:30") == 1709208000);
    CHECK(ocpp_parse_iso8601("2024-02-29T10:00:00-02:00") == 1709208000);
    CHECK(ocpp_parse_iso8601("garbage") == 0);

    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
