#ifndef CALIPER_HOST_TEST_COMMON_H
#define CALIPER_HOST_TEST_COMMON_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define TEST_CHECK(expr)                                                                           \
  do                                                                                               \
  {                                                                                                \
    if (!(expr))                                                                                   \
    {                                                                                              \
      fprintf(stderr, "[FAIL] %s:%d: assertion failed: %s\n", __FILE__, __LINE__, #expr);          \
      exit(1);                                                                                     \
    }                                                                                              \
  } while (0)

#define TEST_CHECK_NEAR(actual, expected, tol)                                                     \
  do                                                                                               \
  {                                                                                                \
    double _a = (double)(actual);                                                                  \
    double _e = (double)(expected);                                                                \
    double _t = (double)(tol);                                                                     \
    if (!isfinite(_a) || !isfinite(_e) || fabs(_a - _e) > _t)                                      \
    {                                                                                              \
      fprintf(stderr, "[FAIL] %s:%d: %s = %.8g, expected %.8g (tol %.3g)\n", __FILE__, __LINE__,   \
              #actual, _a, _e, _t);                                                                \
      exit(1);                                                                                     \
    }                                                                                              \
  } while (0)

#endif // CALIPER_HOST_TEST_COMMON_H
