# tests/support

`mini_gtest/` is a ~100-line stand-in for GoogleTest, used **only** when GoogleTest cannot be
downloaded (configure with `-DVTVL_USE_TEST_SHIM=ON`). It exists because Phase 1 was written in a
workspace with no network access.

Rules:

- Test files include `<gtest/gtest.h>` and use only the real GoogleTest API, so they compile
  unchanged with either implementation.
- Normal builds, your laptop and CI use real GoogleTest (the default, `VTVL_USE_TEST_SHIM=OFF`).
- A result obtained only with the shim must be re-run with GoogleTest before it is reported as a
  verification result.

The shim can be deleted once every environment that builds VTVL has network access.
