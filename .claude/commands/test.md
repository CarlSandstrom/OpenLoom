---
description: Run OpenLoom tests
---

Run the OpenLoom test suite.

First ensure the project is built, then run the fast tests (inner loop):
```bash
ctest --test-dir build/tests -j$(nproc) -LE slow --output-on-failure
```

Drop `-LE slow` to include the full-model meshing tests (~25 s for everything).

If $ARGUMENTS is provided, use it as a gtest filter:
```bash
./build/tests/runTests --gtest_filter="$ARGUMENTS"
```

Report test results clearly, highlighting any failures with details.
