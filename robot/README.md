# Embedded autonomy

This C++17 project contains the build and test foundation for property inspection autonomy.

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure --no-tests=error
```

GoogleTest 1.17.0 is fetched from a SHA-256-pinned archive. Set
`ROBOT_GOOGLETEST_ARCHIVE` to a local copy of that archive for offline builds.
Use `-DROBOT_SANITIZERS=ON -DCMAKE_CXX_COMPILER=clang++` in a separate
build directory for Clang AddressSanitizer and UndefinedBehaviorSanitizer.

See [architecture](docs/architecture.md), [requirements](docs/requirements.md),
and the [implementation plan](docs/plans/implementation_plan.md).
