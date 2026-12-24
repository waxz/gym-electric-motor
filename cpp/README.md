# gym-electric-motor core in C++

Header-only C++17 port of the synchronous-motor simulation with a firmware-style controller interface, sensor models
(including encoder and current-sampling delays) and a joint-control stack (MIT mode, cascade position, impedance,
compliance, force). Documentation: [docs/cpp-core.md](../docs/cpp-core.md), also on the
[project site](https://waxz.github.io/gym-electric-motor/cpp-core.html).

```bash
cmake -S cpp -B build/cpp && cmake --build build/cpp -j
python cpp/tools/make_golden.py build/golden
GEM_GOLDEN_DIR=build/golden ctest --test-dir build/cpp --output-on-failure
```
