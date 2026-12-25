# gym-electric-motor core in C++

Header-only C++17 port of the synchronous-motor simulation with a firmware-style controller interface, sensor models
(including encoder and current-sampling delays), a joint-control stack (MIT mode, cascade position, impedance,
compliance, force), a library of 15 robot-actuator datasheets with consistency checks (`examples/datasheet_check`),
and a validation against a real motor's dyno map (`examples/u8_dyno_validation <U8-Kv100-Dyno-Data folder>`). Documentation: [docs/cpp-core.md](../docs/cpp-core.md), also on the
[project site](https://waxz.github.io/gym-electric-motor/cpp-core.html).

```bash
cmake -S cpp -B build/cpp && cmake --build build/cpp -j
python cpp/tools/make_golden.py build/golden
GEM_GOLDEN_DIR=build/golden ctest --test-dir build/cpp --output-on-failure
```
