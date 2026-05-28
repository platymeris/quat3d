# quat3d

Small C++20 quaternion utility for game and graphics experiments.

The implementation includes:

- quaternion construction from raw components or axis-angle rotation;
- arithmetic operations and conjugation;
- vector rotation;
- matrix conversion helpers;
- templated support for `float` and `double`.

## Build

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Example

```cpp
#include "quat.hpp"

#include <iostream>

int main() {
    vector3_t<double> axis{0.0, 1.0, 0.0};
    vector3_t<double> forward{0.0, 0.0, 1.0};

    Quat<double> rotation(90.0, false, axis);
    auto rotated = rotation.apply(forward);

    std::cout << rotated.x << ' ' << rotated.y << ' ' << rotated.z << '\n';
}
```

## Notes

This repository is a cleaned public version of an educational C++ quaternion project, packaged as a small standalone library with tests.
