#include "quat.hpp"

#include <cassert>
#include <cmath>
#include <numbers>

namespace
{
template< typename T >
bool close(T lhs, T rhs, T eps = static_cast< T >(1e-4))
{
    return std::abs(lhs - rhs) <= eps;
}
}

int main()
{
    Quat<double> identity(0.0, false, vector3_t<double>{0.0, 0.0, 1.0});
    vector3_t<double> x_axis{1.0, 0.0, 0.0};
    auto unchanged = identity.apply(x_axis);
    assert(close(unchanged.x, 1.0));
    assert(close(unchanged.y, 0.0));
    assert(close(unchanged.z, 0.0));

    Quat<double> rotate_y_90(90.0, false, vector3_t<double>{0.0, 1.0, 0.0});
    vector3_t<double> forward{0.0, 0.0, 1.0};
    auto rotated = rotate_y_90.apply(forward);
    assert(close(rotated.x, 1.0));
    assert(close(rotated.y, 0.0));
    assert(close(rotated.z, 0.0));

    assert(close(rotate_y_90.angle(true), 90.0));
    assert(close(rotate_y_90.angle(false), std::numbers::pi / 2.0));

    Quat<double> a(1.0, 2.0, 3.0, 4.0);
    Quat<double> b(0.5, 1.0, 1.5, 2.0);
    auto sum = a + b;
    const double* data = sum.data();
    assert(close(data[0], 3.0));
    assert(close(data[1], 4.5));
    assert(close(data[2], 6.0));
    assert(close(data[3], 1.5));

    auto matrix = rotate_y_90.rotation_matrix();
    assert(close(matrix.data[15], 1.0));

    return 0;
}
