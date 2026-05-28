#ifndef QUAT_HPP
#define QUAT_HPP

#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
template< typename T >
struct matrix_t
{
	T data[16];
};

template< typename T >
struct vector3_t
{
	T x, y, z;
};

template< typename T >
class Quat
{
  public:
	Quat() : m_value{ 0, 0, 0, 0 } {}

	Quat(T a, T b, T c, T d) : m_value{ b, c, d, a } {}

	Quat(T angle, bool isRadians, const vector3_t< T >& axis)
	{
		if (!isRadians)
		{
			angle = angle * std::numbers::pi_v< T > / static_cast< T >(180);
		}

		T norm = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
		T half_angle = angle / 2.0;
		T sin_half_angle = std::sin(half_angle);

		if (norm != 0)
		{
			m_value[0] = axis.x / norm * sin_half_angle;
			m_value[1] = axis.y / norm * sin_half_angle;
			m_value[2] = axis.z / norm * sin_half_angle;
			m_value[3] = std::cos(half_angle);
		}
		else
		{
			m_value[0] = 0;
			m_value[1] = 0;
			m_value[2] = 0;
			m_value[3] = 1;
		}
	}

	Quat< T > operator+(const Quat< T >& other) const
	{
		return Quat< T >(
			m_value[3] + other.m_value[3],
			m_value[0] + other.m_value[0],
			m_value[1] + other.m_value[1],
			m_value[2] + other.m_value[2]);
	}

	Quat< T >& operator+=(const Quat< T >& other)
	{
		for (int i = 0; i < 4; ++i)
		{
			m_value[i] += other.m_value[i];
		}
		return *this;
	}

	Quat< T > operator-(const Quat< T >& other) const
	{
		return Quat< T >(
			m_value[3] - other.m_value[3],
			m_value[0] - other.m_value[0],
			m_value[1] - other.m_value[1],
			m_value[2] - other.m_value[2]);
	}

	Quat< T >& operator-=(const Quat< T >& other)
	{
		for (int i = 0; i < 4; ++i)
		{
			m_value[i] -= other.m_value[i];
		}
		return *this;
	}

	Quat< T > operator*(const Quat< T >& other) const
	{
		return Quat< T >(
			m_value[3] * other.m_value[3] - m_value[0] * other.m_value[0] - m_value[1] * other.m_value[1] -
				m_value[2] * other.m_value[2],
			m_value[3] * other.m_value[0] + m_value[0] * other.m_value[3] + m_value[1] * other.m_value[2] -
				m_value[2] * other.m_value[1],
			m_value[3] * other.m_value[1] - m_value[0] * other.m_value[2] + m_value[1] * other.m_value[3] +
				m_value[2] * other.m_value[0],
			m_value[3] * other.m_value[2] + m_value[0] * other.m_value[1] - m_value[1] * other.m_value[0] +
				m_value[2] * other.m_value[3]);
	}

	Quat< T > operator*(T scalar) const
	{
		return Quat< T >(m_value[3] * scalar, m_value[0] * scalar, m_value[1] * scalar, m_value[2] * scalar);
	}

	Quat< T > operator*(const vector3_t< T >& vec) const
	{
		const Quat< T > other(0, vec.x, vec.y, vec.z);
		return (*this) * other;
	}

	Quat< T > operator~() const { return Quat< T >(m_value[3], -m_value[0], -m_value[1], -m_value[2]); }

	bool operator==(const Quat< T >& other) const
	{
		return (m_value[0] == other.m_value[0] && m_value[1] == other.m_value[1] && m_value[2] == other.m_value[2] &&
				m_value[3] == other.m_value[3]);
	}

	bool operator!=(const Quat< T >& other) const { return !(*this == other); }

	explicit operator T() const
	{
		return std::sqrt(m_value[3] * m_value[3] + m_value[0] * m_value[0] + m_value[1] * m_value[1] + m_value[2] * m_value[2]);
	}

	const T* data() const { return m_value; }

	matrix_t< T > rotation_matrix() const
	{
		matrix_t< T > mat{};
		T c = Quat< T >::operator T();
		Quat norm(m_value[3] / c, m_value[0] / c, m_value[1] / c, m_value[2] / c);

		T x = norm.m_value[0], y = norm.m_value[1], z = norm.m_value[2], w = norm.m_value[3];

		mat.data[0] = 1 - 2 * (y * y + z * z);
		mat.data[1] = 2 * (x * y + w * z);
		mat.data[2] = 2 * (x * z - w * y);
		mat.data[3] = 0;

		mat.data[4] = 2 * (x * y - w * z);
		mat.data[5] = 1 - 2 * (x * x + z * z);
		mat.data[6] = 2 * (y * z + w * x);
		mat.data[7] = 0;

		mat.data[8] = 2 * (x * z + w * y);
		mat.data[9] = 2 * (y * z - w * x);
		mat.data[10] = 1 - 2 * (x * x + y * y);
		mat.data[11] = 0;

		mat.data[12] = mat.data[13] = mat.data[14] = 0;
		mat.data[15] = 1;

		return mat;
	}

	matrix_t< T > matrix() const
	{
		matrix_t< T > mat{};
		T x = m_value[0], y = m_value[1], z = m_value[2], w = m_value[3];

		mat.data[0] = w;
		mat.data[1] = -x;
		mat.data[2] = -y;
		mat.data[3] = -z;

		mat.data[4] = x;
		mat.data[5] = w;
		mat.data[6] = -z;
		mat.data[7] = y;

		mat.data[8] = y;
		mat.data[9] = z;
		mat.data[10] = w;
		mat.data[11] = -x;

		mat.data[12] = z;
		mat.data[13] = -y;
		mat.data[14] = x;
		mat.data[15] = w;

		return mat;
	}

	T angle(bool inDegrees = true) const
	{
		T angle = 2 * std::acos(m_value[3]);

		if (inDegrees)
		{
			angle = angle * static_cast< T >(180) / std::numbers::pi_v< T >;
		}

		return angle;
	}

	vector3_t< T > apply(const vector3_t< T >& v) const
	{
		T c = static_cast< T >(*this);
		Quat norm(m_value[3] / c, m_value[0] / c, m_value[1] / c, m_value[2] / c);
		Quat< T > rotated = norm * v * ~norm;
		return { rotated.m_value[0], rotated.m_value[1], rotated.m_value[2] };
	}

  private:
	T m_value[4];
};

template< typename T >
Quat< T > operator*(T scalar, const Quat< T >& quat)
{
	return quat * scalar;
}

#endif
