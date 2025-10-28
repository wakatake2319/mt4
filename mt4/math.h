#pragma once

struct Vector3 final {
	float x;
	float y;
	float z;
};

struct Matrix4x4 final {
	float m[4][4];
};

inline Vector3 operator-(const Vector3& v) { return {-v.x, -v.y, -v.z}; }

struct Quaternion {
	float x;
	float y;
	float z;
	float w;
};