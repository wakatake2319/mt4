#define NOMIMAX
#define _USE_MATH_DEFINES

#include <Novice.h>
#include <cmath>
#include "math.h"
#include <cassert>
#include <iostream>
#include <iomanip>
#include <string>
#include <sstream>
#include <algorithm>
const char kWindowTitle[] = "LE2D_12_タケウチ_ハルカ";


static const int kRowHeight = 20;
static const int kColumnWidth = 60;
void MatrixScreenPrintf(int x, int y, const Matrix4x4& matrix, const char* label) {
	if (label != nullptr) {
		Novice::ScreenPrintf(x, y - kRowHeight, "%s", label);
	}
	for (int row = 0; row < 4; ++row) {
		for (int column = 0; column < 4; ++column) {
			Novice::ScreenPrintf(x + column * kColumnWidth, y + row * kRowHeight, "%8.3f", matrix.m[row][column]);
		}
	}
}

void QuaternionScreenPrintf(int x, int y, const Quaternion& q, const char* label = "Q") {
	auto Ceil2ExceptZero = [](float v) {
		if (v <= 0.001f) {
			return 0.00f; // 0 の場合は切り上げしない
		}
		return std::ceil(v * 100.0f) / 100.0f; // 第3位で切り上げ
	};

	float rx = Ceil2ExceptZero(q.x);
	float ry = Ceil2ExceptZero(q.y);
	float rz = Ceil2ExceptZero(q.z);
	float rw = Ceil2ExceptZero(q.w);

	char buf[128];
	sprintf_s(buf, "%s: (%.2f, %.2f, %.2f, %.2f)", label, rx, ry, rz, rw);
	Novice::ScreenPrintf(x, y, buf);
}

void VectorScreenPrintf(int x, int y, const Vector3& v, const char* label = "Vec3") {
	char buf[128];
	sprintf_s(buf, "%s: (%.2f, %.2f, %.2f)", label, v.x, v.y, v.z);
	Novice::ScreenPrintf(x, y, buf);
}

Matrix4x4 Multiply(const Matrix4x4& m1, const Matrix4x4& m2) {
	Matrix4x4 result = {};
	for (int i = 0; i < 4; ++i) {
		for (int j = 0; j < 4; ++j) {
			result.m[i][j] = m1.m[i][0] * m2.m[0][j] + m1.m[i][1] * m2.m[1][j] + m1.m[i][2] * m2.m[2][j] + m1.m[i][3] * m2.m[3][j];
		}
	}
	return result;
}

Vector3 MultiplyVector3(const Vector3& v1, const Vector3& v2) { return {v1.x * v2.x, v1.y * v2.y, v1.z * v2.z}; }

Vector3 Add(const Vector3& v1, const Vector3& v2) {

	Vector3 result;

	result.x = v1.x + v2.x;
	result.y = v1.y + v2.y;
	result.z = v1.z + v2.z;
	return result;
}

// 3次元アフィン変換行列
Matrix4x4 MakeAffineMatrix(const Vector3& scale, const Vector3& rotate, const Vector3& translate) {

	Matrix4x4 result{};

	Matrix4x4 scaleMatrix{};
	scaleMatrix.m[0][0] = scale.x;
	scaleMatrix.m[0][1] = 0;
	scaleMatrix.m[0][2] = 0;
	scaleMatrix.m[0][3] = 0;
	scaleMatrix.m[1][0] = 0;
	scaleMatrix.m[1][1] = scale.y;
	scaleMatrix.m[1][2] = 0;
	scaleMatrix.m[1][3] = 0;
	scaleMatrix.m[2][0] = 0;
	scaleMatrix.m[2][1] = 0;
	scaleMatrix.m[2][2] = scale.z;
	scaleMatrix.m[2][3] = 0;
	scaleMatrix.m[3][0] = 0;
	scaleMatrix.m[3][1] = 0;
	scaleMatrix.m[3][2] = 0;
	scaleMatrix.m[3][3] = 1;

	// X軸回転行列
	Matrix4x4 rotateMatrixX = {};
	rotateMatrixX.m[0][0] = 1.0f;
	rotateMatrixX.m[0][1] = 0.0f;
	rotateMatrixX.m[0][2] = 0.0f;
	rotateMatrixX.m[0][3] = 0.0f;
	rotateMatrixX.m[1][0] = 0.0f;
	rotateMatrixX.m[1][1] = std::cos(rotate.x);
	rotateMatrixX.m[1][2] = std::sin(rotate.x);
	rotateMatrixX.m[1][3] = 0.0f;
	rotateMatrixX.m[2][0] = 0.0f;
	rotateMatrixX.m[2][1] = -std::sin(rotate.x);
	rotateMatrixX.m[2][2] = std::cos(rotate.x);
	rotateMatrixX.m[2][3] = 0.0f;
	rotateMatrixX.m[3][0] = 0.0f;
	rotateMatrixX.m[3][1] = 0.0f;
	rotateMatrixX.m[3][2] = 0.0f;
	rotateMatrixX.m[3][3] = 1.0f;

	// Y軸回転行列
	Matrix4x4 rotateMatrixY = {};
	rotateMatrixY.m[0][0] = std::cos(rotate.y);
	rotateMatrixY.m[0][1] = 0.0f;
	rotateMatrixY.m[0][2] = -std::sin(rotate.y);
	rotateMatrixY.m[0][3] = 0.0f;
	rotateMatrixY.m[1][0] = 0.0f;
	rotateMatrixY.m[1][1] = 1.0f;
	rotateMatrixY.m[1][2] = 0.0f;
	rotateMatrixY.m[1][3] = 0.0f;
	rotateMatrixY.m[2][0] = std::sin(rotate.y);
	rotateMatrixY.m[2][1] = 0.0f;
	rotateMatrixY.m[2][2] = std::cos(rotate.y);
	rotateMatrixY.m[2][3] = 0.0f;
	rotateMatrixY.m[3][0] = 0.0f;
	rotateMatrixY.m[3][1] = 0.0f;
	rotateMatrixY.m[3][2] = 0.0f;
	rotateMatrixY.m[3][3] = 1.0f;

	// Z軸回転行列
	Matrix4x4 rotateMatrixZ = {};
	rotateMatrixZ.m[0][0] = std::cos(rotate.z);
	rotateMatrixZ.m[0][1] = std::sin(rotate.z);
	rotateMatrixZ.m[0][2] = 0.0f;
	rotateMatrixZ.m[0][3] = 0.0f;
	rotateMatrixZ.m[1][0] = -std::sin(rotate.z);
	rotateMatrixZ.m[1][1] = std::cos(rotate.z);
	rotateMatrixZ.m[1][2] = 0.0f;
	rotateMatrixZ.m[1][3] = 0.0f;
	rotateMatrixZ.m[2][0] = 0.0f;
	rotateMatrixZ.m[2][1] = 0.0f;
	rotateMatrixZ.m[2][2] = 1.0f;
	rotateMatrixZ.m[2][3] = 0.0f;
	rotateMatrixZ.m[3][0] = 0.0f;
	rotateMatrixZ.m[3][1] = 0.0f;
	rotateMatrixZ.m[3][2] = 0.0f;
	rotateMatrixZ.m[3][3] = 1.0f;

	Matrix4x4 translateMatrix = {};
	translateMatrix.m[0][0] = 1;
	translateMatrix.m[0][1] = 0;
	translateMatrix.m[0][2] = 0;
	translateMatrix.m[0][3] = 0;
	translateMatrix.m[1][0] = 0;
	translateMatrix.m[1][1] = 1;
	translateMatrix.m[1][2] = 0;
	translateMatrix.m[1][3] = 0;
	translateMatrix.m[2][0] = 0;
	translateMatrix.m[2][1] = 0;
	translateMatrix.m[2][2] = 1;
	translateMatrix.m[2][3] = 0;
	translateMatrix.m[3][0] = translate.x;
	translateMatrix.m[3][1] = translate.y;
	translateMatrix.m[3][2] = translate.z;
	translateMatrix.m[3][3] = 1;

	// X、Y、Z軸回転行列の合成（Z→Y→X）
	Matrix4x4 rotateMatrixXYZ = {};
	rotateMatrixXYZ = Multiply(rotateMatrixX, Multiply(rotateMatrixY, rotateMatrixZ));

	result = Multiply(Multiply(scaleMatrix, rotateMatrixXYZ), translateMatrix);

	return result;
}

// 逆行列
Matrix4x4 Inverse(const Matrix4x4& m) {

	Matrix4x4 result{};

	float determinant =
	    m.m[0][0] * m.m[1][1] * m.m[2][2] * m.m[3][3] + m.m[0][0] * m.m[1][2] * m.m[2][3] * m.m[3][1] + m.m[0][0] * m.m[1][3] * m.m[2][1] * m.m[3][2] - m.m[0][0] * m.m[1][3] * m.m[2][2] * m.m[3][1] -
	    m.m[0][0] * m.m[1][2] * m.m[2][1] * m.m[3][3] - m.m[0][0] * m.m[1][1] * m.m[2][3] * m.m[3][2] - m.m[0][1] * m.m[1][0] * m.m[2][2] * m.m[3][3] - m.m[0][2] * m.m[1][0] * m.m[2][3] * m.m[3][1] -
	    m.m[0][3] * m.m[1][0] * m.m[2][1] * m.m[3][2] + m.m[0][3] * m.m[1][0] * m.m[2][2] * m.m[3][1] + m.m[0][2] * m.m[1][0] * m.m[2][1] * m.m[3][3] + m.m[0][1] * m.m[1][0] * m.m[2][3] * m.m[3][2] +
	    m.m[0][1] * m.m[1][2] * m.m[2][0] * m.m[3][3] + m.m[0][2] * m.m[1][3] * m.m[2][0] * m.m[3][1] + m.m[0][3] * m.m[1][1] * m.m[2][0] * m.m[3][2] - m.m[0][3] * m.m[1][2] * m.m[2][0] * m.m[3][1] -
	    m.m[0][2] * m.m[1][1] * m.m[2][0] * m.m[3][3] - m.m[0][1] * m.m[1][3] * m.m[2][0] * m.m[3][2] - m.m[0][1] * m.m[1][2] * m.m[2][3] * m.m[3][0] - m.m[0][2] * m.m[1][3] * m.m[2][1] * m.m[3][0] -
	    m.m[0][3] * m.m[1][1] * m.m[2][2] * m.m[3][0] + m.m[0][3] * m.m[1][2] * m.m[2][1] * m.m[3][0] + m.m[0][2] * m.m[1][1] * m.m[2][3] * m.m[3][0] + m.m[0][1] * m.m[1][3] * m.m[2][2] * m.m[3][0];

	float determinantRecp = 1.0f / determinant;

	assert(determinant != 0);

	result.m[0][0] = (m.m[1][1] * m.m[2][2] * m.m[3][3] + m.m[1][2] * m.m[2][3] * m.m[3][1] + m.m[1][3] * m.m[2][1] * m.m[3][2] - m.m[1][3] * m.m[2][2] * m.m[3][1] -
	                  m.m[1][2] * m.m[2][1] * m.m[3][3] - m.m[1][1] * m.m[2][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[0][1] = -(m.m[0][1] * m.m[2][2] * m.m[3][3] + m.m[0][2] * m.m[2][3] * m.m[3][1] + m.m[0][3] * m.m[2][1] * m.m[3][2] - m.m[0][3] * m.m[2][2] * m.m[3][1] -
	                   m.m[0][2] * m.m[2][1] * m.m[3][3] - m.m[0][1] * m.m[2][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[0][2] = (m.m[0][1] * m.m[1][2] * m.m[3][3] + m.m[0][2] * m.m[1][3] * m.m[3][1] + m.m[0][3] * m.m[1][1] * m.m[3][2] - m.m[0][3] * m.m[1][2] * m.m[3][1] -
	                  m.m[0][2] * m.m[1][1] * m.m[3][3] - m.m[0][1] * m.m[1][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[0][3] = -(m.m[0][1] * m.m[1][2] * m.m[2][3] + m.m[0][2] * m.m[1][3] * m.m[2][1] + m.m[0][3] * m.m[1][1] * m.m[2][2] - m.m[0][3] * m.m[1][2] * m.m[2][1] -
	                   m.m[0][2] * m.m[1][1] * m.m[2][3] - m.m[0][1] * m.m[1][3] * m.m[2][2]) *
	                 determinantRecp;

	result.m[1][0] = -(m.m[1][0] * m.m[2][2] * m.m[3][3] + m.m[1][2] * m.m[2][3] * m.m[3][0] + m.m[1][3] * m.m[2][0] * m.m[3][2] - m.m[1][3] * m.m[2][2] * m.m[3][0] -
	                   m.m[1][2] * m.m[2][0] * m.m[3][3] - m.m[1][0] * m.m[2][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[1][1] = (m.m[0][0] * m.m[2][2] * m.m[3][3] + m.m[0][2] * m.m[2][3] * m.m[3][0] + m.m[0][3] * m.m[2][0] * m.m[3][2] - m.m[0][3] * m.m[2][2] * m.m[3][0] -
	                  m.m[0][2] * m.m[2][0] * m.m[3][3] - m.m[0][0] * m.m[2][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[1][2] = -(m.m[0][0] * m.m[1][2] * m.m[3][3] + m.m[0][2] * m.m[1][3] * m.m[3][0] + m.m[0][3] * m.m[1][0] * m.m[3][2] - m.m[0][3] * m.m[1][2] * m.m[3][0] -
	                   m.m[0][2] * m.m[1][0] * m.m[3][3] - m.m[0][0] * m.m[1][3] * m.m[3][2]) *
	                 determinantRecp;
	result.m[1][3] = (m.m[0][0] * m.m[1][2] * m.m[2][3] + m.m[0][2] * m.m[1][3] * m.m[2][0] + m.m[0][3] * m.m[1][0] * m.m[2][2] - m.m[0][3] * m.m[1][2] * m.m[2][0] -
	                  m.m[0][2] * m.m[1][0] * m.m[2][3] - m.m[0][0] * m.m[1][3] * m.m[2][2]) *
	                 determinantRecp;

	result.m[2][0] = (m.m[1][0] * m.m[2][1] * m.m[3][3] + m.m[1][1] * m.m[2][3] * m.m[3][0] + m.m[1][3] * m.m[2][0] * m.m[3][1] - m.m[1][3] * m.m[2][1] * m.m[3][0] -
	                  m.m[1][1] * m.m[2][0] * m.m[3][3] - m.m[1][0] * m.m[2][3] * m.m[3][1]) *
	                 determinantRecp;
	result.m[2][1] = -(m.m[0][0] * m.m[2][1] * m.m[3][3] + m.m[0][1] * m.m[2][3] * m.m[3][0] + m.m[0][3] * m.m[2][0] * m.m[3][1] - m.m[0][3] * m.m[2][1] * m.m[3][0] -
	                   m.m[0][1] * m.m[2][0] * m.m[3][3] - m.m[0][0] * m.m[2][3] * m.m[3][1]) *
	                 determinantRecp;
	result.m[2][2] = (m.m[0][0] * m.m[1][1] * m.m[3][3] + m.m[0][1] * m.m[1][3] * m.m[3][0] + m.m[0][3] * m.m[1][0] * m.m[3][1] - m.m[0][3] * m.m[1][1] * m.m[3][0] -
	                  m.m[0][1] * m.m[1][0] * m.m[3][3] - m.m[0][0] * m.m[1][3] * m.m[3][1]) *
	                 determinantRecp;
	result.m[2][3] = -(m.m[0][0] * m.m[1][1] * m.m[2][3] + m.m[0][1] * m.m[1][3] * m.m[2][0] + m.m[0][3] * m.m[1][0] * m.m[2][1] - m.m[0][3] * m.m[1][1] * m.m[2][0] -
	                   m.m[0][1] * m.m[1][0] * m.m[2][3] - m.m[0][0] * m.m[1][3] * m.m[2][1]) *
	                 determinantRecp;

	result.m[3][0] = -(m.m[1][0] * m.m[2][1] * m.m[3][2] + m.m[1][1] * m.m[2][2] * m.m[3][0] + m.m[1][2] * m.m[2][0] * m.m[3][1] - m.m[1][2] * m.m[2][1] * m.m[3][0] -
	                   m.m[1][1] * m.m[2][0] * m.m[3][2] - m.m[1][0] * m.m[2][2] * m.m[3][1]) *
	                 determinantRecp;
	result.m[3][1] = (m.m[0][0] * m.m[2][1] * m.m[3][2] + m.m[0][1] * m.m[2][2] * m.m[3][0] + m.m[0][2] * m.m[2][0] * m.m[3][1] - m.m[0][2] * m.m[2][1] * m.m[3][0] -
	                  m.m[0][1] * m.m[2][0] * m.m[3][2] - m.m[0][0] * m.m[2][2] * m.m[3][1]) *
	                 determinantRecp;
	result.m[3][2] = -(m.m[0][0] * m.m[1][1] * m.m[3][2] + m.m[0][1] * m.m[1][2] * m.m[3][0] + m.m[0][2] * m.m[1][0] * m.m[3][1] - m.m[0][2] * m.m[1][1] * m.m[3][0] -
	                   m.m[0][1] * m.m[1][0] * m.m[3][2] - m.m[0][0] * m.m[1][2] * m.m[3][1]) *
	                 determinantRecp;
	result.m[3][3] = (m.m[0][0] * m.m[1][1] * m.m[2][2] + m.m[0][1] * m.m[1][2] * m.m[2][0] + m.m[0][2] * m.m[1][0] * m.m[2][1] - m.m[0][2] * m.m[1][1] * m.m[2][0] -
	                  m.m[0][1] * m.m[1][0] * m.m[2][2] - m.m[0][0] * m.m[1][2] * m.m[2][1]) *
	                 determinantRecp;

	return result;
}

// 透視投影行列
Matrix4x4 MakePerspectiveFovMatrix(float fovY, float aspectRatio, float nearClip, float farClip) {

	Matrix4x4 result = {};
	result.m[0][0] = 1 / std::tan(fovY / 2) / aspectRatio;
	result.m[0][1] = 0;
	result.m[0][2] = 0;
	result.m[0][3] = 0;
	result.m[1][0] = 0;
	result.m[1][1] = 1 / std::tan(fovY / 2);
	result.m[1][2] = 0;
	result.m[1][3] = 0;
	result.m[2][0] = 0;
	result.m[2][1] = 0;
	result.m[2][2] = farClip / (farClip - nearClip);
	result.m[2][3] = 1;
	result.m[3][0] = 0;
	result.m[3][1] = 0;
	result.m[3][2] = (-nearClip * farClip) / (farClip - nearClip);
	result.m[3][3] = 0;
	return result;
}

// ビューポート変換行列
Matrix4x4 MakeViewportMatrix(float left, float top, float width, float height, float minDepth, float maxDepth) {

	Matrix4x4 result = {};
	result.m[0][0] = width / 2;
	result.m[0][1] = 0;
	result.m[0][2] = 0;
	result.m[0][3] = 0;
	result.m[1][0] = 0;
	result.m[1][1] = -height / 2;
	result.m[1][2] = 0;
	result.m[1][3] = 0;
	result.m[2][0] = 0;
	result.m[2][1] = 0;
	result.m[2][2] = maxDepth - minDepth;
	result.m[2][3] = 0;
	result.m[3][0] = left + width / 2;
	result.m[3][1] = top + height / 2;
	result.m[3][2] = minDepth;
	result.m[3][3] = 1;
	return result;
}

// 座標変換
Vector3 Transform(const Vector3& vector, const Matrix4x4& matrix) {

	Vector3 result;

	result.x = vector.x * matrix.m[0][0] + vector.y * matrix.m[1][0] + vector.z * matrix.m[2][0] + 1.0f * matrix.m[3][0];
	result.y = vector.x * matrix.m[0][1] + vector.y * matrix.m[1][1] + vector.z * matrix.m[2][1] + 1.0f * matrix.m[3][1];
	result.z = vector.x * matrix.m[0][2] + vector.y * matrix.m[1][2] + vector.z * matrix.m[2][2] + 1.0f * matrix.m[3][2];
	float w = vector.x * matrix.m[0][3] + vector.y * matrix.m[1][3] + vector.z * matrix.m[2][3] + 1.0f * matrix.m[3][3];
	result.x /= w;
	result.y /= w;
	result.z /= w;

	return result;
}

// 距離
float Length(const Vector3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

// 正規化
Vector3 Normalize(const Vector3& v) {
	float len = Length(v);
	if (len == 0.0f)
		return {0.0f, 0.0f, 0.0f}; // ゼロ割対策
	return {v.x / len, v.y / len, v.z / len};
}

// 内積
float Dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// 外積
Vector3 Cross(const Vector3& a, const Vector3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

Vector3 Subtract(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

// 回転行列
Matrix4x4 MakeRotateMatrix(const Vector3& axis, float angle) {
	Matrix4x4 result = {};
	float c = std::cos(angle);
	float s = std::sin(angle);
	float t = 1 - c;
	Vector3 n = Normalize(axis);
	result.m[0][0] = t * n.x * n.x + c;
	result.m[0][1] = t * n.x * n.y + s * n.z;
	result.m[0][2] = t * n.x * n.z - s * n.y;
	result.m[0][3] = 0.0f;
	result.m[1][0] = t * n.x * n.y - s * n.z;
	result.m[1][1] = t * n.y * n.y + c;
	result.m[1][2] = t * n.y * n.z + s * n.x;
	result.m[1][3] = 0.0f;
	result.m[2][0] = t * n.x * n.z + s * n.y;
	result.m[2][1] = t * n.y * n.z - s * n.x;
	result.m[2][2] = t * n.z * n.z + c;
	result.m[2][3] = 0.0f;
	result.m[3][0] = 0.0f;
	result.m[3][1] = 0.0f;
	result.m[3][2] = 0.0f;
	result.m[3][3] = 1.0f;
	return result;
}

// 単位行列
Matrix4x4 MakeIdentityMatrix() {
	Matrix4x4 result = {};
	result.m[0][0] = 1.0f;
	result.m[0][1] = 0.0f;
	result.m[0][2] = 0.0f;
	result.m[0][3] = 0.0f;
	result.m[1][0] = 0.0f;
	result.m[1][1] = 1.0f;
	result.m[1][2] = 0.0f;
	result.m[1][3] = 0.0f;
	result.m[2][0] = 0.0f;
	result.m[2][1] = 0.0f;
	result.m[2][2] = 1.0f;
	result.m[2][3] = 0.0f;
	result.m[3][0] = 0.0f;
	result.m[3][1] = 0.0f;
	result.m[3][2] = 0.0f;
	result.m[3][3] = 1.0f;
	return result;
}

// ある方向ベクトルから別の方向ベクトルへ向ける回転行列
Matrix4x4 DirectionToDirection(const Vector3& from, const Vector3& to) {
	Vector3 f = Normalize(from);
	Vector3 t = Normalize(to);
	float cosTheta = std::clamp(Dot(f, t), -1.0f, 1.0f);
	if (cosTheta >= 1.0f) {
		// 同じ方向の場合、単位行列を返す
		return MakeIdentityMatrix();
	} else if (cosTheta <= -1.0f) {
		// 逆方向の場合、任意の垂直な軸で180度回転
		Vector3 arbitraryAxis = {1.0f, 0.0f, 0.0f};
		if (std::abs(f.x) > 0.9f) {
			arbitraryAxis = {0.0f, 1.0f, 0.0f};
		}
		Vector3 rotationAxis = Normalize(Cross(f, arbitraryAxis));
		return MakeRotateMatrix(rotationAxis, static_cast<float>(M_PI));
	} else {
		Vector3 rotationAxis = Normalize(Cross(f, t));
		float angle = std::acos(cosTheta);
		return MakeRotateMatrix(rotationAxis, angle);
	}
}

// クォータニオンの積
Quaternion Multiply(const Quaternion& lhs, const Quaternion& rhs) {
	Quaternion result;
	result.w = lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z;
	result.x = lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y;
	result.y = lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x;
	result.z = lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w;
	return result;
}

// 単位クォータニオンを返す
Quaternion IdentityQuaternion() {
	Quaternion result;
	result.w = 1.0f;
	result.x = 0.0f;
	result.y = 0.0f;
	result.z = 0.0f;
	return result;
}

// 共役クォータニオンを返す
Quaternion Conjugate(const Quaternion& quaternion) {
	Quaternion result;
	result.w = quaternion.w;
	result.x = -quaternion.x;
	result.y = -quaternion.y;
	result.z = -quaternion.z;
	return result;
}

// クォータニオンのnormを返す
float Norm(const Quaternion& quaternion) { return std::sqrt(quaternion.w * quaternion.w + quaternion.x * quaternion.x + quaternion.y * quaternion.y + quaternion.z * quaternion.z); }

// 正規化したクォータニオンを返す
Quaternion Normalize(const Quaternion& quaternion) {
	float norm = Norm(quaternion);
	Quaternion result;
	result.w = quaternion.w / norm;
	result.x = quaternion.x / norm;
	result.y = quaternion.y / norm;
	result.z = quaternion.z / norm;
	return result;
}

// 逆クォータニオンを返す
Quaternion Inverse(const Quaternion& quaternion) {
	Quaternion conjugate = Conjugate(quaternion);
	float normSquared = quaternion.w * quaternion.w + quaternion.x * quaternion.x + quaternion.y * quaternion.y + quaternion.z * quaternion.z;
	Quaternion result;
	result.w = conjugate.w / normSquared;
	result.x = conjugate.x / normSquared;
	result.y = conjugate.y / normSquared;
	result.z = conjugate.z / normSquared;
	return result;
}

// 任意軸回転を表すクォータニオンの生成
Quaternion MakeRotateAxisAngleQuaternion(const Vector3& axis, float angle) {
	Vector3 n = Normalize(axis);
	float halfAngle = angle / 2.0f;
	Quaternion result;
	result.w = std::cos(halfAngle);
	result.x = n.x * std::sin(halfAngle);
	result.y = n.y * std::sin(halfAngle);
	result.z = n.z * std::sin(halfAngle);
	return result;
}

// ベクトルをクォータニオンで回転させた結果のベクトルを求める
Vector3 RotateVector(const Vector3& vector, const Quaternion& quaternion) {
	Quaternion p;
	p.w = 0.0f;
	p.x = vector.x;
	p.y = vector.y;
	p.z = vector.z;
	Quaternion qConjugate = Conjugate(quaternion);
	Quaternion rotatedP = Multiply(Multiply(quaternion, p), qConjugate);
	Vector3 result;
	result.x = rotatedP.x;
	result.y = rotatedP.y;
	result.z = rotatedP.z;
	return result;
}

// クォータニオンから回転行列を求める
Matrix4x4 MakeRotateQuaternionToMatrix(const Quaternion& quaternion) {
	Matrix4x4 result = {};
	float w = quaternion.w;
	float x = quaternion.x;
	float y = quaternion.y;
	float z = quaternion.z;
	result.m[0][0] = 1 - 2 * (y * y + z * z);
	result.m[0][1] = 2 * (x * y + z * w);
	result.m[0][2] = 2 * (x * z - y * w);
	result.m[0][3] = 0.0f;
	result.m[1][0] = 2 * (x * y - z * w);
	result.m[1][1] = 1 - 2 * (x * x + z * z);
	result.m[1][2] = 2 * (y * z + x * w);
	result.m[1][3] = 0.0f;
	result.m[2][0] = 2 * (x * z + y * w);
	result.m[2][1] = 2 * (y * z - x * w);
	result.m[2][2] = 1 - 2 * (x * x + y * y);
	result.m[2][3] = 0.0f;
	result.m[3][0] = 0.0f;
	result.m[3][1] = 0.0f;
	result.m[3][2] = 0.0f;
	result.m[3][3] = 1.0f;
	return result;
}

// クォータニオンの正規化
Quaternion QNormalize(const Quaternion& quaternion) {
	float norm = std::sqrt(quaternion.w * quaternion.w + quaternion.x * quaternion.x + quaternion.y * quaternion.y + quaternion.z * quaternion.z);
	if (norm == 0.0f) {
		return {0.0f, 0.0f, 0.0f, 0.0f}; // ゼロ割対策
	}
	return {quaternion.x / norm, quaternion.y / norm, quaternion.z / norm, quaternion.w / norm};
}

// 球面線形補間
Quaternion Slerp(const Quaternion& q1, const Quaternion& q2, float t) {
	Quaternion q1n = QNormalize(q1);
	Quaternion q2n = QNormalize(q2);
	float dot = q1n.w * q2n.w + q1n.x * q2n.x + q1n.y * q2n.y + q1n.z * q2n.z;
	if (dot < 0.0f) {
		q2n.w = -q2n.w;
		q2n.x = -q2n.x;
		q2n.y = -q2n.y;
		q2n.z = -q2n.z;
		dot = -dot;
	}
	const float DOT_THRESHOLD = 0.9995f;
	if (dot > DOT_THRESHOLD) {
		Quaternion result;
		result.w = q1n.w + t * (q2n.w - q1n.w);
		result.x = q1n.x + t * (q2n.x - q1n.x);
		result.y = q1n.y + t * (q2n.y - q1n.y);
		result.z = q1n.z + t * (q2n.z - q1n.z);
		return QNormalize(result);
	}
	float theta_0 = std::acos(dot);
	float theta = theta_0 * t;
	float sin_theta = std::sin(theta);
	float sin_theta_0 = std::sin(theta_0);
	float s0 = std::cos(theta) - dot * sin_theta / sin_theta_0;
	float s1 = sin_theta / sin_theta_0;
	Quaternion result;
	result.w = s0 * q1n.w + s1 * q2n.w;
	result.x = s0 * q1n.x + s1 * q2n.x;
	result.y = s0 * q1n.y + s1 * q2n.y;
	result.z = s0 * q1n.z + s1 * q2n.z;
	return result;
}

// Windowsアプリでのエントリーポイント(main関数)
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {

	// ライブラリの初期化
	Novice::Initialize(kWindowTitle, 1280, 720);

	// キー入力結果を受け取る箱
	char keys[256] = {0};
	char preKeys[256] = {0};

	Quaternion rotation0 = MakeRotateAxisAngleQuaternion({0.71f, 0.71f, 0.0f},0.3f);
	Quaternion rotation1 = MakeRotateAxisAngleQuaternion({0.71f, 0.0f, 0.71f}, 3.141592f);

	Quaternion interpolate0 = Slerp(rotation0, rotation1, 0.0f);
	Quaternion interpolate1 = Slerp(rotation0, rotation1, 0.3f);
	Quaternion interpolate2 = Slerp(rotation0, rotation1, 0.5f);
	Quaternion interpolate3 = Slerp(rotation0, rotation1, 0.7f);
	Quaternion interpolate4 = Slerp(rotation0, rotation1, 1.0f);


	// ウィンドウの×ボタンが押されるまでループ
	while (Novice::ProcessMessage() == 0) {
		// フレームの開始
		Novice::BeginFrame();

		// キー入力を受け取る
		memcpy(preKeys, keys, 256);
		Novice::GetHitKeyStateAll(keys);

		///
		/// ↓更新処理ここから
		///
		
		QuaternionScreenPrintf(0, kRowHeight * 0, interpolate0, "interpolate0 ");
		QuaternionScreenPrintf(0, kRowHeight * 1, interpolate1, "interpolate1 ");
		QuaternionScreenPrintf(0, kRowHeight * 2, interpolate2, "interpolate2 ");
		QuaternionScreenPrintf(0, kRowHeight * 3, interpolate3, "interpolate3 ");
		QuaternionScreenPrintf(0, kRowHeight * 4, interpolate4, "interpolate4 ");

		///
		/// ↑更新処理ここまで
		///

		///
		/// ↓描画処理ここから
		///

		///
		/// ↑描画処理ここまで
		///

		// フレームの終了
		Novice::EndFrame();

		// ESCキーが押されたらループを抜ける
		if (preKeys[DIK_ESCAPE] == 0 && keys[DIK_ESCAPE] != 0) {
			break;
		}
	}

	// ライブラリの終了
	Novice::Finalize();
	return 0;
}
