#pragma once
// Minimal dense linear algebra for the trajectory solver.

#include <vector>

namespace mp {

struct Matrix {
    int rows = 0, cols = 0;
    std::vector<double> a;
    Matrix() = default;
    Matrix(int r, int c) : rows(r), cols(c), a(static_cast<size_t>(r) * c, 0.0) {}
    double& operator()(int i, int j) { return a[static_cast<size_t>(i) * cols + j]; }
    double operator()(int i, int j) const { return a[static_cast<size_t>(i) * cols + j]; }
    static Matrix identity(int n);
};

Matrix operator*(const Matrix& A, const Matrix& B);
Matrix transpose(const Matrix& A);
Matrix solve(Matrix A, Matrix B);  // A X = B by Gaussian elimination with partial pivoting

}  // namespace mp
