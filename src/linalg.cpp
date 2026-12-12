#include "mp/linalg.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace mp {

Matrix Matrix::identity(int n) {
    Matrix I(n, n);
    for (int i = 0; i < n; ++i) I(i, i) = 1.0;
    return I;
}

Matrix operator*(const Matrix& A, const Matrix& B) {
    if (A.cols != B.rows) throw std::invalid_argument("matmul: shape mismatch");
    Matrix C(A.rows, B.cols);
    for (int i = 0; i < A.rows; ++i)
        for (int k = 0; k < A.cols; ++k) {
            const double a = A(i, k);
            if (a == 0.0) continue;
            for (int j = 0; j < B.cols; ++j) C(i, j) += a * B(k, j);
        }
    return C;
}

Matrix transpose(const Matrix& A) {
    Matrix T(A.cols, A.rows);
    for (int i = 0; i < A.rows; ++i)
        for (int j = 0; j < A.cols; ++j) T(j, i) = A(i, j);
    return T;
}

Matrix solve(Matrix A, Matrix B) {
    const int n = A.rows;
    if (A.cols != n || B.rows != n) throw std::invalid_argument("solve: shape mismatch");
    for (int c = 0; c < n; ++c) {
        int p = c;
        for (int r = c + 1; r < n; ++r)
            if (std::abs(A(r, c)) > std::abs(A(p, c))) p = r;
        if (std::abs(A(p, c)) < 1e-300) throw std::runtime_error("solve: singular matrix");
        if (p != c) {
            for (int j = 0; j < n; ++j) std::swap(A(c, j), A(p, j));
            for (int j = 0; j < B.cols; ++j) std::swap(B(c, j), B(p, j));
        }
        for (int r = c + 1; r < n; ++r) {
            const double f = A(r, c) / A(c, c);
            if (f == 0.0) continue;
            for (int j = c; j < n; ++j) A(r, j) -= f * A(c, j);
            for (int j = 0; j < B.cols; ++j) B(r, j) -= f * B(c, j);
        }
    }
    for (int c = n - 1; c >= 0; --c)
        for (int j = 0; j < B.cols; ++j) {
            double s = B(c, j);
            for (int k = c + 1; k < n; ++k) s -= A(c, k) * B(k, j);
            B(c, j) = s / A(c, c);
        }
    return B;
}

}  // namespace mp
