#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

// Cholesky factor of a symmetric positive definite matrix, row after row, in its lower triangle.
// False when the matrix is not positive definite.
inline bool factorSymmetric(std::vector<double>& matrix, size_t size) {
    for (size_t column = 0; column < size; ++column) {
        double* const pivotRow = &matrix[column * size];
        double pivot = pivotRow[column];
        for (size_t k = 0; k < column; ++k) {
            pivot -= pivotRow[k] * pivotRow[k];
        }
        if (!(pivot > 0.0)) {
            return false;
        }
        pivotRow[column] = std::sqrt(pivot);
        for (size_t row = column + 1; row < size; ++row) {
            double* const at = &matrix[row * size];
            double value = at[column];
            for (size_t k = 0; k < column; ++k) {
                value -= at[k] * pivotRow[k];
            }
            at[column] = value / pivotRow[column];
        }
    }
    return true;
}

// Solves factor * x = values in place, for `count` right sides stored next to each other.
inline void solveLower(const std::vector<double>& factor, size_t size, std::vector<double>& values, size_t count) {
    for (size_t row = 0; row < size; ++row) {
        double* const own = &values[row * count];
        for (size_t k = 0; k < row; ++k) {
            const double share = factor[row * size + k];
            const double* const other = &values[k * count];
            for (size_t side = 0; side < count; ++side) {
                own[side] -= share * other[side];
            }
        }
        for (size_t side = 0; side < count; ++side) {
            own[side] /= factor[row * size + row];
        }
    }
}

// Solves transposed(factor) * x = values in place, for one right side.
inline void solveUpper(const std::vector<double>& factor, size_t size, std::vector<double>& values) {
    for (size_t row = size; row-- > 0;) {
        for (size_t k = row + 1; k < size; ++k) {
            values[row] -= factor[k * size + row] * values[k];
        }
        values[row] /= factor[row * size + row];
    }
}

// Element (at, at) of the inverse of the matrix the factor belongs to: the variance of that unknown.
inline double inverseAt(const std::vector<double>& factor, size_t size, size_t at) {
    std::vector<double> unit(size, 0.0);
    unit[at] = 1.0;
    solveLower(factor, size, unit, 1);
    double sum = 0.0;
    for (const double value : unit) {
        sum += value * value;
    }
    return sum;
}
