#pragma once
// symmetric 3x3 eigen decomposition, shared by the engines

#include <algorithm>
#include <cmath>

namespace slamnrm
{
//! symmetric 3x3 eigen decomposition (cyclic Jacobi). Eigenvalues ascending, eigenvectors in columns.
inline void eigenSym3(const double A_in[3][3], double w[3], double V[3][3])
{
	double A[3][3];
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
		{
			A[i][j] = A_in[i][j];
			V[i][j] = (i == j) ? 1.0 : 0.0;
		}
	for (int sweep = 0; sweep < 50; ++sweep)
	{
		double off = std::fabs(A[0][1]) + std::fabs(A[0][2]) + std::fabs(A[1][2]);
		double diag = std::fabs(A[0][0]) + std::fabs(A[1][1]) + std::fabs(A[2][2]);
		if (off <= 1e-15 * diag || off == 0.0)
			break;
		for (int p = 0; p < 2; ++p)
			for (int q = p + 1; q < 3; ++q)
			{
				if (A[p][q] == 0.0)
					continue;
				double theta = (A[q][q] - A[p][p]) / (2.0 * A[p][q]);
				double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
				double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
				for (int k = 0; k < 3; ++k)
				{
					double akp = A[k][p], akq = A[k][q];
					A[k][p] = c * akp - s * akq;
					A[k][q] = s * akp + c * akq;
				}
				for (int k = 0; k < 3; ++k)
				{
					double apk = A[p][k], aqk = A[q][k];
					A[p][k] = c * apk - s * aqk;
					A[q][k] = s * apk + c * aqk;
				}
				for (int k = 0; k < 3; ++k)
				{
					double vkp = V[k][p], vkq = V[k][q];
					V[k][p] = c * vkp - s * vkq;
					V[k][q] = s * vkp + c * vkq;
				}
			}
	}
	int order[3] = {0, 1, 2};
	std::sort(order, order + 3, [&](int a, int b) { return A[a][a] < A[b][b]; });
	double Vs[3][3];
	for (int j = 0; j < 3; ++j)
	{
		w[j] = A[order[j]][order[j]];
		for (int i = 0; i < 3; ++i)
			Vs[i][j] = V[i][order[j]];
	}
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			V[i][j] = Vs[i][j];
}

} // namespace slamnrm
