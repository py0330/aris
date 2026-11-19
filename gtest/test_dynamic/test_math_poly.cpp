#include <gtest/gtest.h>

#include <limits>

#include <aris/dynamic/dynamic.hpp>

namespace {

constexpr double kTol = 1e-10;

TEST(Poly, Poly3) {
	using namespace aris::dynamic;

	{
		double k[4]{ 1, 0, 0, -1 };
		double x[3]{ 1 };
		double result[6];

		aris::Size root_num;
		s_poly3_solve(k[0], k[1], k[2], k[3], &root_num, result);

		EXPECT_EQ(root_num, 1);
		EXPECT_TRUE(s_is_equal(1, 1, result, x, kTol));
	}
	{
		double k[4]{ 1, 1, 0, -2 };
		double x[3]{ 1 };
		double result[6];

		aris::Size root_num;
		s_poly3_solve(k[0], k[1], k[2], k[3], &root_num, result);

		EXPECT_EQ(root_num, 1);
		EXPECT_TRUE(s_is_equal(1, 1, result, x, kTol));
	}
	{
		double k[4]{ 1, -3, -8, -10 };
		double x[3]{ 5 };
		double result[6];

		aris::Size root_num;
		s_poly3_solve(k[0], k[1], k[2], k[3], &root_num, result);

		EXPECT_EQ(root_num, 1);
		EXPECT_TRUE(s_is_equal(1, 1, result, x, kTol));
	}
	{
		double k[4]{ 1, -3, -13, 15 };
		double x[3]{ -3, 1, 5 };
		double result[6];

		aris::Size root_num;
		s_poly3_solve(k[0], k[1], k[2], k[3], &root_num, result);

		EXPECT_EQ(root_num, 3);
		EXPECT_TRUE(s_is_equal(1, 1, result, x, kTol));
	}
	{
		double k[4]{ -1, 3, 13, -15 };
		double x[3]{ -3, 1, 5 };
		double result[6];

		aris::Size root_num;
		s_poly3_solve(k[0], k[1], k[2], k[3], &root_num, result);

		EXPECT_EQ(root_num, 3);
		EXPECT_TRUE(s_is_equal(1, 1, result, x, kTol));
	}
}

TEST(Poly, Polyn) {
	using namespace aris::dynamic;

	double k[7]{ 0.3, -0.5, 1.2, 2.6, 6, -3.2, 0.2 };
	double x[6]{ 0.0727452285777216, 0.374341805701567 };
	double mem[36], result[6];

	aris::Size root_num;
	s_poly_solve(6, k, &root_num, result, mem);

	EXPECT_EQ(root_num, 2);
	EXPECT_TRUE(s_is_equal(1, 2, result, x, kTol));
}

TEST(Poly, PolyRepeatedRoots) {
	using namespace aris::dynamic;

	// 二重实根：友矩阵为亏损矩阵，QR 迭代无法把次对角压到 0，
	// 曾被误判为共轭复根而把二重根丢掉。验证 s_poly_solve 现在能返回重复实根。
	{
		double k[5]{ 1, -2, -4.75, 5.75, -1.5 };   // (x+2)(x-3)(x-0.5)^2
		double x[4]{ -2, 0.5, 0.5, 3 };
		double mem[16], result[4];
		aris::Size root_num = 0;
		EXPECT_EQ(s_poly_solve(4, k, &root_num, result, mem), 0);
		EXPECT_EQ(root_num, 4);
		EXPECT_TRUE(s_is_equal(1, 4, result, x, 1e-5));
	}
	{
		double k[4]{ 1, -3, 0, 4 };                // (x+1)(x-2)^2
		double x[3]{ -1, 2, 2 };
		double mem[9], result[3];
		aris::Size root_num = 0;
		EXPECT_EQ(s_poly_solve(3, k, &root_num, result, mem), 0);
		EXPECT_EQ(root_num, 3);
		EXPECT_TRUE(s_is_equal(1, 3, result, x, 1e-5));
	}
	{
		double k[5]{ 1, 0, -2, 0, 1 };             // (x-1)^2(x+1)^2
		double x[4]{ -1, -1, 1, 1 };
		double mem[16], result[4];
		aris::Size root_num = 0;
		EXPECT_EQ(s_poly_solve(4, k, &root_num, result, mem), 0);
		EXPECT_EQ(root_num, 4);
		EXPECT_TRUE(s_is_equal(1, 4, result, x, 1e-5));
	}
	{
		double k[5]{ 1, 1, -9, 11, -4 };          // (x-1)^3(x+4)，三重根，精度 ~eps^(1/3)
		double x[4]{ -4, 1, 1, 1 };
		double mem[16], result[4];
		aris::Size root_num = 0;
		EXPECT_EQ(s_poly_solve(4, k, &root_num, result, mem), 0);
		EXPECT_EQ(root_num, 4);
		EXPECT_TRUE(s_is_equal(1, 4, result, x, 1e-4));
	}
	{
		double k[5]{ 1, -4, 6, -4, 1 };           // (x-1)^4，四重根，精度 ~eps^(1/4)
		double x[4]{ 1, 1, 1, 1 };
		double mem[16], result[4];
		aris::Size root_num = 0;
		EXPECT_EQ(s_poly_solve(4, k, &root_num, result, mem), 0);
		EXPECT_EQ(root_num, 4);
		EXPECT_TRUE(s_is_equal(1, 4, result, x, 5e-4));
	}
}

TEST(Poly, PolyIeq) {
	using namespace aris::dynamic;

	{
		const double p1[]{ 1, 2, -1, 4, 8, -3, 2 };
		const double p2[]{ 3, 11, -15, 4 };

		double x[6]{ -std::numeric_limits<double>::infinity(), -4.77280128827758,
			-2.42023309482179, -1.60698712975347,
			0.39020938729981, 0.715925234311104 };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(6, 3, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 3);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}

	{
		const double p1[]{ 0, 1, 2, -1, 4, 8, -3, 2 };
		const double p2[]{ 0, 3, 11, -15, 4 };

		double x[6]{ -std::numeric_limits<double>::infinity(), -4.77280128827758,
			-2.42023309482179, -1.60698712975347,
			0.39020938729981, 0.715925234311104 };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(7, 4, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 3);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}

	{
		const double p1[]{ 0, 1 };
		const double p2[]{ 0, 1 };

		double x[6]{ -std::numeric_limits<double>::infinity(), -4.77280128827758,
			-2.42023309482179, -1.60698712975347,
			0.39020938729981, 0.715925234311104 };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(1, 1, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 0);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}

	{
		const double p1[]{ 0, -1 };
		const double p2[]{ 0, 1 };

		double x[6]{ -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity() };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(1, 1, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 1);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}

	{
		const double p1[]{ 0, -1 };
		const double p2[]{ 0, 0 };

		double x[6]{ -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity() };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(1, 1, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 0);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}

	{
		const double p1[]{ 0, -1 };
		const double p2[]{ 0, 0 };

		double x[6]{ -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity() };
		double mem[36], result[6];

		aris::Size solution_num;
		s_poly_ieq_solve(1, 1, p1, p2, &solution_num, result, mem);

		EXPECT_EQ(solution_num, 0);
		EXPECT_TRUE(s_is_equal(1, solution_num * 2, result, x, kTol));
	}
}

TEST(Poly, PolyConv) {
	using namespace aris::dynamic;

	const double p1[]{ 1, 2, -1, 4, 8, -3, 2 };
	const double p2[]{ 3, 11, -15, 4 };

	double x[10]{ 3.0, 17.0, 4.0, -25.0, 91.0, 15, -131, 99, -42, 8.000000 };
	double result[10];

	s_conv(6, 3, p1, p2, result);

	EXPECT_TRUE(s_is_equal(1, 10, result, x, kTol));
}

} // namespace
