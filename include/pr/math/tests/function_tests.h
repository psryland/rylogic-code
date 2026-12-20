//*****************************************************************************
// Maths library
//  Copyright (c) Rylogic Ltd 2002
//*****************************************************************************
#pragma once
#include "pr/math/math.h"

#if PR_UNITTESTS
#include "pr/common/unittests.h"

namespace
{
	// Minimal trait-backed 1x1 types keep the generic Scale helper honest for the smallest rank-2 matrix.
	template <typename T> struct ExtVec1 { T x; };
	template <typename T> struct ExtMat1x1 { ExtVec1<T> x; };
}

namespace pr::math
{
	template <typename T> struct vector_traits<ExtVec1<T>>
		: vector_traits_base<T, T, 1>
		, vector_access_member<ExtVec1<T>, T, 1>
	{
		template <ScalarType S> using rebind = ExtVec1<S>;
	};
	template <typename T> struct vector_traits<ExtMat1x1<T>>
		: vector_traits_base<T, ExtVec1<T>, 1>
		, vector_access_member<ExtMat1x1<T>, ExtVec1<T>, 1>
	{
		template <ScalarType S> using rebind = ExtMat1x1<S>;
	};
}

namespace pr::math::tests
{
	PRUnitTestClass(FunctionTests)
	{
		// Notes:
		//  - Tests for functions in functions.h
		//  - Tests are ordered to match the function order in functions.h

		template <VectorType Vec> static constexpr bool Eql(Vec lhs, Vec rhs)
		{
			using vt = vector_traits<Vec>;

			if constexpr (std::floating_point<typename vt::element_t>)
				return FEql(lhs, rhs);
			else
				return All(lhs == rhs);
		};

		// Returns the expected nearest integer square root of the largest representable value for each tested scalar width.
		template <std::integral S> static constexpr S ExpectedMaxISqrt()
		{
			if constexpr (std::signed_integral<S>)
			{
				if constexpr (sizeof(S) == 1)
				{
					return S(11);
				}
				if constexpr (sizeof(S) == 2)
				{
					return S(181);
				}
				if constexpr (sizeof(S) == 4)
				{
					return S(46341);
				}
				if constexpr (sizeof(S) == 8)
				{
					return S(3037000500LL);
				}
			}
			else
			{
				if constexpr (sizeof(S) == 1)
				{
					return S(16);
				}
				if constexpr (sizeof(S) == 2)
				{
					return S(256);
				}
				if constexpr (sizeof(S) == 4)
				{
					return S(65536);
				}
				if constexpr (sizeof(S) == 8)
				{
					return S(4294967296ULL);
				}
			}

			static_assert(sizeof(S) == 1 || sizeof(S) == 2 || sizeof(S) == 4 || sizeof(S) == 8);
			return S();
		}

		// Checks the scalar nearest-root contract around exact squares, rounding thresholds, signed sentinels, and type limits.
		template <std::integral S> static constexpr void CheckScalarISqrt()
		{
			using U = std::make_unsigned_t<S>;

			static_assert(ISqrt(S(0)) == S(0));
			static_assert(ISqrt(S(1)) == S(1));
			static_assert(ISqrt(S(2)) == S(1));
			static_assert(ISqrt(S(3)) == S(2));
			static_assert(ISqrt(S(4)) == S(2));
			static_assert(ISqrt(S(6)) == S(2));
			static_assert(ISqrt(S(7)) == S(3));
			static_assert(ISqrt(S(9)) == S(3));
			static_assert(ISqrt(S(10)) == S(3));
			static_assert(ISqrt(S(12)) == S(3));
			static_assert(ISqrt(S(13)) == S(4));
			static_assert(ISqrt(S(99)) == S(10));
			static_assert(ISqrt(S(100)) == S(10));
			static_assert(ISqrt(S(110)) == S(10));
			static_assert(ISqrt(S(111)) == S(11));
			static_assert(ISqrt(std::numeric_limits<S>::max()) == ExpectedMaxISqrt<S>());
			static_assert(ISqrt(std::numeric_limits<S>::max() - S(1)) == ExpectedMaxISqrt<S>());

			if constexpr (std::signed_integral<S>)
			{
				static_assert(ISqrt(S(-1)) == S(0));
				static_assert(ISqrt(S(-9)) == S(0));
			}
			else
			{
				constexpr auto floor_root = U((U(1) << (std::numeric_limits<U>::digits / 2)) - 1);
				constexpr auto ceil_root = U(floor_root + 1);
				constexpr auto square = U(floor_root * floor_root);
				constexpr auto threshold = U(square + floor_root);

				static_assert(ISqrt(S(square - 1)) == S(floor_root));
				static_assert(ISqrt(S(square + 0)) == S(floor_root));
				static_assert(ISqrt(S(threshold + 0)) == S(floor_root));
				static_assert(ISqrt(S(threshold + 1)) == S(ceil_root));
			}
		}

		PRUnitTestMethod(ExplicitCasts, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;

			if constexpr (IsRank1<vec_t>)
			{
				constexpr auto dim = vt::dimension;

				// Cast to float
				if constexpr (!std::is_same_v<S, float>)
				{
					auto v = vec_t(S(1));
					if constexpr (dim == 2) { auto c = static_cast<Vec2<float>>(v); PR_EXPECT(Eql(c, Vec2<float>(1.0f))); }
					if constexpr (dim == 3) { auto c = static_cast<Vec3<float>>(v); PR_EXPECT(Eql(c, Vec3<float>(1.0f))); }
					if constexpr (dim == 4) { auto c = static_cast<Vec4<float>>(v); PR_EXPECT(Eql(c, Vec4<float>(1.0f))); }
				}

				// Cast to double
				if constexpr (!std::is_same_v<S, double>)
				{
					auto v = vec_t(S(1));
					if constexpr (dim == 2) { auto c = static_cast<Vec2<double>>(v); PR_EXPECT(Eql(c, Vec2<double>(1.0))); }
					if constexpr (dim == 3) { auto c = static_cast<Vec3<double>>(v); PR_EXPECT(Eql(c, Vec3<double>(1.0))); }
					if constexpr (dim == 4) { auto c = static_cast<Vec4<double>>(v); PR_EXPECT(Eql(c, Vec4<double>(1.0))); }
				}

				// Cast to int32_t
				if constexpr (!std::is_same_v<S, int32_t>)
				{
					auto v = vec_t(S(2));
					if constexpr (dim == 2) { auto c = static_cast<Vec2<int32_t>>(v); PR_EXPECT(Eql(c, Vec2<int32_t>(2))); }
					if constexpr (dim == 3) { auto c = static_cast<Vec3<int32_t>>(v); PR_EXPECT(Eql(c, Vec3<int32_t>(2))); }
					if constexpr (dim == 4) { auto c = static_cast<Vec4<int32_t>>(v); PR_EXPECT(Eql(c, Vec4<int32_t>(2))); }
				}

				// Cast to int64_t
				if constexpr (!std::is_same_v<S, int64_t>)
				{
					auto v = vec_t(S(2));
					if constexpr (dim == 2) { auto c = static_cast<Vec2<int64_t>>(v); PR_EXPECT(Eql(c, Vec2<int64_t>(2))); }
					if constexpr (dim == 3) { auto c = static_cast<Vec3<int64_t>>(v); PR_EXPECT(Eql(c, Vec3<int64_t>(2))); }
					if constexpr (dim == 4) { auto c = static_cast<Vec4<int64_t>>(v); PR_EXPECT(Eql(c, Vec4<int64_t>(2))); }
				}

				// Verify round-trip cast preserves values
				{
					auto v = vec_t(S(3));
					auto round_trip = v;
					if constexpr (dim == 2) { round_trip = static_cast<vec_t>(static_cast<Vec2<double>>(v)); }
					if constexpr (dim == 3) { round_trip = static_cast<vec_t>(static_cast<Vec3<double>>(v)); }
					if constexpr (dim == 4) { round_trip = static_cast<vec_t>(static_cast<Vec4<double>>(v)); }
					PR_EXPECT(Eql(round_trip, v));
				}
			}
			else if constexpr (IsRank2<vec_t>)
			{
				constexpr auto dim = vt::dimension;

				// Cast to float
				if constexpr (!std::is_same_v<S, float>)
				{
					constexpr auto m = Identity<vec_t>();
					if constexpr (dim == 2) { auto c = static_cast<Mat2x2<float>>(m); PR_EXPECT(All(c == Mat2x2<float>::Identity())); }
					if constexpr (dim == 3) { auto c = static_cast<Mat3x3<float>>(m); PR_EXPECT(All(c == Mat3x3<float>::Identity())); }
					if constexpr (dim == 4) { auto c = static_cast<Mat4x4<float>>(m); PR_EXPECT(All(c == Mat4x4<float>::Identity())); }
				}

				// Cast to double
				if constexpr (!std::is_same_v<S, double>)
				{
					constexpr auto m = Identity<vec_t>();
					if constexpr (dim == 2) { auto c = static_cast<Mat2x2<double>>(m); PR_EXPECT(All(c == Mat2x2<double>::Identity())); }
					if constexpr (dim == 3) { auto c = static_cast<Mat3x3<double>>(m); PR_EXPECT(All(c == Mat3x3<double>::Identity())); }
					if constexpr (dim == 4) { auto c = static_cast<Mat4x4<double>>(m); PR_EXPECT(All(c == Mat4x4<double>::Identity())); }
				}

				// Cast to int32_t
				if constexpr (!std::is_same_v<S, int32_t>)
				{
					constexpr auto m = Identity<vec_t>();
					if constexpr (dim == 2) { auto c = static_cast<Mat2x2<int32_t>>(m); PR_EXPECT(All(c == Mat2x2<int32_t>::Identity())); }
					if constexpr (dim == 3) { auto c = static_cast<Mat3x3<int32_t>>(m); PR_EXPECT(All(c == Mat3x3<int32_t>::Identity())); }
					if constexpr (dim == 4) { auto c = static_cast<Mat4x4<int32_t>>(m); PR_EXPECT(All(c == Mat4x4<int32_t>::Identity())); }
				}

				// Cast to int64_t
				if constexpr (!std::is_same_v<S, int64_t>)
				{
					constexpr auto m = Identity<vec_t>();
					if constexpr (dim == 2) { auto c = static_cast<Mat2x2<int64_t>>(m); PR_EXPECT(All(c == Mat2x2<int64_t>::Identity())); }
					if constexpr (dim == 3) { auto c = static_cast<Mat3x3<int64_t>>(m); PR_EXPECT(All(c == Mat3x3<int64_t>::Identity())); }
					if constexpr (dim == 4) { auto c = static_cast<Mat4x4<int64_t>>(m); PR_EXPECT(All(c == Mat4x4<int64_t>::Identity())); }
				}
			}
		}

		PRUnitTestMethod(ConstexprScale, Quick
		, ExtMat1x1<float>, ExtMat1x1<double>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using vec_t = typename vt::component_t;

			if constexpr (vt::dimension == 1)
			{
				constexpr auto s_scalar = Scale<mat_t>(S(3));
				constexpr auto s_scalar_expected = mat_t{ vec_t{ S(3) } };
				static_assert(All(s_scalar == s_scalar_expected));

				constexpr auto s_vec = Scale<mat_t>(vec_t{ S(5) });
				constexpr auto s_vec_expected = mat_t{ vec_t{ S(5) } };
				static_assert(All(s_vec == s_vec_expected));
			}
			else if constexpr (vt::dimension == 2)
			{
				constexpr auto s_scalar = Scale<mat_t>(S(3));
				constexpr auto s_scalar_expected = mat_t(
					vec_t(S(3), S(0)),
					vec_t(S(0), S(3)));
				static_assert(All(s_scalar == s_scalar_expected));

				constexpr auto s_vec = Scale<mat_t>(vec_t(S(2), S(5)));
				constexpr auto s_vec_expected = mat_t(
					vec_t(S(2), S(0)),
					vec_t(S(0), S(5)));
				static_assert(All(s_vec == s_vec_expected));
			}
			else if constexpr (vt::dimension == 3)
			{
				constexpr auto s_scalar = Scale<mat_t>(S(4));
				constexpr auto s_scalar_expected = mat_t(
					vec_t(S(4), S(0), S(0)),
					vec_t(S(0), S(4), S(0)),
					vec_t(S(0), S(0), S(4)));
				static_assert(All(s_scalar == s_scalar_expected));

				constexpr auto s_vec = Scale<mat_t>(vec_t(S(2), S(3), S(5)));
				constexpr auto s_vec_expected = mat_t(
					vec_t(S(2), S(0), S(0)),
					vec_t(S(0), S(3), S(0)),
					vec_t(S(0), S(0), S(5)));
				static_assert(All(s_vec == s_vec_expected));
			}
			else if constexpr (vt::dimension == 4)
			{
				constexpr auto s_scalar = Scale<mat_t>(S(6));
				constexpr auto s_scalar_expected = mat_t(
					vec_t(S(6), S(0), S(0), S(0)),
					vec_t(S(0), S(6), S(0), S(0)),
					vec_t(S(0), S(0), S(6), S(0)),
					vec_t(S(0), S(0), S(0), S(6)));
				static_assert(All(s_scalar == s_scalar_expected));

				constexpr auto s_vec = Scale<mat_t>(vec_t(S(2), S(3), S(4), S(5)));
				constexpr auto s_vec_expected = mat_t(
					vec_t(S(2), S(0), S(0), S(0)),
					vec_t(S(0), S(3), S(0), S(0)),
					vec_t(S(0), S(0), S(4), S(0)),
					vec_t(S(0), S(0), S(0), S(5)));
				static_assert(All(s_vec == s_vec_expected));
			}
		}

		// ---- Operators (functions.h line ~18) ----
		PRUnitTestMethod(Operators, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;

			constexpr auto V0 = vec_t(T(2));
			constexpr auto V1 = vec_t(T(3));

			static_assert(Eql(+V0, vec_t(T(+2))));
			static_assert(Eql(-V0, vec_t(T(-2))));

			static_assert(Eql(V0 + V1, vec_t(T(+5))));
			static_assert(Eql(V0 - V1, vec_t(T(-1))));

			if constexpr (IsRank1<vec_t>)
			{
				static_assert(Eql(V0 * V1, T(6)));
				static_assert(Eql(V0 / V1, T(2) / T(3)));
				PR_EXPECT(Eql(V0 % V1, T(2)));

				static_assert(Eql(V0 * T(3), vec_t(T(6))));
				static_assert(Eql(V0 / T(2), vec_t(T(1))));
				PR_EXPECT(Eql(V0 % T(2), vec_t(T(0))));

				static_assert(Eql(T(3) * V0, vec_t(T(6))));
				static_assert(Eql(T(8) / V0, vec_t(T(4))));
			}

			if constexpr (IsRank2<vec_t>)
			{
				using S = typename vector_traits<vec_t>::element_t;
				PR_EXPECT(Eql(V0 * S(3), vec_t(T(6))));
				PR_EXPECT(Eql(V0 / S(2), vec_t(T(1))));

				PR_EXPECT(Eql(S(3) * V0, vec_t(T(6))));
				// Note: S(8) / mat is not defined for matrices
			}

			static_assert(All(V0 == vec_t(T(2))));
			static_assert(Any(V0 != vec_t(T(3))));

			static_assert(All(V0 < V1));
			static_assert(All(V1 > V0));
			static_assert(!Any(V0 >= V1));
			static_assert(!Any(V1 <= V0));

			// Bitwise, shift, and logical operators (integer types only)
			if constexpr (std::integral<typename vector_traits<vec_t>::element_t>)
			{
				using E = typename vector_traits<vec_t>::element_t;
				constexpr auto VZ = vec_t(E(0));

				static_assert(Eql(~V0, vec_t(static_cast<E>(~E(2)))));
				static_assert(Eql(!VZ, vec_t(E(1))));
				static_assert(Eql(!V0, vec_t(E(0))));
				static_assert(Eql(V0 | V1, vec_t(static_cast<E>(E(2) | E(3)))));
				static_assert(Eql(V0 & V1, vec_t(static_cast<E>(E(2) & E(3)))));
				static_assert(Eql(V0 ^ V1, vec_t(static_cast<E>(E(2) ^ E(3)))));
				static_assert(Eql(V0 << E(1), vec_t(static_cast<E>(E(2) << E(1)))));
				static_assert(Eql(V0 << vec_t(E(1)), vec_t(static_cast<E>(E(2) << E(1)))));
				static_assert(Eql(V0 >> E(1), vec_t(static_cast<E>(E(2) >> E(1)))));
				static_assert(Eql(V0 >> vec_t(E(1)), vec_t(static_cast<E>(E(2) >> E(1)))));
				static_assert(Eql(V0 || VZ, vec_t(E(1))));
				static_assert(Eql(VZ || VZ, vec_t(E(0))));
				static_assert(Eql(V0 && V1, vec_t(E(1))));
				static_assert(Eql(V0 && VZ, vec_t(E(0))));
			}
		}

		// ---- Constants (functions.h line ~399) ----
		PRUnitTestMethod(Constants, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			static_assert(All(Zero<vec_t>() == vec_t(S(0))));

			if constexpr (IsRank1<vec_t>)
			{
				static_assert(All(One<vec_t>() == vec_t(S(1))));
				static_assert(All(Tiny<vec_t>() == vec_t(tiny<S>)));
				if constexpr (std::floating_point<S>)
				{
					static_assert(All(Epsilon<vec_t>() == vec_t(limits<S>::epsilon())));
					static_assert(All(Infinity<vec_t>() == vec_t(limits<S>::infinity())));
				}

				if constexpr (dim >= 2) static_assert(XAxis<vec_t>()[0] == S(1) && XAxis<vec_t>()[1] == S(0));
				if constexpr (dim >= 2) static_assert(YAxis<vec_t>()[0] == S(0) && YAxis<vec_t>()[1] == S(1));
				if constexpr (dim >= 3) static_assert(ZAxis<vec_t>()[2] == S(1) && ZAxis<vec_t>()[0] == S(0));
				if constexpr (dim >= 4) static_assert(WAxis<vec_t>()[3] == S(1) && WAxis<vec_t>()[0] == S(0));

				if constexpr (dim == 2) static_assert(All(Origin<vec_t>() == vec_t(S(0))));
				if constexpr (dim == 3) static_assert(All(Origin<vec_t>() == vec_t(S(0))));
				if constexpr (dim == 4) static_assert(Origin<vec_t>()[3] == S(1));
			}

			if constexpr (IsRank2<vec_t>)
			{
				constexpr auto I = Identity<vec_t>();
				static_assert(vec(I).x[0] == S(1));
				static_assert(vec(I).y[1] == S(1));
				if constexpr (vt::dimension >= 3) static_assert(vec(I).z[2] == S(1));
				if constexpr (vt::dimension >= 4) static_assert(vec(I).w[3] == S(1));
				static_assert(vec(I).x[1] == S(0));
				static_assert(vec(I).y[0] == S(0));
			}
		}

		// ---- IsNaN (functions.h line ~573) ----
		PRUnitTestMethod(IsNaNTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			if constexpr (std::floating_point<S>)
			{
				PR_EXPECT(!IsNaN(vec_t(S(1))));
				PR_EXPECT(IsNaN(vec_t(limits<S>::quiet_NaN())));
				PR_EXPECT(!IsNaN(vec_t(limits<S>::infinity())));
			}
			if constexpr (std::integral<S>)
			{
				PR_EXPECT(!IsNaN(vec_t(S(1))));
				PR_EXPECT(!IsNaN(vec_t(limits<S>::max())));
				PR_EXPECT(!IsNaN(vec_t(limits<S>::min())));
			}
		}

		// ---- IsFinite (functions.h line ~601) ----
		PRUnitTestMethod(IsFiniteTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			if constexpr (std::floating_point<S>)
			{
				PR_EXPECT(IsFinite(vec_t(S(1))));
				PR_EXPECT(!IsFinite(vec_t(limits<S>::infinity())));
				PR_EXPECT(!IsFinite(vec_t(limits<S>::quiet_NaN())));
			}
			if constexpr (std::integral<S>)
			{
				PR_EXPECT(IsFinite(vec_t(S(1))));
				PR_EXPECT(IsFinite(vec_t(limits<S>::max())));
				PR_EXPECT(IsFinite(vec_t(limits<S>::min())));
			}
		}

		// ---- Any, All (functions.h line ~651) ----
		PRUnitTestMethod(AnyAllTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			using C = typename vt::component_t;

			constexpr auto V_pos = vec_t(S(5));
			constexpr auto V_zero = vec_t(S(0));

			// All/Any recurse through components to reach scalars for both rank-1 and rank-2
			if constexpr (IsRank1<vec_t>)
			{
				static_assert(All(V_pos, [](S x) { return x > S(0); }));
				static_assert(Any(V_pos, [](S x) { return x > S(0); }));
				static_assert(!Any(V_zero, [](S x) { return x > S(0); }));
				static_assert(!All(V_zero, [](S x) { return x > S(0); }));
			}
			else
			{
				PR_EXPECT(All(V_pos, [](S x) { return x > S(0); }));
				PR_EXPECT(Any(V_pos, [](S x) { return x > S(0); }));
				PR_EXPECT(!Any(V_zero, [](S x) { return x > S(0); }));
				PR_EXPECT(!All(V_zero, [](S x) { return x > S(0); }));
			}
		}

		// ---- CompOp (functions.h line ~855) ----
		PRUnitTestMethod(CompOpTests, Quick
		, float, double, int32_t, int64_t
		) {
			using S = T;

			// Scalar overloads should forward their arguments to the supplied operation and return that result unchanged.
			static_assert(CompOp(S(2), [](S x) { return x + S(1); }) == S(3));
			static_assert(CompOp(S(2), S(5), [](S x, S y) { return x * S(10) + y; }) == S(25));
			static_assert(CompOp(S(2), S(5), S(7), [](S x, S y, S z) { return x + y + z; }) == S(14));
			static_assert(CompOp(S(2), S(5), S(7), S(11), [](S x, S y, S z, S w) { return x + y + z + w; }) == S(25));
		}

		// ---- Abs (functions.h line ~675) ----
		PRUnitTestMethod(Abs, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(-3));
			static_assert(All(Abs(V0) == vec_t(S(3))));
			static_assert(All(Abs(vec_t(S(3))) == vec_t(S(3))));
			static_assert(All(Abs(vec_t(S(0))) == vec_t(S(0))));
		}

		// ---- Min, Max, Clamp (functions.h line ~695) ----
		PRUnitTestMethod(MinMaxClamp, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(3));
			constexpr auto V1 = vec_t(S(1));
			constexpr auto V2 = vec_t(S(5));

			static_assert(All(Min(V0, V1, V2) == vec_t(S(1))));
			static_assert(All(Max(V0, V1, V2) == vec_t(S(5))));
			static_assert(All(Clamp(V0, V1, V2) == vec_t(S(3))));
			static_assert(All(Clamp(V2, V1, V0) == vec_t(S(3))));
			static_assert(All(Clamp(V1, V0, V2) == vec_t(S(3))));
		}

		// ---- Square, SignedSqr, Sqrt, CompSqrt (functions.h line ~750) ----
		PRUnitTestMethod(SquareAndSqrt, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			static_assert(Sqr(S(3)) == S(9));
			if constexpr (IsRank2<vec_t>)
			{
				PR_EXPECT(All(SignedSqr(vec_t(S(-3))) == vec_t(S(-9))));
				PR_EXPECT(All(SignedSqr(vec_t(S(3))) == vec_t(S(9))));
			}
			else
			{
				static_assert(All(SignedSqr(vec_t(S(-3))) == vec_t(S(-9))));
				static_assert(All(SignedSqr(vec_t(S(3))) == vec_t(S(9))));
			}

			// CompSqrt (floating point, rank-1 only - CompSqrt calls Sqrt(component) which static_asserts for vectors)
			if constexpr (std::floating_point<S> && IsRank1<vec_t>)
			{
				static_assert(Eql(CompSqrt(vec_t(S(9))), vec_t(S(3))));
			}
		}

		// ---- SqrtCT (functions.h line ~770) ----
		PRUnitTestMethod(SqrtCTTests, Quick
		, float, double
		) {
			using S = T;

			static_assert(SqrtCT(S(0)) == S(0));
			static_assert(SqrtCT(S(1)) == S(1));
			static_assert(SqrtCT(S(4)) == S(2));
			static_assert(SqrtCT(S(9)) == S(3));

			// Negative input gives NaN (std::isnan is not constexpr in MSVC)
			PR_EXPECT(std::isnan(SqrtCT(S(-1))));
		}

		// ---- SignedSqrt, CompSignedSqrt (functions.h line ~814) ----
		PRUnitTestMethod(CompSignedSqrtTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			if constexpr (IsRank2<vec_t>)
			{
				PR_EXPECT(Eql(CompSignedSqrt(vec_t(S(9))), vec_t(S(3))));
				PR_EXPECT(Eql(CompSignedSqrt(vec_t(S(-9))), vec_t(S(-3))));
				PR_EXPECT(Eql(CompSignedSqrt(vec_t(S(0))), vec_t(S(0))));
			}
			else
			{
				static_assert(Eql(CompSignedSqrt(vec_t(S(9))), vec_t(S(3))));
				static_assert(Eql(CompSignedSqrt(vec_t(S(-9))), vec_t(S(-3))));
				static_assert(Eql(CompSignedSqrt(vec_t(S(0))), vec_t(S(0))));
			}
		}

		// ---- ISqrt (functions.h line ~1133) ----
		PRUnitTestMethod(ISqrtBoolTests, Quick
		, bool
		) {
			static_assert(std::is_same_v<decltype(ISqrt(false)), bool>);
			static_assert(std::is_same_v<decltype(ISqrt(true)), bool>);
			static_assert(std::is_same_v<decltype(CompISqrt(false)), bool>);
			static_assert(std::is_same_v<decltype(CompISqrt(true)), bool>);
			static_assert(ISqrt(false) == false);
			static_assert(ISqrt(true) == true);
			static_assert(CompISqrt(false) == false);
			static_assert(CompISqrt(true) == true);
		}

		// ---- ISqrt scalar values (functions.h line ~1133) ----
		PRUnitTestMethod(ISqrtScalarTests, Quick
		, int8_t, uint8_t
		, int16_t, uint16_t
		, int32_t, uint32_t
		, int64_t, uint64_t
		) {
			CheckScalarISqrt<T>();
		}

		// ---- CompISqrt (functions.h line ~1160) ----
		PRUnitTestMethod(CompISqrtTests, Quick
		, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using S = T;

			static_assert(All(CompISqrt(S(0)) == S(0)));
			static_assert(All(CompISqrt(S(1)) == S(1)));
			static_assert(All(CompISqrt(S(4)) == S(2)));
			static_assert(All(CompISqrt(S(9)) == S(3)));
			static_assert(All(CompISqrt(S(10)) == S(3)));
			static_assert(All(CompISqrt(S(99)) == S(10)));
			static_assert(All(CompISqrt(S(100)) == S(10)));
		}

		// ---- CompSum (functions.h line ~850) ----
		PRUnitTestMethod(CompSumTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			constexpr auto V0 = vec_t(S(3));
			if constexpr (IsRank2<vec_t>)
			{
				constexpr auto comp_dim = vector_traits<typename vt::component_t>::dimension;
				PR_EXPECT(CompSum(V0) == S(dim * comp_dim * 3));
				PR_EXPECT(CompSum(vec_t(S(0))) == S(0));
			}
			else
			{
				static_assert(CompSum(V0) == S(dim * 3));
				static_assert(CompSum(vec_t(S(0))) == S(0));
			}
		}

		// ---- CompMul (functions.h line ~865) ----
		PRUnitTestMethod(CompMulTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto I = Identity<mat_t>();
			auto scale = Vec(S(2));
			auto result = CompMul(I, scale);

			PR_EXPECT(vec(vec(result).x).x == S(2));
			PR_EXPECT(vec(vec(result).y).y == S(2));
		}

		// ---- MinElement, MaxElement, MinElementAbs, MaxElementAbs (functions.h line ~876) ----
		PRUnitTestMethod(MinMaxElement, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(5));
			constexpr auto V1 = vec_t(S(-3));
			static_assert(MinElement(V0) == S(5));
			static_assert(MaxElement(V0) == S(5));
			static_assert(MinElementAbs(V0) == S(5));
			static_assert(MaxElementAbs(V1) == S(3));
		}

		// ---- MinElementIndex, MaxElementIndex (functions.h line ~930) ----
		PRUnitTestMethod(MinMaxElementIndex, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = XAxis<vec_t>();
			static_assert(MaxElementIndex(V0) == 0);
			static_assert(MinElementIndex(V0) == 1);
		}

		// ---- FEqlAbsolute (functions.h line ~954) ----
		PRUnitTestMethod(FEqlAbsoluteTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(1));
			constexpr auto V1 = vec_t(S(1) + S(0.0001));
			constexpr auto V2 = vec_t(S(2));

			static_assert(FEqlAbsolute(V0, V0, S(0.001)));
			static_assert(FEqlAbsolute(V0, V1, S(0.001)));
			static_assert(!FEqlAbsolute(V0, V2, S(0.5)));
		}

		// ---- FEqlRelative (functions.h line ~976) ----
		PRUnitTestMethod(FEqlRelativeTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(1));
			static_assert(FEqlRelative(V0, V0, S(0.001)));
			static_assert(!FEqlRelative(vec_t(S(1)), vec_t(S(2)), S(0.001)));
		}

		// ---- FEql (functions.h line ~1014) ----
		PRUnitTestMethod(FEqlTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(1));
			static_assert(FEql(V0, V0));
			static_assert(!FEql(V0, vec_t(S(2))));
			static_assert(FEql(vec_t(S(0)), vec_t(S(0))));
		}

		// ---- Ceil, Floor, Round (functions.h line ~1030) ----
		PRUnitTestMethod(CeilFloorRound, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			auto V0 = vec_t(S(3.25));
			PR_EXPECT(All(Ceil(V0) == vec_t(S(4))));
			PR_EXPECT(All(Floor(V0) == vec_t(S(3))));
			PR_EXPECT(All(Round(V0) == vec_t(S(3))));

			auto V1 = vec_t(S(-3.25));
			PR_EXPECT(All(Ceil(V1) == vec_t(S(-3))));
			PR_EXPECT(All(Floor(V1) == vec_t(S(-4))));
			PR_EXPECT(All(Round(V1) == vec_t(S(-3))));

			auto V2 = vec_t(S(3.75));
			PR_EXPECT(All(Round(V2) == vec_t(S(4))));
		}

		// ---- RoundSD (functions.h line ~1075) ----
		PRUnitTestMethod(RoundSDTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using S = T;
			using E = typename vector_traits<S>::element_t;

			PR_EXPECT(FEql(RoundSD(S(E(12345.6789)), 3), S(E(12300.0))));
			PR_EXPECT(FEql(RoundSD(S(E(0.001234)), 2), S(E(0.0012))));
		}

		// ---- Modulus (functions.h line ~1104) ----
		PRUnitTestMethod(ModulusTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			PR_EXPECT(All(Modulus(vec_t(S(7)), vec_t(S(3))) == vec_t(S(1))));
			PR_EXPECT(All(Modulus(vec_t(S(6)), vec_t(S(3))) == vec_t(S(0))));
		}

		// ---- Wrap (functions.h line ~1163) ----
		PRUnitTestMethod(WrapTests, Quick
		, float, double, int32_t, int64_t
		) {
			using S = T;

			PR_EXPECT(Wrap(S(5), S(0), S(10)) == S(5));
			PR_EXPECT(Wrap(S(12), S(0), S(10)) == S(2));

			if constexpr (std::is_signed_v<S>)
			{
				PR_EXPECT(Wrap(S(-1), S(0), S(10)) == S(9));
			}
		}

		// ---- Bool2Sign, Sign (functions.h line ~1172) ----
		PRUnitTestMethod(SignTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			static_assert(Bool2SignI(true) == +1);
			static_assert(Bool2SignI(false) == -1);
			static_assert(Bool2SignF(true) == +1.0f);
			static_assert(Bool2SignF(false) == -1.0f);

			static_assert(All(Sign(vec_t(S(5))) == vec_t(S(1))));
			static_assert(All(Sign(vec_t(S(0))) == vec_t(S(1))));
			static_assert(All(Sign(vec_t(S(0)), false) == vec_t(S(0))));

			if constexpr (std::is_signed_v<S>)
			{
				static_assert(All(Sign(vec_t(S(-5))) == vec_t(S(-1))));
			}
		}

		// ---- Div (functions.h line ~1201) ----
		PRUnitTestMethod(DivTests, Quick
		, float, double, int32_t, int64_t
		) {
			using S = T;

			static_assert(Div(S(10), S(2)) == S(5));
			static_assert(Div(S(10), S(0)) == S(0));
			static_assert(Div(S(10), S(0), S(99)) == S(99));
		}

		// ---- Trunc (functions.h line ~1207) ----
		PRUnitTestMethod(TruncTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			PR_EXPECT(All(Trunc(vec_t(S(3.75))) == vec_t(S(3))));
			PR_EXPECT(All(Trunc(vec_t(S(-3.75))) == vec_t(S(-3))));
		}

		// ---- Frac (functions.h line ~1228) ----
		PRUnitTestMethod(Frac, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			PR_EXPECT(FEql(Frac(vec_t(S(3.25))), vec_t(S(0.25))));
			PR_EXPECT(FEql(Frac(vec_t(S(3.0))), vec_t(S(0.0))));
		}

		// ---- Sqr (functions.h line ~1255) ----
		PRUnitTestMethod(SqrTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			static_assert(All(Sqr(vec_t(S(3))) == vec_t(S(9))));
			static_assert(All(Sqr(vec_t(S(-3))) == vec_t(S(9))));
			static_assert(All(Sqr(vec_t(S(0))) == vec_t(S(0))));
		}

		// ---- Cube (functions.h line ~1288) ----
		PRUnitTestMethod(CubeTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			static_assert(All(Cube(vec_t(S(2))) == vec_t(S(8))));
			static_assert(All(Cube(vec_t(S(-2))) == vec_t(S(-8))));
		}

		// ---- Pow (functions.h line ~1916) ----
		// Scalar tests: positive/zero shared behavior, FP reciprocal semantics for negative
		// exponents, integral domain_error rejection, and exponent-boundary behavior.
		PRUnitTestMethod(PowTests, Quick
		, float, double, int32_t, int64_t
		) {
			using S = T;

			// Positive and zero exponents -- shared by all numeric types.
			static_assert(Pow(S(2), 0) == S(1));
			static_assert(Pow(S(2), 1) == S(2));
			static_assert(Pow(S(2), 3) == S(8));
			static_assert(Pow(S(3), 2) == S(9));

			// Constant evaluation rejects signed overflow, ensuring exponent one does not square the base.
			static_assert(Pow(std::numeric_limits<S>::max(), 1) == std::numeric_limits<S>::max());

			if constexpr (std::floating_point<S>)
			{
				// Negative exponents use reciprocal semantics: Pow(x, -n) == 1/Pow(x, n).
				static_assert(Pow(S(2), -1) == S(0.5));
				static_assert(Pow(S(2), -2) == S(0.25));
				static_assert(Pow(S(4), -2) == S(1) / S(16));

				// 2^|INT_MIN| overflows to inf in FP so the reciprocal is 0.
				PR_EXPECT(Pow(S(2), std::numeric_limits<int>::min()) == S(0));

				// (-1)^|INT_MIN| == 1 because |INT_MIN| == 2^31 is even; reciprocal is also 1.
				PR_EXPECT(Pow(S(-1), std::numeric_limits<int>::min()) == S(1));
			}
			else
			{
				// Integral types reject negative exponents with std::domain_error.
				PR_THROWS(Pow(S(2), -1), std::domain_error);
				PR_THROWS(Pow(S(1), std::numeric_limits<int>::min()), std::domain_error);
			}
		}

		// ---- Pow: vector overload ----
		// Vector behavior follows the scalar Pow contract.
		PRUnitTestMethod(PowVecTests, Quick
		, Vec4<float>, Vec4<int32_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			// Positive exponent -- all types.
			static_assert(All(Pow(vec_t(S(2)), 3) == vec_t(S(8))));

			if constexpr (std::floating_point<S>)
			{
				// Negative exponent: component-wise reciprocal.
				static_assert(All(Pow(vec_t(S(2)), -1) == vec_t(S(0.5))));
			}
			else
			{
				// Negative exponent: throws domain_error via scalar delegation.
				PR_THROWS(Pow(vec_t(S(2)), -1), std::domain_error);
			}
		}

		// ---- DegreesToRadians, RadiansToDegrees (functions.h line ~1327) ----
		PRUnitTestMethod(DegreesRadians, Quick
		, float, double
		) {
			using S = T;

			static_assert(FEql(DegreesToRadians(S(180)), constants<S>::tau / S(2)));
			static_assert(FEql(DegreesToRadians(S(360)), constants<S>::tau));
			static_assert(FEql(RadiansToDegrees(constants<S>::tau / S(2)), S(180)));
			static_assert(FEql(RadiansToDegrees(constants<S>::tau), S(360)));
		}

		// ---- Dot (functions.h line ~1338) ----
		PRUnitTestMethod(DotProduct, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			constexpr auto V0 = vec_t(S(2));
			constexpr auto V1 = vec_t(S(3));

			static_assert(Dot(V0, V1) == S(dim * 6));
			static_assert(Dot(V0, V0) == LengthSq(V0));
			static_assert(Dot(V0, V1) == Dot(V1, V0));
			static_assert(Dot(V0, vec_t(S(0))) == S(0));
		}

		// ---- Dot3 (functions.h line ~1350) ----
		PRUnitTestMethod(Dot3Tests, Quick
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(2));
			constexpr auto V1 = vec_t(S(3));

			// Dot3 only uses x,y,z (3 components)
			static_assert(Dot3(V0, V1) == S(18));
			static_assert(Dot3(V0, V1) == Dot3(V1, V0));
		}

		// ---- Cross 2D (functions.h line ~1363) ----
		PRUnitTestMethod(CrossProduct2D, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(2), S(3));
			static_assert(Cross(V0, V0) == S(0));

			constexpr auto V1 = vec_t(S(1), S(4));
			static_assert(Cross(V0, V1) == -Cross(V1, V0));
			static_assert(Cross(XAxis<vec_t>(), YAxis<vec_t>()) == S(1));
		}

		// ---- Cross 3D (functions.h line ~1369) ----
		PRUnitTestMethod(CrossProduct3D, Quick
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto X = XAxis<vec_t>();
			constexpr auto Y = YAxis<vec_t>();
			constexpr auto Z = ZAxis<vec_t>();

			static_assert(All(Cross(X, Y) == Z));
			static_assert(All(Cross(Y, Z) == X));
			static_assert(All(Cross(Z, X) == Y));
			static_assert(All(Cross(X, Y) == -Cross(Y, X)));
			static_assert(All(Cross(X, X) == Zero<vec_t>()));
		}

		// ---- Cross 4D (functions.h line ~1379) ----
		PRUnitTestMethod(CrossProduct4D, Quick
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto X = XAxis<vec_t>();
			constexpr auto Y = YAxis<vec_t>();
			constexpr auto Z = ZAxis<vec_t>();

			static_assert(All(Cross(X, Y) == Z));
			static_assert(All(Cross(Y, Z) == X));
			static_assert(All(Cross(Z, X) == Y));
			static_assert(All(Cross(X, Y) == -Cross(Y, X)));
		}

		// ---- Triple, Triple3 (functions.h line ~1392) ----
		PRUnitTestMethod(TripleProduct, Quick
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto X = XAxis<vec_t>();
			constexpr auto Y = YAxis<vec_t>();
			constexpr auto Z = ZAxis<vec_t>();

			static_assert(Triple(X, Y, Z) == S(1));
			static_assert(Triple(Y, Z, X) == S(1));
			static_assert(Triple(X, Y, Z) == -Triple(X, Z, Y));
		}

		// ---- LengthSq (functions.h line ~1404) ----
		PRUnitTestMethod(LengthSqTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			constexpr auto V0 = vec_t(S(2));
			static_assert(LengthSq(V0) == S(dim * 4));
		}

		// ---- Length (functions.h line ~1410) ----
		PRUnitTestMethod(LengthTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			static_assert(Length(XAxis<vec_t>()) == S(1));
			static_assert(Length(Zero<vec_t>()) == S(0));

			constexpr auto V0 = vec_t(S(2));
			constexpr auto len = Length(V0);
			if constexpr (std::floating_point<S>)
				static_assert(FEql(len * len, LengthSq(V0)));
			else
				// Note: len for integer types will be truncated, so we can't do an exact assert.
				static_assert(len * len <= LengthSq(V0));
		}

		// ---- Length (functions.h line ~2096) ----
		PRUnitTestMethod(LenTests, Quick)
		{
			PR_EXPECT(Len(3.0) == 3.0);
			PR_EXPECT(Len(0.0) == 0.0);
			PR_EXPECT(Len(-2.0) == 2.0);
			PR_EXPECT(Len(1.0f) == 1.0f);
			PR_EXPECT(Len(5) == 5);
			PR_EXPECT(Len(-0.5) == 0.5);

			PR_EXPECT(FEql(Len(3.0, 4.0), 5.0));               // 3-4-5
			PR_EXPECT(FEql(Len(1.0, 2.0, 2.0), 3.0));          // 1² + 2² + 2² = 9
			PR_EXPECT(FEql(Len(0.0, 0.0, 0.0), 0.0));          // zero vector
			PR_EXPECT(FEql(Len(1.0, 1.0, 1.0, 1.0), 2.0));     // 4 * 1² = 4, sqrt = 2
		}

		// ---- Trace (functions.h line ~1429) ----
		PRUnitTestMethod(TraceTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;

			static_assert(Trace(Identity<mat_t>()) == S(vt::dimension));
			static_assert(Trace(Zero<mat_t>()) == S(0));
		}

		// ---- Determinant (functions.h line ~1444) ----
		PRUnitTestMethod(DeterminantTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			PR_EXPECT(Determinant(Identity<mat_t>()) == S(1));
			PR_EXPECT(Determinant(Zero<mat_t>()) == S(0));

			// Det(k*I) = k^dim
			if constexpr (std::floating_point<S>)
			{
				constexpr auto dim = vector_traits<mat_t>::dimension;
				constexpr auto I2 = Identity<mat_t>() * S(2);
				PR_EXPECT(FEql(Determinant(I2), Pow(S(2), dim)));
			}
		}

		// ---- DeterminantAffine (functions.h line ~1492) ----
		PRUnitTestMethod(DeterminantAffineTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			PR_EXPECT(DeterminantAffine(Identity<mat_t>()) == S(1));

			auto I2 = Identity<mat_t>() * S(2);
			vec(vec(I2).w).w = S(1); // Restore affine w.w
			PR_EXPECT(FEql(DeterminantAffine(I2), S(8)));
		}

		// ---- Diagonal (functions.h line ~1502) ----
		PRUnitTestMethod(DiagonalTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Diagonal only extracts 'dimension' elements, remaining components stay 0
			Vec expected_diag = {};
			if constexpr (vt::dimension > 0) vec(expected_diag).x = S(1);
			if constexpr (vt::dimension > 1) vec(expected_diag).y = S(1);
			if constexpr (vt::dimension > 2) vec(expected_diag).z = S(1);
			if constexpr (vt::dimension > 3) vec(expected_diag).w = S(1);

			PR_EXPECT(All(Diagonal(Identity<mat_t>()) == expected_diag));
			PR_EXPECT(All(Diagonal(Zero<mat_t>()) == Vec(S(0))));
		}

		// ---- Kernel (functions.h line ~1527) ----
		PRUnitTestMethod(KernelTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// For the identity matrix, (I - I) = Zero, so Kernel should work on singular matrices.
			// For a matrix M with det=0, Kernel(M) gives a vector in the null space.
			// Test: Kernel of a rank-deficient matrix is in its null space.
			auto M = Identity<mat_t>();
			vec(vec(M).x).x = S(0); // Make first column zero → singular

			// k should be non-zero (there IS a kernel)
			auto k = Kernel(M);
			PR_EXPECT(Any(k != Zero<Vec>()));

			// Kernel vector should satisfy M^T * k ≈ 0 (it's in the null space of M^T)
			auto Mt = Transpose(M);
			Vec Mt_k = Mt * k;
			if constexpr (std::floating_point<S>)
				PR_EXPECT(FEql(Mt_k, Zero<Vec>()));
			else
				PR_EXPECT(All(Mt_k == Zero<Vec>()));
		}

		// ---- Normalise, IsNormalised (functions.h line ~1563) ----
		PRUnitTestMethod(Normalise, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			constexpr auto V0 = vec_t(S(3));
			PR_EXPECT(IsNormalised(Normalise(V0)));

			auto N0 = Normalise(V0);
			PR_EXPECT(FEql(N0[0], N0[1]));

			PR_EXPECT(FEql(Normalise(Zero<vec_t>(), V0), V0));

			static_assert(IsNormalised(XAxis<vec_t>()));
		}

		// ---- Normalise(Mat) (functions.h line ~1588) ----
		PRUnitTestMethod(NormaliseMatTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;

			// Normalise a scaled identity, verify columns are unit-length and scales returned
			constexpr auto scaled = Identity<mat_t>() * S(3);
			auto [norm_mat, scales] = Normalise(scaled);
			PR_EXPECT(IsOrthonormal(norm_mat));
			if constexpr (vt::dimension > 0) PR_EXPECT(FEql(vec(scales).x, S(3)));
			if constexpr (vt::dimension > 1) PR_EXPECT(FEql(vec(scales).y, S(3)));
			if constexpr (vt::dimension > 2) PR_EXPECT(FEql(vec(scales).z, S(3)));
			if constexpr (vt::dimension > 4) PR_EXPECT(FEql(vec(scales).w, S(3)));
		}

		// ---- IsOrthogonal (functions.h line ~1608) ----
		PRUnitTestMethod(IsOrthogonalTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			PR_EXPECT(IsOrthogonal(Identity<mat_t>()));

			// Zero matrix has zero dot products between columns, so it IS "orthogonal" by the function's definition.
			// Use a matrix with non-orthogonal columns instead.
			auto M = Identity<mat_t>();
			vec(vec(M).x).y = S(1); // col x = (1,1,...), col y = (0,1,...), Dot != 0
			PR_EXPECT(!IsOrthogonal(M));
		}

		// ---- IsOrthonormal (functions.h line ~1639) ----
		PRUnitTestMethod(IsOrthonormalTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			PR_EXPECT(IsOrthonormal(Identity<mat_t>()));
			PR_EXPECT(!IsOrthonormal(Zero<mat_t>()));
			PR_EXPECT(!IsOrthonormal(Identity<mat_t>() * S(2)));
		}

		// ---- IsAffine (functions.h line ~1654) ----
		PRUnitTestMethod(IsAffineTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;

			PR_EXPECT(IsAffine(Identity<mat_t>()));

			// For dim==4, Zero fails because w.w != 1. For dim==3, Zero is structurally affine
			// (all column .w == 0, and there's no 4th column to check w.w == 1).
			if constexpr (vt::dimension >= 4)
				PR_EXPECT(!IsAffine(Zero<mat_t>()));
			else
				PR_EXPECT(IsAffine(Zero<mat_t>()));
		}

		// ---- IsInvertible (functions.h line ~1674) ----
		PRUnitTestMethod(IsInvertibleTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;

			PR_EXPECT(IsInvertible(Identity<mat_t>()));
			PR_EXPECT(!IsInvertible(Zero<mat_t>()));
		}

		// ---- IsSymmetric (functions.h line ~1684) ----
		PRUnitTestMethod(IsSymmetricTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;

			PR_EXPECT(IsSymmetric(Identity<mat_t>()));
			PR_EXPECT(IsSymmetric(Zero<mat_t>()));
		}

		// ---- IsAntiSymmetric (functions.h line ~1711) ----
		PRUnitTestMethod(IsAntiSymmetricTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;

			// A zero matrix is still anti-symmetric.
			PR_EXPECT(IsAntiSymmetric(Zero<mat_t>()));

			// Diagonal entries must be zero. Exercise every supported diagonal slot.
			PR_EXPECT(!IsAntiSymmetric(Identity<mat_t>()));

			auto diag = Zero<mat_t>();
			vec(diag).x.x = S(1);
			PR_EXPECT(!IsAntiSymmetric(diag));

			if constexpr (vt::dimension > 1)
			{
				diag = Zero<mat_t>();
				vec(diag).y.y = S(1);
				PR_EXPECT(!IsAntiSymmetric(diag));
			}
			if constexpr (vt::dimension > 2)
			{
				diag = Zero<mat_t>();
				vec(diag).z.z = S(1);
				PR_EXPECT(!IsAntiSymmetric(diag));
			}
			if constexpr (vt::dimension > 3)
			{
				diag = Zero<mat_t>();
				vec(diag).w.w = S(1);
				PR_EXPECT(!IsAntiSymmetric(diag));
			}

			// A hand-built skew matrix should still pass.
			auto skew = Zero<mat_t>();
			vec(skew).x.y = S(2);
			vec(skew).y.x = S(-2);
			if constexpr (vt::dimension > 2)
			{
				vec(skew).x.z = S(3);
				vec(skew).z.x = S(-3);
				vec(skew).y.z = S(4);
				vec(skew).z.y = S(-4);
			}
			if constexpr (vt::dimension > 3)
			{
				vec(skew).x.w = S(5);
				vec(skew).w.x = S(-5);
				vec(skew).y.w = S(6);
				vec(skew).w.y = S(-6);
				vec(skew).z.w = S(7);
				vec(skew).w.z = S(-7);
			}
			PR_EXPECT(IsAntiSymmetric(skew));

			if constexpr (std::floating_point<S>)
			{
				// Equal-to-tolerance diagonal values are allowed; the first value above the
				// boundary should fail.
				auto tol = tiny<S>;

				auto at_tol = Zero<mat_t>();
				vec(at_tol).x.x = tol;
				PR_EXPECT(IsAntiSymmetric(at_tol, tol));

				auto over_tol = Zero<mat_t>();
				vec(over_tol).x.x = std::nextafter(tol, std::numeric_limits<S>::infinity());
				PR_EXPECT(!IsAntiSymmetric(over_tol, tol));
			}

			// Physics uses 3x3 cross-product matrices as the canonical skew-symmetric case.
			if constexpr (vt::dimension == 3 && std::floating_point<S>)
			{
				using Vec = typename vt::component_t;
				PR_EXPECT(IsAntiSymmetric(CPM<mat_t>(Vec::XAxis())));
			}
		}

		// ---- IsParallel (functions.h line ~1738) ----
		PRUnitTestMethod(IsParallelTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			auto V0 = vec_t(S(1));
			auto V1 = vec_t(S(2));

			PR_EXPECT(IsParallel(V0, V1));
			PR_EXPECT(IsParallel(V0, -V1));
			PR_EXPECT(!IsParallel(XAxis<vec_t>(), YAxis<vec_t>()));
		}

		// ---- CreateNotParallelTo (functions.h line ~1757) ----
		PRUnitTestMethod(CreateNotParallelToTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;

			constexpr auto V0 = XAxis<vec_t>();
			PR_EXPECT(!IsParallel(V0, CreateNotParallelTo(V0)));

			constexpr auto V1 = YAxis<vec_t>();
			PR_EXPECT(!IsParallel(V1, CreateNotParallelTo(V1)));
		}

		// ---- Rotate90CW and Rotate90CCW (functions.h line ~2432) ----
		PRUnitTestMethod(Rotate90CWCCWTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			// CW rotates +X toward +Y
			{
				auto v = vec_t{ S(1), S(0) };
				auto cw = Rotate90CW(v);
				PR_EXPECT(cw.x == S(0));
				PR_EXPECT(cw.y == S(1));
			}

			// CW rotates +Y toward -X
			{
				auto v = vec_t{ S(0), S(1) };
				auto cw = Rotate90CW(v);
				PR_EXPECT(cw.x == S(-1));
				PR_EXPECT(cw.y == S(0));
			}

			// CCW rotates +X toward -Y
			{
				auto v = vec_t{ S(1), S(0) };
				auto ccw = Rotate90CCW(v);
				PR_EXPECT(ccw.x == S(0));
				PR_EXPECT(ccw.y == S(-1));
			}

			// CCW rotates +Y toward +X
			{
				auto v = vec_t{ S(0), S(1) };
				auto ccw = Rotate90CCW(v);
				PR_EXPECT(ccw.x == S(1));
				PR_EXPECT(ccw.y == S(0));
			}

			// CW then CCW is identity
			{
				auto v = vec_t{ S(3), S(7) };
				PR_EXPECT(All(Rotate90CCW(Rotate90CW(v)) == v));
				PR_EXPECT(All(Rotate90CW(Rotate90CCW(v)) == v));
			}

			// CW preserves length
			{
				auto v = vec_t{ S(3), S(4) };
				PR_EXPECT(LengthSq(Rotate90CW(v)) == LengthSq(v));
				PR_EXPECT(LengthSq(Rotate90CCW(v)) == LengthSq(v));
			}

			// CW is perpendicular
			{
				auto v = vec_t{ S(5), S(2) };
				PR_EXPECT(Dot(v, Rotate90CW(v)) == S(0));
				PR_EXPECT(Dot(v, Rotate90CCW(v)) == S(0));
			}

			// Cross2D(a,b) == Dot(Rotate90CW(a), b)
			if constexpr (std::is_floating_point_v<S>)
			{
				auto a = vec_t{ S(3), S(5) };
				auto b = vec_t{ S(7), S(2) };
				PR_EXPECT(FEql(Cross(a, b), Dot(Rotate90CW(a), b)));
			}
		}

		// ---- Perpendicular (functions.h line ~1775) ----
		PRUnitTestMethod(PerpendicularTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;

			constexpr auto V0 = XAxis<vec_t>();
			auto perp = Perpendicular(V0);

			auto T = static_cast<double>(Dot(V0, perp));
			auto len = static_cast<double>(Length(perp));
			auto len0 = static_cast<double>(Length(V0));

			PR_EXPECT(FEql(T, 0.0));
			PR_EXPECT(FEql(len, len0));
		}

		// ---- Perpendicular with previous (functions.h line ~1792) ----
		PRUnitTestMethod(PerpendicularWithPreviousTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;

			constexpr auto V0 = XAxis<vec_t>();
			constexpr auto prev = YAxis<vec_t>();
			auto perp = Perpendicular(V0, prev);

			// Result should be perpendicular to V0
			PR_EXPECT(Dot(V0, perp) == S(0));

			// When previous is already perpendicular, result should favour it
			if constexpr (std::floating_point<S>)
				PR_EXPECT(FEql(Length(perp), Length(V0)));
			else
				PR_EXPECT(LengthSq(perp) > S(0));

			// When previous is zero, should still produce a valid perpendicular
			auto perp2 = Perpendicular(V0, vec_t(S(0)));
			PR_EXPECT(Dot(V0, perp2) == S(0));
		}

		// ---- Permute rank-1 (functions.h line ~1817) ----
		PRUnitTestMethod(Permute, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			constexpr auto X = XAxis<vec_t>();
			static_assert(All(Permute(X, 0) == X));
			static_assert(Permute(X, 1)[0] == S(0));
			static_assert(Permute(X, 1)[dim - 1] == S(1));
			static_assert(All(Permute(X, dim) == X));
		}

		// ---- Permute rank-2 (functions.h line ~1857) ----
		PRUnitTestMethod(PermuteMatrix, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			constexpr auto dim = vector_traits<mat_t>::dimension;

			constexpr auto I = Identity<mat_t>();
			static_assert(All(Permute(I, 0) == I));
			static_assert(All(Permute(I, dim) == I));
		}

		// ---- Orthant (functions.h line ~1894) ----
		PRUnitTestMethod(OrthantTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;
			constexpr auto dim = vt::dimension;

			constexpr uint32_t all_positive = (1u << dim) - 1u;
			static_assert(Orthant(vec_t(S(1))) == all_positive);
			static_assert(Orthant(vec_t(S(-1))) == 0u);
		}

		// ---- Transpose (functions.h line ~1909) ----
		PRUnitTestMethod(TransposeTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			constexpr auto I = Identity<mat_t>();
			PR_EXPECT(All(Transpose(I) == I));

			auto M = mat_t(S(1)) + I;
			PR_EXPECT(All(Transpose(Transpose(M)) == M));
		}

		// ---- Transpose3x3 (functions.h line ~1932) ----
		PRUnitTestMethod(Transpose3x3Tests, Quick
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Identity should be its own transpose
			PR_EXPECT(All(Transpose3x3(Identity<mat_t>()) == Identity<mat_t>()));

			// Double transpose is identity operation
			auto M = mat_t(S(1)) + Identity<mat_t>();
			PR_EXPECT(All(Transpose3x3(Transpose3x3(M)) == M));

			// Verify element positions are swapped in the 3x3 part
			if constexpr (vt::dimension >= 3)
			{
				auto A = Identity<mat_t>();
				vec(vec(A).x).y = S(2);  // A[0][1] = 2
				vec(vec(A).y).z = S(3);  // A[1][2] = 3
				vec(vec(A).z).x = S(5);  // A[2][0] = 5

				auto At = Transpose3x3(A);
				PR_EXPECT(vec(vec(At).y).x == S(2)); // transposed: A[1][0] should be 2
				PR_EXPECT(vec(vec(At).z).y == S(3)); // transposed: A[2][1] should be 3
				PR_EXPECT(vec(vec(At).x).z == S(5)); // transposed: A[0][2] should be 5

				// Original off-diag positions should be back to identity values
				PR_EXPECT(vec(vec(At).x).y == S(0));
				PR_EXPECT(vec(vec(At).y).z == S(0));
				PR_EXPECT(vec(vec(At).z).x == S(0));
			}
		}

		// ---- InvertOrthonormal (functions.h line ~1945) ----
		PRUnitTestMethod(InvertOrthonormalTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;
			using vec4_t = Vec4<S>;

			// Identity inverse is identity
			PR_EXPECT(FEql(InvertOrthonormal(Identity<mat_t>()), Identity<mat_t>()));

			// Rotation around Z by 45 degrees
			auto angle = DegreesToRadians(S(45));
			auto rot = mat_t::Transform(vec4_t::ZAxis(), angle, Origin<vec4_t>());
			auto inv = InvertOrthonormal(rot);
			PR_EXPECT(FEql(inv * rot, Identity<mat_t>()));
			PR_EXPECT(FEql(rot * inv, Identity<mat_t>()));

			// Rotation + translation
			auto pos = vec4_t(S(3), S(-7), S(11), S(1));
			auto m = mat_t::Transform(vec4_t::Normal(S(1), S(1), S(0), S(0)), DegreesToRadians(S(60)), pos);
			auto m_inv = InvertOrthonormal(m);
			PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));
			PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
		}

		// ---- InvertAffine (functions.h line ~1971) ----
		PRUnitTestMethod(InvertAffineTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using vec4_t = Vec4<S>;

			// Identity inverse is identity
			PR_EXPECT(FEql(InvertAffine(Identity<mat_t>()), Identity<mat_t>()));

			// Uniform scale (2x)
			auto scaled = Identity<mat_t>();
			vec(vec(scaled).x).x = S(2);
			vec(vec(scaled).y).y = S(2);
			vec(vec(scaled).z).z = S(2);
			auto scaled_inv = InvertAffine(scaled);
			PR_EXPECT(FEql(scaled * scaled_inv, Identity<mat_t>()));

			// Rotation + uniform scale
			auto rot = Mat3x3<S>::Rotation(ZAxis<Vec3<S>>(), DegreesToRadians(S(30)));
			rot.x = rot.x * S(3);
			rot.y = rot.y * S(3);
			rot.z = rot.z * S(3);
			if constexpr (vt::dimension == 4)
			{
				// Mat4x4: build full affine with translation
				auto pos = vec4_t(S(5), S(-2), S(8), S(1));
				auto m = mat_t(rot, pos);
				auto m_inv = InvertAffine(m);
				PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
			}
			else
			{
				// Mat3x3: just rotation + scale
				auto m = mat_t(rot);
				auto m_inv = InvertAffine(m);
				PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
			}

			// Non-uniform scale + rotation + translation
			{
				auto rot2 = Mat3x3<S>::Rotation(ZAxis<Vec3<S>>(), DegreesToRadians(S(60)));
				rot2.x = rot2.x * S(2);
				rot2.y = rot2.y * S(3);
				rot2.z = rot2.z * S(4);
				if constexpr (vt::dimension == 4)
				{
					auto pos = vec4_t(S(1), S(2), S(3), S(1));
					auto m = mat_t(rot2, pos);
					auto m_inv = InvertAffine(m);
					PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
					PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));
				}
				else
				{
					auto m = mat_t(rot2);
					auto m_inv = InvertAffine(m);
					PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
					PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));
				}
			}

			// Skewed axes (e.g. a rotated non-uniform scale) + translation. The inverse keeps an exact affine w row.
			{
				auto skew = Mat3x3<S>{ Vec3<S>(S(1), S(0), S(0)), Vec3<S>(S(1), S(1), S(0)), Vec3<S>(S(0.3), S(0.2), S(1.7)) };
				if constexpr (vt::dimension == 4)
				{
					auto m = mat_t(skew, vec4_t(S(0.5), S(-3), S(2), S(1)));
					auto m_inv = InvertAffine(m);
					PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
					PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));
					PR_EXPECT(IsAffine(m_inv));
				}
				else
				{
					auto m = mat_t(skew);
					auto m_inv = InvertAffine(m);
					PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
					PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));
				}
			}

			// Very large and very small uniform scales, where the cube of the scale is outside the floating point range.
			auto make = [](Mat3x3<S> const& rot)
			{
				if constexpr (vt::dimension == 4)
					return mat_t(rot, vec4_t(S(0), S(0), S(0), S(1)));
				else
					return mat_t(rot);
			};
			for (auto scale : { S(1e13), S(1e-13) })
			{
				auto m = make(Mat3x3<S>::Scale(scale));
				auto m_inv = InvertAffine(m);
				PR_EXPECT(FEql(m_inv, make(Mat3x3<S>::Scale(S(1) / scale))));
				PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
			}

			// Scale combined with strong skew. Rows (h,0,0), (h,l,0), (h,0,l) have the exact inverse rows (1/h,0,0), (-1/l,1/l,0), (-1/l,0,1/l).
			// With h = l = 2^-43, '1/(s*det)' overflows float. With h = 2^60, l = 2^-3, the normalised determinant is 2^-126, the smallest normal float,
			// which is the edge of the supported domain. In both cases the inverse is finite.
			for (auto [h, l] : { std::pair{ std::ldexp(S(1), -43), std::ldexp(S(1), -86) }, std::pair{ std::ldexp(S(1), 60), std::ldexp(S(1), -3) } })
			{
				auto m = make(Mat3x3<S>{ Vec3<S>(h, S(0), S(0)), Vec3<S>(h, l, S(0)), Vec3<S>(h, S(0), l) });
				auto m_inv = InvertAffine(m);
				PR_EXPECT(FEql(m_inv, make(Mat3x3<S>{ Vec3<S>(S(1) / h, S(0), S(0)), Vec3<S>(S(-1) / l, S(1) / l, S(0)), Vec3<S>(S(-1) / l, S(0), S(1) / l) })));
				if constexpr (vt::dimension == 4)
					PR_EXPECT(IsAffine(m_inv));
			}
		}

		// ---- Invert (functions.h line ~2016) ----
		PRUnitTestMethod(InvertTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto I = Identity<mat_t>();
			PR_EXPECT(FEql(Invert(I), I));

			// M * Invert(M) == I
			auto M = I * S(2);
			PR_EXPECT(FEql(M * Invert(M), I));
		}

		// ---- InvertPrecise (functions.h line ~2117) ----
		PRUnitTestMethod(InvertPreciseTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;
			using vec4_t = Vec4<S>;

			// Identity inverse is identity
			PR_EXPECT(FEql(InvertPrecise(Identity<mat_t>()), Identity<mat_t>()));

			// Non-uniform scale matrix (not orthonormal, not simple affine)
			auto m = mat_t(
				vec4_t(S(2), S(1), S(0), S(0)),
				vec4_t(S(0), S(3), S(1), S(0)),
				vec4_t(S(1), S(0), S(4), S(0)),
				vec4_t(S(5), S(-2), S(7), S(1)));
			auto m_inv = InvertPrecise(m);
			PR_EXPECT(FEql(m * m_inv, Identity<mat_t>()));
			PR_EXPECT(FEql(m_inv * m, Identity<mat_t>()));

			// Projection-like matrix (non-affine w-row)
			auto p = mat_t(
				vec4_t(S(1), S(0), S(0), S(0)),
				vec4_t(S(0), S(2), S(0), S(0)),
				vec4_t(S(0), S(0), S(1), S(1)),
				vec4_t(S(0), S(0), S(-1), S(0)));
			auto p_inv = InvertPrecise(p);
			PR_EXPECT(FEql(p * p_inv, Identity<mat_t>()));
		}

		// ---- Sqrt matrix (functions.h line ~2159) ----
		PRUnitTestMethod(MatrixSqrtTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;

			auto sqrtI = Sqrt(Identity<mat_t>());
			PR_EXPECT(FEql(sqrtI * sqrtI, Identity<mat_t>()));
		}

		// ---- Orthonorm (functions.h line ~2179) ----
		PRUnitTestMethod(OrthonormTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;

			// Identity is already orthonormal
			PR_EXPECT(FEql(Orthonorm(Identity<mat_t>()), Identity<mat_t>()));
			PR_EXPECT(IsOrthonormal(Orthonorm(Identity<mat_t>())));

			// Scaled identity should orthonormalize back
			auto scaled = Identity<mat_t>() * S(3);
			if constexpr (vt::dimension >= 4)
				vec(vec(scaled).w).w = S(1);
			PR_EXPECT(IsOrthonormal(Orthonorm(scaled)));

			// Slightly perturbed basis vectors should produce orthonormal result
			if constexpr (vt::dimension >= 3)
			{
				auto perturbed = Identity<mat_t>();
				vec(vec(perturbed).x).y = S(0.05);  // skew x column slightly
				vec(vec(perturbed).y).z = S(0.03);  // skew y column slightly
				auto result = Orthonorm(perturbed);
				PR_EXPECT(IsOrthonormal(result));
			}
			else
			{
				// Mat2x2: perturb the 2D basis
				auto perturbed = Identity<mat_t>();
				vec(vec(perturbed).x).y = S(0.1);
				auto result = Orthonorm(perturbed);
				PR_EXPECT(IsOrthonormal(result));
			}
		}

		// ---- Matrix multiply (functions.h line ~2190) ----
		PRUnitTestMethod(MatrixMultiply, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			mat_t I = Identity<mat_t>();

			mat_t M = {};
			if constexpr (vt::dimension > 0) vec(M).x = Vec(S(vt::dimension));
			if constexpr (vt::dimension > 1) vec(M).y = Vec(S(vt::dimension));
			if constexpr (vt::dimension > 2) vec(M).z = Vec(S(vt::dimension));
			if constexpr (vt::dimension > 3) vec(M).w = Vec(S(vt::dimension));

			// Mat*Vec only produces 'dimension' components. Build a vector compatible with the matrix dimension.
			Vec V = {};
			if constexpr (vt::dimension > 0) vec(V).x = S(1);
			if constexpr (vt::dimension > 1) vec(V).y = S(1);
			if constexpr (vt::dimension > 2) vec(V).z = S(1);
			if constexpr (vt::dimension > 3) vec(V).w = S(1);

			PR_EXPECT(All(I * V == V));
			PR_EXPECT(All(I * I == I));
			
			Vec R = M * V;
			auto expected = S(vt::dimension * vt::dimension);
			if constexpr (vt::dimension > 0) PR_EXPECT(vec(R).x == expected);
			if constexpr (vt::dimension > 1) PR_EXPECT(vec(R).y == expected);
			if constexpr (vt::dimension > 2) PR_EXPECT(vec(R).z == expected);
			if constexpr (vt::dimension > 3) PR_EXPECT(vec(R).w == expected);

			// Mat * scalar and scalar * Mat
			if constexpr (std::floating_point<S>)
			{
				PR_EXPECT(All((I * S(2)) * V == V * S(2)));
				PR_EXPECT(All(S(2) * I == I * S(2)));
			}
		}

		// ---- Translation (functions.h line ~2246) ----
		PRUnitTestMethod(TranslationTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto pos = Vec(S(1), S(2), S(3), S(1));
			auto T0 = Translation<mat_t>(pos);

			auto origin = Vec(S(0), S(0), S(0), S(1));
			PR_EXPECT(FEql(T0 * origin, pos));

			auto T1 = Translation<mat_t>(S(1), S(2), S(3));
			PR_EXPECT(FEql(T0, T1));
		}

		// ---- Rotation (functions.h line ~2269) ----
		PRUnitTestMethod(Rotation2DTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto R0 = Rotation<mat_t>(S(0));
			PR_EXPECT(FEql(R0, Identity<mat_t>()));

			auto R90 = Rotation<mat_t>(constants<S>::tau / S(4));
			PR_EXPECT(IsOrthonormal(R90));
		}
		PRUnitTestMethod(RotationTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto R0 = Rotation<mat_t>(Vec::ZAxis(), S(0));
			PR_EXPECT(IsOrthonormal(R0));

			auto R_full = Rotation<mat_t>(Vec::ZAxis(), constants<S>::tau);
			PR_EXPECT(FEql(R_full, Identity<mat_t>()));

			PR_EXPECT(FEql(RotationRad<mat_t>(S(0), S(0), S(0)), Identity<mat_t>()));
			PR_EXPECT(FEql(RotationDeg<mat_t>(S(0), S(0), S(0)), Identity<mat_t>()));
		}

		// ---- Rotation overloads (functions.h line ~2340) ----
		PRUnitTestMethod(RotationAxisAngleOverloads, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto axis = Vec::ZAxis();

			// Rotation(axis, angle)
			auto R0 = Rotation<mat_t>(axis, S(0));
			PR_EXPECT(FEql(R0, Identity<mat_t>()));

			// Rotation(axis, sin*axis, cos) — low-level overload
			auto R1 = Rotation<mat_t>(axis, axis * std::sin(S(0)), std::cos(S(0)));
			PR_EXPECT(FEql(R1, Identity<mat_t>()));

			// Rotation(angular_displacement) — zero displacement gives identity
			auto R2 = Rotation<mat_t>(Vec(S(0)));
			PR_EXPECT(FEql(R2, Identity<mat_t>()));

			// Rotation(from, to) — same vector gives identity
			auto R3 = Rotation<mat_t>(Vec::XAxis(), Vec::XAxis());
			PR_EXPECT(FEql(R3, Identity<mat_t>()));

			// Rotation(from, to) — X to Y is 90° about Z
			auto R4 = Rotation<mat_t>(Vec::XAxis(), Vec::YAxis());
			PR_EXPECT(IsOrthonormal(R4));
			PR_EXPECT(FEql(R4 * Vec::XAxis(), Vec::YAxis()));

			// Rotation(AxisId, AxisId) — identity when same axis
			auto R5 = Rotation<mat_t>(AxisId::PosZ, AxisId::PosZ);
			PR_EXPECT(FEql(R5, Identity<mat_t>()));

			// Rotation(AxisId, AxisId) — X to Y
			auto R6 = Rotation<mat_t>(AxisId::PosX, AxisId::PosY);
			PR_EXPECT(IsOrthonormal(R6));
			PR_EXPECT(FEql(R6 * Vec::XAxis(), Vec::YAxis()));
		}

		// ---- Scale (functions.h line ~2413) ----
		PRUnitTestMethod(ScaleTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			PR_EXPECT(All(Scale<mat_t>(S(1)) == Identity<mat_t>()));

			auto S2 = Scale<mat_t>(S(2));
			PR_EXPECT(vec(vec(S2).x).x == S(2));
			PR_EXPECT(vec(vec(S2).y).y == S(2));
		}

		// ---- Shear (functions.h line ~2441) ----
		PRUnitTestMethod(ShearTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			static_assert(All(Shear<mat_t>(S(0), S(0)) == Identity<mat_t>()));
		}
		PRUnitTestMethod(Shear3DTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			static_assert(All(Shear<mat_t>(S(0), S(0), S(0), S(0), S(0), S(0)) == Identity<mat_t>()));
		}

		// ---- LookAt (functions.h line ~2493) ----
		PRUnitTestMethod(LookAtTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto eye = Vec(S(0), S(0), S(0), S(1));
			auto at = Vec(S(0), S(0), S(-1), S(1));
			auto up = Vec(S(0), S(1), S(0), S(0));
			auto L = LookAt<mat_t>(eye, at, up);
			PR_EXPECT(IsOrthonormal(L));
		}

		// ---- ProjectionOrthographic (functions.h line ~2512) ----
		PRUnitTestMethod(ProjectionOrthographicTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto P = ProjectionOrthographic<mat_t>(S(2), S(2), S(0.1), S(100), true);
			PR_EXPECT(vec(vec(P).x).x != S(0));
		}

		// ---- ProjectionPerspective (functions.h line ~2532) ----
		PRUnitTestMethod(ProjectionPerspectiveTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto P = ProjectionPerspective<mat_t>(S(2), S(2), S(0.1), S(100), true);
			PR_EXPECT(vec(vec(P).x).x != S(0));
		}

		// ---- ProjectionPerspectiveFOV (functions.h line ~2578) ----
		PRUnitTestMethod(ProjectionPerspectiveFOVTests, Quick
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto P = ProjectionPerspectiveFOV<mat_t>(constants<S>::tau / S(4), S(1), S(0.1), S(100), true);
			PR_EXPECT(vec(vec(P).x).x != S(0));
		}

		// ---- Diagonalise (functions.h line ~2675) ----
		PRUnitTestMethod(DiagonaliseTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Diagonalise a symmetric matrix (diagonal matrix is trivially symmetric)
			auto M = Scale<mat_t>(Vec(S(3), S(2), S(1)));
			mat_t eigen_vectors;
			Vec eigen_values;
			auto D = Diagonalise(M, eigen_vectors, eigen_values);

			// Eigen values should be the diagonal elements (in some order)
			PR_EXPECT(FEql(CompSum(eigen_values), S(6)));

			// D should be diagonal (off-diagonals ≈ 0)
			PR_EXPECT(FEql(vec(vec(D).x).y, S(0)));
			PR_EXPECT(FEql(vec(vec(D).x).z, S(0)));
		}

		// ---- AxisAngle (functions.h line ~2679) ----
		PRUnitTestMethod(AxisAngleTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto [axis, angle] = AxisAngle(Identity<mat_t>());
			PR_EXPECT(FEql(angle, S(0)));
		}

		// ---- ScaleFrom (functions.h line ~2706) ----
		PRUnitTestMethod(ScaleFromTests, Quick
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			auto S0 = ScaleFrom(Identity<mat_t>());
			PR_EXPECT(vec(vec(S0).x).x == S(1));
			PR_EXPECT(vec(vec(S0).y).y == S(1));
		}

		// ---- Unscaled (functions.h line ~2721) ----
		PRUnitTestMethod(UnscaledTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		, Mat3x3<float>, Mat3x3<double>
		, Mat4x4<float>, Mat4x4<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			// Unscaled(Identity) should give Identity (columns already unit-length)
			PR_EXPECT(FEql(Unscaled(Identity<mat_t>()), Identity<mat_t>()));

			// Unscaled of a scaled matrix should be orthonormal
			auto M = Identity<mat_t>() * S(3);
			PR_EXPECT(IsOrthonormal(Unscaled(M)));
		}

		// ---- RotationToZAxis (functions.h line ~2739) ----
		PRUnitTestMethod(RotationToZAxisTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Rotating Z axis to Z should give identity
			auto R = RotationToZAxis<mat_t>(Vec::ZAxis());
			PR_EXPECT(FEql(R, Identity<mat_t>()));

			// Rotating any unit vector to Z should produce a valid rotation
			auto R2 = RotationToZAxis<mat_t>(Vec::XAxis());
			PR_EXPECT(FEql(R2 * Vec::XAxis(), Vec::ZAxis()));
		}

		// ---- OriFromDir (functions.h line ~2773) ----
		PRUnitTestMethod(OriFromDirTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Direction along +Z with axis +Z should give identity
			auto ori = OriFromDir<mat_t>(Vec::ZAxis(), AxisId::PosZ);
			PR_EXPECT(IsOrthonormal(ori));
			PR_EXPECT(FEql(vec(ori).z, Vec::ZAxis()));

			// Direction along +X with axis +X should align X axis
			auto ori2 = OriFromDir<mat_t>(Vec::XAxis(), AxisId::PosX);
			PR_EXPECT(IsOrthonormal(ori2));
			PR_EXPECT(FEql(vec(ori2).x, Vec::XAxis()));
		}

		// ---- ScaledOriFromDir (functions.h line ~2795) ----
		PRUnitTestMethod(ScaledOriFromDirTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// Scaled direction — axis column should have the length of the input direction
			auto dir = Vec(S(0), S(0), S(3));
			auto ori = ScaledOriFromDir<mat_t>(dir, AxisId::PosZ);
			PR_EXPECT(FEql(Length(vec(ori).z), S(3)));

			// Zero direction gives zero matrix
			PR_EXPECT(All(ScaledOriFromDir<mat_t>(Vec(S(0)), AxisId::PosZ) == mat_t::Zero()));
		}

		// ---- RotationVectorApprox (functions.h line ~2805) ----
		PRUnitTestMethod(RotationVectorApproxTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			auto rv = RotationVectorApprox(Identity<mat_t>(), Identity<mat_t>());
			PR_EXPECT(FEql(rv, Vec(S(0))));
		}

		// ---- CPM (functions.h line ~2824) ----
		PRUnitTestMethod(CPMTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			// CPM(v) * u == Cross(v, u)
			auto v = Vec::XAxis();
			auto u = Vec::YAxis();
			PR_EXPECT(FEql(CPM<mat_t>(v) * u, Cross(v, u)));

			// CPM is anti-symmetric
			PR_EXPECT(IsAntiSymmetric(CPM<mat_t>(v)));
		}

		// ---- ExpMap3x3 (functions.h line ~2841) ----
		PRUnitTestMethod(ExpMap3x3Tests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using Vec = typename vt::component_t;
			using S = typename vt::element_t;

			auto R = ExpMap3x3<mat_t>(Vec(S(0)));
			PR_EXPECT(FEql(R, Identity<mat_t>()));
		}

		// ---- LogMap3x3 (functions.h line ~2857) ----
		PRUnitTestMethod(LogMap3x3Tests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using Vec = typename vt::component_t;
			using S = typename vt::element_t;

			auto omega = LogMap3x3(Identity<mat_t>());
			PR_EXPECT(FEql(omega, Vec(S(0))));
		}

		// ---- RotationAt (functions.h line ~2882) ----
		PRUnitTestMethod(RotationAtTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;
			auto constexpr tol = S(0.001);

			// Compare against the exact angular displacement integral for the fixed-axis cases.
			auto expect_parallel = [&](float time, Vec avel, Vec aacc)
			{
				auto const dt = static_cast<S>(time);
				auto const expected_disp = (avel + S(0.5) * aacc * dt) * dt;
				auto const actual = RotationAt(time, Identity<mat_t>(), avel, aacc);

				PR_EXPECT(IsOrthonormal(actual));
				PR_EXPECT(FEqlAbsolute<Vec>(LogMap3x3(actual), expected_disp, tol));
			};

			// Zero time should preserve the starting orientation.
			auto const ori = Rotation<mat_t>(Vec::XAxis(), S(0.25));
			auto const unchanged = RotationAt(0.0f, ori, Vec::ZAxis(), Vec(S(0), S(0), S(2)));
			PR_EXPECT(FEql(unchanged, ori));

			// Zero angular acceleration should reduce to constant angular velocity.
			expect_parallel(1.0f, Vec(S(0), S(0), S(1)), Vec(S(0)));

			// Parallel angular acceleration should integrate to 0.5*a*t^2 from rest.
			expect_parallel(1.0f, Vec(S(0)), Vec(S(0), S(0), S(2)));

			// Non-zero initial angular velocity should add linearly to the quadratic term.
			expect_parallel(1.0f, Vec(S(0), S(0), S(1)), Vec(S(0), S(0), S(2)));

			// Negative time should follow the same integral and support exact cancellation cases.
			expect_parallel(-1.0f, Vec(S(0), S(0), S(1)), Vec(S(0), S(0), S(2)));
		}

		// ---- Lerp (functions.h line ~1554) ----
		PRUnitTestMethod(LerpTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			auto a = vec_t(S(0));
			auto b = vec_t(S(10));

			PR_EXPECT(FEql(Lerp(a, b, S(0.0)), a));
			PR_EXPECT(FEql(Lerp(a, b, S(1.0)), b));
			PR_EXPECT(FEql(Lerp(a, b, S(0.5)), vec_t(S(5))));
			PR_EXPECT(FEql(Lerp(a, b, S(0.25)), vec_t(S(2.5))));

			// Scalar Lerp
			PR_EXPECT(FEql(Lerp(S(0), S(10), S(0.5)), S(5)));
			PR_EXPECT(FEql(Lerp(S(-5), S(5), S(0.5)), S(0)));
		}

		// ---- Slerp (functions.h line ~1565) ----
		PRUnitTestMethod(SlerpTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;
			using vt = vector_traits<vec_t>;

			auto a = vec_t(S(0)); vec(a).x = S(1);
			auto b = vec_t(S(0)); vec(b).y = S(1);

			// Endpoints
			PR_EXPECT(FEql(Slerp(a, b, S(0.0)), a));
			PR_EXPECT(FEql(Slerp(a, b, S(1.0)), b));

			// Midpoint should be normalised (equal length vectors)
			auto mid = Slerp(a, b, S(0.5));
			PR_EXPECT(FEql(Length(mid), S(1)));
		}

		// ---- Quantise (functions.h line ~1577) ----
		PRUnitTestMethod(QuantiseTests, Quick
		, Vec2<float>, Vec2<double>
		, Vec3<float>, Vec3<double>
		, Vec4<float>, Vec4<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			// Scalar quantise
			PR_EXPECT(Quantise(S(0.123456), 100) == S(0.12));
			PR_EXPECT(Quantise(S(0.76), 2) == S(0.5));
			PR_EXPECT(Quantise(S(-0.76), 2) == S(-0.5));
			PR_EXPECT(Quantise(S(0.75), 2) == S(0.5));
			PR_EXPECT(Quantise(S(-0.75), 2) == S(-0.5));
			PR_EXPECT(Quantise(S(0.999), 10) == S(0.9));

			// Vector quantise
			auto v = vec_t(S(0.123456));
			auto q = Quantise(v, 100);
			PR_EXPECT(FEql(q, vec_t(S(0.12))));

			auto boundary = vec_t(S(-0.75));
			auto boundary_q = Quantise(boundary, 2);
			PR_EXPECT(FEql(boundary_q, vec_t(S(-0.5))));
		}

		// ---- SmoothStep (functions.h line ~1637) ----
		PRUnitTestMethod(SmoothStepTests, Quick
		, float, double
		) {
			using S = T;

			// SmoothStep: 0 at lo, 1 at hi, smooth in between
			PR_EXPECT(FEql(SmoothStep(S(0), S(1), S(0)), S(0)));
			PR_EXPECT(FEql(SmoothStep(S(0), S(1), S(1)), S(1)));
			PR_EXPECT(FEql(SmoothStep(S(0), S(1), S(0.5)), S(0.5)));

			// Clamped outside range
			PR_EXPECT(FEql(SmoothStep(S(0), S(1), S(-1)), S(0)));
			PR_EXPECT(FEql(SmoothStep(S(0), S(1), S(2)), S(1)));

			// SmoothStep2: same boundary conditions
			PR_EXPECT(FEql(SmoothStep2(S(0), S(1), S(0)), S(0)));
			PR_EXPECT(FEql(SmoothStep2(S(0), S(1), S(1)), S(1)));
			PR_EXPECT(FEql(SmoothStep2(S(0), S(1), S(0.5)), S(0.5)));
		}

		// ---- Step (functions.h line ~1631) ----
		PRUnitTestMethod(StepTests, Quick
		, float, double, int32_t, int64_t
		) {
			using S = T;

			// Step returns 0 below the edge, and 1 at or above it.
			PR_EXPECT(Step(S(1), S(0)) == S(0)); // hi < lo → 0
			PR_EXPECT(Step(S(1), S(1)) == S(1)); // hi == lo → 1
			PR_EXPECT(Step(S(1), S(2)) == S(1)); // hi > lo → 1
		}

		// ---- Sigmoid (functions.h line ~1653) ----
		PRUnitTestMethod(SigmoidTests, Quick
		, float, double
		) {
			using S = T;

			// Sigmoid(0) should be 0
			PR_EXPECT(FEql(Sigmoid(S(0)), S(0)));

			// Sigmoid should be odd: Sigmoid(-x) == -Sigmoid(x)
			PR_EXPECT(FEql(Sigmoid(S(1)) + Sigmoid(S(-1)), S(0)));

			// Sigmoid should be bounded in (-1, 1)
			PR_EXPECT(Sigmoid(S(1000)) < S(1));
			PR_EXPECT(Sigmoid(S(-1000)) > S(-1));
		}

		// ---- UnitCubic (functions.h line ~1662) ----
		PRUnitTestMethod(UnitCubicTests, Quick
		, float, double
		) {
			using S = T;

			// f(0) = 0, f(1) = 1, df(0.5) = 0
			PR_EXPECT(FEql(UnitCubic(S(0)), S(0)));
			PR_EXPECT(FEql(UnitCubic(S(1)), S(1)));
			PR_EXPECT(FEql(UnitCubic(S(0.5)), S(0.5)));
		}

		// ---- Rsqrt (functions.h line ~1669) ----
		PRUnitTestMethod(RsqrtTests, Quick
		, float, double
		) {
			using S = T;

			auto v = S(4);
			auto expected = S(0.5); // 1/sqrt(4) = 0.5

			// Rsqrt0: low precision
			PR_EXPECT(FEqlRelative(Rsqrt0(v), expected, S(0.01)));

			// Rsqrt1: higher precision
			PR_EXPECT(FEqlRelative(Rsqrt1(v), expected, S(0.0001)));
		}

		// ---- Log (functions.h line ~1477) ----
		PRUnitTestMethod(LogTests, Quick
		, float, double
		) {
			using S = T;

			// Log(1) == 0
			PR_EXPECT(FEql(Log(S(1)), S(0)));

			// Log(e) == 1
			PR_EXPECT(FEqlRelative(Log(Exp(S(1))), S(1), S(0.0001)));

			// Log10(100) == 2
			PR_EXPECT(FEqlRelative(Log10(S(100)), S(2), S(0.0001)));
		}

		// ---- Sector (functions.h line ~3638) ----
		PRUnitTestMethod(SectorTests, Quick
		, Vec2<float>, Vec2<double>
		) {
			using vec_t = T;
			using S = typename vector_traits<vec_t>::element_t;

			// 4 sectors: right=0, up=1, left=2, down=3
			vec_t right = {S(1), S(0)};
			vec_t up = {S(0), S(1)};
			vec_t left = {S(-1), S(0)};
			vec_t down = {S(0), S(-1)};

			PR_EXPECT(Sector(right, 4) == 0);
			PR_EXPECT(Sector(up, 4) == 1);
			PR_EXPECT(Sector(left, 4) == 2);
			PR_EXPECT(Sector(down, 4) == 3);
		}

		// ---- RandomN (functions.h line ~2922) ----
		PRUnitTestMethod(RandomNTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = vt::element_t;

			std::default_random_engine rng(42);
			auto v = RandomN<vec_t>(rng);
			if constexpr (IsRank2<vec_t>)
			{
				if constexpr (std::floating_point<S>)
				{
					if constexpr (vt::dimension > 0) PR_EXPECT(IsNormalised(vec(v).x));
					if constexpr (vt::dimension > 1) PR_EXPECT(IsNormalised(vec(v).y));
					if constexpr (vt::dimension > 2) PR_EXPECT(IsNormalised(vec(v).z));
					if constexpr (vt::dimension > 3) PR_EXPECT(IsNormalised(vec(v).w));
				}
				else
				{
					// For integer matrices, each column is an axis-aligned unit vector
					if constexpr (vt::dimension > 0) PR_EXPECT(LengthSq(vec(v).x) == S(1));
					if constexpr (vt::dimension > 1) PR_EXPECT(LengthSq(vec(v).y) == S(1));
					if constexpr (vt::dimension > 2) PR_EXPECT(LengthSq(vec(v).z) == S(1));
					if constexpr (vt::dimension > 3) PR_EXPECT(LengthSq(vec(v).w) == S(1));
				}
			}
			else
			{
				if constexpr (std::floating_point<S>)
					PR_EXPECT(IsNormalised(v));
				else
					PR_EXPECT(LengthSq(v) == S(1));
			}
		}

		// ---- Random (functions.h line ~2955) ----
		PRUnitTestMethod(RandomRangeTests, Quick
		, Vec2<float>, Vec2<double>, Vec2<int32_t>, Vec2<int64_t>
		, Vec3<float>, Vec3<double>, Vec3<int32_t>, Vec3<int64_t>
		, Vec4<float>, Vec4<double>, Vec4<int32_t>, Vec4<int64_t>
		, Mat2x2<float>, Mat2x2<double>, Mat2x2<int32_t>, Mat2x2<int64_t>
		, Mat3x3<float>, Mat3x3<double>, Mat3x3<int32_t>, Mat3x3<int64_t>
		, Mat4x4<float>, Mat4x4<double>, Mat4x4<int32_t>, Mat4x4<int64_t>
		) {
			using vec_t = T;
			using vt = vector_traits<vec_t>;
			using S = typename vt::element_t;

			std::default_random_engine rng(42);
			auto vmin = vec_t(S(-1));
			auto vmax = vec_t(S(1));
			auto v = Random<vec_t>(rng, vmin, vmax);

			// Result should be within [vmin, vmax] per element
			if constexpr (IsRank1<vec_t>)
			{
				PR_EXPECT(All(v, [](auto s) { return s >= S(-1) && s <= S(+1); }));
			}
			else if constexpr (IsRank2<vec_t>)
			{
				using C = typename vt::component_t;
				for (int i = 0; i != vt::dimension; ++i)
				{
					PR_EXPECT(All(v[i], [](auto s) { return s >= S(-1) && s <= S(+1); }));
				}
			}
		}

		// ---- Random rotation (functions.h line ~3035) ----
		PRUnitTestMethod(RandomRotationTests, Quick
		, Mat3x3<float>, Mat3x3<double>
		) {
			using mat_t = T;
			using vt = vector_traits<mat_t>;
			using S = typename vt::element_t;
			using Vec = typename vt::component_t;

			std::default_random_engine rng(42);

			// 3D random rotation about a given axis
			auto R = Random<mat_t>(rng, Vec::ZAxis(), S(0), constants<S>::tau);
			PR_EXPECT(IsOrthonormal(R));
		}

		// ---- Random 2D rotation (functions.h line ~3058) ----
		PRUnitTestMethod(Random2DRotationTests, Quick
		, Mat2x2<float>, Mat2x2<double>
		) {
			using mat_t = T;
			using S = typename vector_traits<mat_t>::element_t;

			std::default_random_engine rng(42);

			// 2D random rotation (no args — full [0, tau))
			auto R = Random<mat_t>(rng);
			PR_EXPECT(IsOrthonormal(R));

			// 2D random rotation with angle range
			auto R2 = Random<mat_t>(rng, S(0), constants<S>::tau);
			PR_EXPECT(IsOrthonormal(R2));
		}
	};
}
#endif
