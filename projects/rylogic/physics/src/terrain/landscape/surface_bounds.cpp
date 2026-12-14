//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/physics/terrain/landscape/surface_bounds.h"
#include "pr/physics/terrain/landscape/baseline_surface.hlsli"

namespace pr::physics::terrain::landscape
{
	// Style Guidance: the interval evaluator below mirrors BaselineEvaluate (baseline_surface.hlsli) step for step. When the terrain composition changes,
	// change this evaluator in the same way, so that every bound still contains the surface.
	namespace
	{
		// Thrown inside the interval evaluator when it cannot prove a bound. BoundBaseline turns it into Unbounded().
		struct BoundFailure
		{
		};

		// A closed interval of real numbers, [lo, hi].
		struct Interval
		{
			double lo;
			double hi;
		};

		// Return the interval that holds only 'value'.
		Interval Point(double value)
		{
			return Interval{value, value};
		}

		// Return the smallest interval that holds 'a' and 'b', in either order.
		Interval Between(double a, double b)
		{
			return Interval{std::min(a, b), std::max(a, b)};
		}

		// Interval sum.
		Interval operator + (Interval a, Interval b)
		{
			return Interval{a.lo + b.lo, a.hi + b.hi};
		}

		// Interval difference.
		Interval operator - (Interval a, Interval b)
		{
			return Interval{a.lo - b.hi, a.hi - b.lo};
		}

		// Interval negation.
		Interval operator - (Interval a)
		{
			return Interval{-a.hi, -a.lo};
		}

		// Shift an interval by a constant.
		Interval operator + (Interval a, double b)
		{
			return Interval{a.lo + b, a.hi + b};
		}

		// Scale an interval by a constant.
		Interval operator * (double s, Interval a)
		{
			return Between(s * a.lo, s * a.hi);
		}

		// Interval product: the extremes are among the four endpoint products.
		Interval operator * (Interval a, Interval b)
		{
			auto const p0 = a.lo * b.lo;
			auto const p1 = a.lo * b.hi;
			auto const p2 = a.hi * b.lo;
			auto const p3 = a.hi * b.hi;
			// Scalar min/max avoid the initializer-list overloads, which are not inlined in this hot path.
			return Interval{std::min(std::min(p0, p1), std::min(p2, p3)), std::max(std::max(p0, p1), std::max(p2, p3))};
		}

		// Return the smallest interval that holds both intervals.
		Interval Hull(Interval a, Interval b)
		{
			return Interval{std::min(a.lo, b.lo), std::max(a.hi, b.hi)};
		}

		// Return the overlap of two intervals that are both known to hold the same value.
		Interval Intersect(Interval a, Interval b)
		{
			// Rounding can leave a tiny gap between two touching intervals; keep the gap, which the final margin covers. A larger gap means the two
			// intervals do not hold a common value, so a bound would be wrong.
			auto const lo = std::max(a.lo, b.lo);
			auto const hi = std::min(a.hi, b.hi);
			if (lo <= hi)
				return Interval{lo, hi};
			if (lo - hi > 1e-9 * (1.0 + std::abs(lo) + std::abs(hi)))
				throw BoundFailure{};

			return Interval{hi, lo};
		}

		// Return the largest absolute value in an interval.
		double Magnitude(Interval a)
		{
			return std::max(std::abs(a.lo), std::abs(a.hi));
		}

		// Return the middle of an interval.
		double Mid(Interval a)
		{
			return 0.5 * (a.lo + a.hi);
		}

		// Return the range of x² over an interval, which is tighter than the product of the interval with itself.
		Interval Square(Interval a)
		{
			// The square is smallest at zero when the interval contains zero, and otherwise at the endpoint nearest zero.
			if (a.lo <= 0.0 && 0.0 <= a.hi)
				return Interval{0.0, Magnitude(a) * Magnitude(a)};

			auto const nearest = std::min(std::abs(a.lo), std::abs(a.hi));
			return Interval{nearest * nearest, Magnitude(a) * Magnitude(a)};
		}

		// Divide an interval by an interval of strictly positive numbers.
		Interval DivideByPositive(Interval a, Interval positive)
		{
			return a * Interval{1.0 / positive.hi, 1.0 / positive.lo};
		}

		// Bounds of a scalar field over a region: its value and its X and Y derivatives. This mirrors BaselineField (value, d/dx, d/dy).
		struct IField
		{
			Interval v;
			Interval dx;
			Interval dy;
		};

		// Return a constant field.
		IField Constant(double value)
		{
			return IField{Point(value), Point(0.0), Point(0.0)};
		}

		// Field sum.
		IField operator + (IField a, IField b)
		{
			return IField{a.v + b.v, a.dx + b.dx, a.dy + b.dy};
		}

		// Field difference.
		IField operator - (IField a, IField b)
		{
			return IField{a.v - b.v, a.dx - b.dx, a.dy - b.dy};
		}

		// Shift a field by a constant.
		IField operator + (IField a, double b)
		{
			return IField{a.v + b, a.dx, a.dy};
		}

		// Scale a field by a constant.
		IField operator * (double s, IField a)
		{
			return IField{s * a.v, s * a.dx, s * a.dy};
		}

		// Return the smallest field bounds that hold both field bounds, for example over two parts of a region.
		IField Hull(IField const& a, IField const& b)
		{
			return IField{Hull(a.v, b.v), Hull(a.dx, b.dx), Hull(a.dy, b.dy)};
		}

		// Multiply fields with the product rule; mirrors BaselineProduct.
		IField Product(IField const& a, IField const& b)
		{
			return IField{a.v * b.v, a.dx * b.v + b.dx * a.v, a.dy * b.v + b.dy * a.v};
		}

		// Clamp a field to the unit interval; mirrors BaselineClamp.
		IField Clamp01(IField f)
		{
			// Wholly clamped regions are constant.
			if (f.v.hi <= 0.0)
				return Constant(0.0);
			if (f.v.lo >= 1.0)
				return Constant(1.0);

			// Where the value can reach a clamp limit, the derivative there is zero.
			auto out = f;
			out.v = Interval{std::max(f.v.lo, 0.0), std::min(f.v.hi, 1.0)};
			if (f.v.lo <= 0.0 || f.v.hi >= 1.0)
			{
				out.dx = Hull(out.dx, Point(0.0));
				out.dy = Hull(out.dy, Point(0.0));
			}
			return out;
		}

		// Map signed noise into the unit interval; mirrors BaselineUnit.
		IField Unit(IField f)
		{
			return Clamp01(0.5 * f + 0.5);
		}

		// Smooth step between two ordered edges; mirrors BaselineSmooth.
		IField Smooth(double edge0, double edge1, IField f)
		{
			// Normalise the value range into the step parameter t. Wholly clamped regions are constant.
			auto const width = edge1 - edge0;
			auto const t = Interval{(f.v.lo - edge0) / width, (f.v.hi - edge0) / width};
			if (t.hi <= 0.0)
				return Constant(0.0);
			if (t.lo >= 1.0)
				return Constant(1.0);

			// The step t²(3 - 2t) is increasing. Its slope 6t(1 - t) is zero at both ends and peaks at t = 0.5, so the slope range is set by the clamped
			// endpoints and, if it lies inside, the peak.
			auto const lo = std::clamp(t.lo, 0.0, 1.0);
			auto const hi = std::clamp(t.hi, 0.0, 1.0);
			auto factor = Between(6.0 * lo * (1.0 - lo), 6.0 * hi * (1.0 - hi));
			if (lo <= 0.5 && 0.5 <= hi)
				factor.hi = 1.5;

			factor = (1.0 / width) * factor;
			return IField{Interval{lo * lo * (3.0 - 2.0 * lo), hi * hi * (3.0 - 2.0 * hi)}, factor * f.dx, factor * f.dy};
		}

		// Normalise a non-negative weight by a positive sum, with the quotient rule; mirrors BaselineWeight.
		IField Weight(IField const& weight, IField const& sum)
		{
			// The normalised weight is a share of the sum, so it also lies in [0, 1].
			auto const sum_sq = Square(sum.v);
			auto value = Intersect(DivideByPositive(weight.v, sum.v), Interval{0.0, 1.0});
			auto const dx = DivideByPositive(weight.dx * sum.v - sum.dx * weight.v, sum_sq);
			auto const dy = DivideByPositive(weight.dy * sum.v - sum.dy * weight.v, sum_sq);
			return IField{value, dx, dy};
		}

		// Rounded ridge of a noise field; mirrors BaselineRidge.
		IField Ridge(IField const& n, double roundness)
		{
			// The ridge is u², where u = clamp01(1 - m) and m = sqrt(n² + r²). The magnitude m follows the square of the noise range, and u falls as
			// m grows, so the value range comes from the magnitude range.
			auto const r2 = roundness * roundness;
			auto const sq = Square(n.v);
			auto const magnitude = Interval{std::sqrt(sq.lo + r2), std::sqrt(sq.hi + r2)};
			auto const unit = Interval{std::clamp(1.0 - magnitude.hi, 0.0, 1.0), std::clamp(1.0 - magnitude.lo, 0.0, 1.0)};

			// The ridge slope is -2·g(n)·dn with g(n) = u·n/m, a function of the noise value alone. Bounding g as one function keeps the fact that u
			// is small where |n/m| is large. g is odd and zero where m >= 1. For n > 0 its slope r²/m³ - 1 falls as n grows, so g rises to a single
			// peak at m = r^(2/3) and then falls back to zero. Its range is therefore set by the interval ends and any peak inside the interval.
			auto g = [r2](double value)
			{
				// Mirror the evaluator: a zero or wholly clamped magnitude gives a constant ridge.
				auto const mag = std::sqrt(value * value + r2);
				return mag > 0.0 && mag < 1.0 ? (1.0 - mag) * value / mag : 0.0;
			};
			auto shape = Between(g(n.v.lo), g(n.v.hi));
			auto const peak_m = std::cbrt(r2);
			if (peak_m < 1.0)
			{
				// Include the peaks that lie inside the noise range. With zero roundness the peak is the limit 1 next to n = 0.
				auto const peak_n = std::sqrt(std::max(peak_m * peak_m - r2, 0.0));
				auto const peak_g = r2 > 0.0 ? g(peak_n) : 1.0;
				if (n.v.lo <= peak_n && peak_n <= n.v.hi)
					shape = Hull(shape, Point(peak_g));
				if (n.v.lo <= -peak_n && -peak_n <= n.v.hi)
					shape = Hull(shape, Point(-peak_g));
			}
			return IField{Square(unit), -2.0 * (shape * n.dx), -2.0 * (shape * n.dy)};
		}

		// Map warped-space derivatives back into world XY through the domain-warp Jacobian; mirrors BaselineApplyWarp.
		IField ApplyWarp(IField const& f, IField const& warp_x, IField const& warp_y)
		{
			auto const dx = (warp_x.dx + 1.0) * f.dx + warp_y.dx * f.dy;
			auto const dy = warp_x.dy * f.dx + (warp_y.dy + 1.0) * f.dy;
			return IField{f.v, dx, dy};
		}

		// Narrow a field's value range with the mean value theorem: every value lies within (largest slope x distance) of the exact value at the centre.
		// 'half_x' and 'half_y' are the region's half widths, and the derivative bounds must hold over the whole region.
		IField Tighten(IField f, double centre_value, double half_x, double half_y)
		{
			auto const radius = Magnitude(f.dx) * half_x + Magnitude(f.dy) * half_y;
			f.v = Intersect(f.v, Interval{centre_value - radius, centre_value + radius});
			return f;
		}

		// A linear function kx·x + ky·y + k0 of the local lattice coordinates in one noise cell.
		struct Linear
		{
			double kx;
			double ky;
			double k0;
		};

		// Return the exact range of a linear function over a box: each term is independent, so the ranges add.
		Interval Range(Linear const& f, Interval x, Interval y)
		{
			return f.kx * x + f.ky * y + f.k0;
		}

		// Difference of two linear functions.
		Linear operator - (Linear const& a, Linear const& b)
		{
			return Linear{a.kx - b.kx, a.ky - b.ky, a.k0 - b.k0};
		}

		// Blend two linear functions by a constant: (1 - t)·a + t·b.
		Linear Blend(double t, Linear const& a, Linear const& b)
		{
			return Linear{a.kx + t * (b.kx - a.kx), a.ky + t * (b.ky - a.ky), a.k0 + t * (b.k0 - a.k0)};
		}

		// The noise easing polynomial increases on [0, 1], so its range comes from the endpoints.
		Interval FadeRange(Interval t)
		{
			return Interval{shared::NoiseFade(t.lo), shared::NoiseFade(t.hi)};
		}

		// The easing slope 30t²(1 - t)² is zero at both ends of [0, 1] and peaks at t = 0.5 with value 1.875.
		Interval FadeDerivativeRange(Interval t)
		{
			auto range = Between(shared::NoiseFadeDerivative(t.lo), shared::NoiseFadeDerivative(t.hi));
			if (t.lo <= 0.5 && 0.5 <= t.hi)
				range.hi = 1.875;

			return range;
		}

		// Return the range of the bilinear blend of four corner constants over a box of blend factors. A bilinear function has its extremes at the box corners.
		// Corners are indexed [x][y].
		Interval BilerpRange(Interval u, Interval v, double const (&corner)[2][2])
		{
			auto at = [&](double s, double t)
			{
				// Blend along x first, then y, as the noise does.
				auto const lower = corner[0][0] + s * (corner[1][0] - corner[0][0]);
				auto const upper = corner[0][1] + s * (corner[1][1] - corner[0][1]);
				return lower + t * (upper - lower);
			};
			auto const a = at(u.lo, v.lo);
			auto const b = at(u.hi, v.lo);
			auto const c = at(u.lo, v.hi);
			auto const d = at(u.hi, v.hi);
			return Interval{std::min(std::min(a, b), std::min(c, d)), std::max(std::max(a, b), std::max(c, d))};
		}

		// The parts of one noise lattice cell that are constant at a fixed z. With z fixed, blending the two z layers of corner ramps gives, for each
		// xy corner (a, b), a ramp m_ab = A·(lx - a) + B·(ly - b) + C that is linear in the local coordinates. The noise value is the eased bilinear blend
		// of these four ramps, and its derivatives follow from the same nested blend as NoiseCellWithDerivatives.
		struct NoiseCell
		{
			uint32_t m_seed;
			int64_t m_x0;
			int64_t m_y0;
			int64_t m_z0;
			double m_local_z;
			double m_a[2][2];
			double m_b[2][2];
			Linear m_ramp[2][2];
		};

		// Prepare the cell whose lowest corner is (x0, y0, z0), at local z coordinate 'local_z'; mirrors the corner hashing of NoiseCellWithDerivatives.
		NoiseCell MakeNoiseCell(uint32_t seed, int64_t x0, int64_t y0, int64_t z0, double local_z)
		{
			// Hash the eight corners from shared axis terms, and blend each xy corner's two gradients along z.
			auto cell = NoiseCell{.m_seed = seed, .m_x0 = x0, .m_y0 = y0, .m_z0 = z0, .m_local_z = local_z};
			auto const w = shared::NoiseFade(local_z);
			uint64_t const x_terms[2] = {shared::NoiseXTerm(x0), shared::NoiseXTerm(x0 + 1)};
			uint64_t const y_terms[2] = {shared::NoiseYTerm(y0), shared::NoiseYTerm(y0 + 1)};
			uint64_t const z_terms[2] = {shared::NoiseSeedTerm(seed) ^ shared::NoiseZTerm(z0), shared::NoiseSeedTerm(seed) ^ shared::NoiseZTerm(z0 + 1)};
			for (int ix = 0; ix != 2; ++ix)
			{
				// Each xy corner's ramp coefficients are the z blend of its two gradients.
				for (int iy = 0; iy != 2; ++iy)
				{
					auto const g0 = shared::NoiseGradient(shared::NoiseMix(x_terms[ix] ^ y_terms[iy] ^ z_terms[0]));
					auto const g1 = shared::NoiseGradient(shared::NoiseMix(x_terms[ix] ^ y_terms[iy] ^ z_terms[1]));
					auto const a = g0.x + w * (g1.x - g0.x);
					auto const b = g0.y + w * (g1.y - g0.y);
					auto const c = g0.z * local_z + w * (g1.z * (local_z - 1.0) - g0.z * local_z);
					cell.m_a[ix][iy] = a;
					cell.m_b[ix][iy] = b;
					cell.m_ramp[ix][iy] = Linear{a, b, c - ix * a - iy * b};
				}
			}
			return cell;
		}

		// Bound the noise and its lattice-unit derivatives over the local box [lx] x [ly], a part of one cell with local coordinates in [0, 1].
		IField BoundNoisePiece(NoiseCell const& cell, Interval lx, Interval ly)
		{
			// The value is a convex blend of the four ramps, so it lies in the hull of their ranges.
			auto const& m = cell.m_ramp;
			auto const u = FadeRange(lx);
			auto const v = FadeRange(ly);
			auto value = Hull(Hull(Range(m[0][0], lx, ly), Range(m[1][0], lx, ly)), Hull(Range(m[0][1], lx, ly), Range(m[1][1], lx, ly)));

			// d/dx = bilerp(u, v; A) + du·[(1 - v)(m10 - m00) + v(m11 - m01)]. The bracket is linear in v for fixed ramps, so its range is the hull of
			// its exact ranges at the two ends of the v range.
			auto const x_lower = m[1][0] - m[0][0];
			auto const x_upper = m[1][1] - m[0][1];
			auto const x_bracket = Hull(Range(Blend(v.lo, x_lower, x_upper), lx, ly), Range(Blend(v.hi, x_lower, x_upper), lx, ly));
			auto const dx = BilerpRange(u, v, cell.m_a) + FadeDerivativeRange(lx) * x_bracket;

			// d/dy = bilerp(u, v; B) + dv·[(1 - u)(m01 - m00) + u(m11 - m10)], by the same argument with the axes swapped.
			auto const y_lower = m[0][1] - m[0][0];
			auto const y_upper = m[1][1] - m[1][0];
			auto const y_bracket = Hull(Range(Blend(u.lo, y_lower, y_upper), lx, ly), Range(Blend(u.hi, y_lower, y_upper), lx, ly));
			auto const dy = BilerpRange(u, v, cell.m_b) + FadeDerivativeRange(ly) * y_bracket;

			// Narrow the value with the exact noise at the piece centre.
			auto const centre = shared::NoiseCellWithDerivatives(cell.m_seed, cell.m_x0, cell.m_y0, cell.m_z0, cell.m_x0 + 1, cell.m_y0 + 1, cell.m_z0 + 1, Mid(lx), Mid(ly), cell.m_local_z);
			return Tighten(IField{value, dx, dy}, centre.m_value, 0.5 * (lx.hi - lx.lo), 0.5 * (ly.hi - ly.lo));
		}

		// Bound one noise octave and its lattice-unit derivatives over the lattice box [x] x [y] at lattice coordinate z.
		IField BoundNoise(uint32_t seed, Interval x, Interval y, double z)
		{
			// Very wide boxes use limits that hold everywhere. Each corner ramp is a dot product of a gradient with components in {-1, 0, 1} and an
			// offset with components in [-1, 1], so |ramp| <= 3, and the noise blends ramps convexly. Each derivative is a blended gradient component
			// (at most 1) plus at most 1.875 times a ramp difference (at most 6).
			auto constexpr MaxCellsPerAxis = 8.0;
			if (!(x.hi - x.lo <= MaxCellsPerAxis) || !(y.hi - y.lo <= MaxCellsPerAxis))
				return IField{Interval{-3.0, 3.0}, Interval{-12.25, 12.25}, Interval{-12.25, 12.25}};

			// The lattice coordinates must convert to cell indices without overflow.
			auto constexpr MaxLattice = 4.0e18;
			if (!(std::abs(x.lo) < MaxLattice && std::abs(x.hi) < MaxLattice && std::abs(y.lo) < MaxLattice && std::abs(y.hi) < MaxLattice && std::abs(z) < MaxLattice))
				throw BoundFailure{};

			// Visit every lattice cell the box touches, and split each covered part into pieces of at most a quarter cell, so the corner-ramp
			// bounds stay close to the true range.
			auto constexpr MaxPiece = 0.25;
			auto const floor_z = shared::NoiseFloor(z);
			auto const z0 = static_cast<int64_t>(floor_z);
			auto const local_z = z - floor_z;
			auto const cx_end = static_cast<int64_t>(shared::NoiseFloor(x.hi));
			auto const cy_end = static_cast<int64_t>(shared::NoiseFloor(y.hi));
			auto result = std::optional<IField>{};
			for (auto cx = static_cast<int64_t>(shared::NoiseFloor(x.lo)); cx <= cx_end; ++cx)
			{
				// The part of the box inside this column of cells, in local coordinates.
				auto const lx = Interval{std::max(x.lo - static_cast<double>(cx), 0.0), std::min(x.hi - static_cast<double>(cx), 1.0)};
				auto const nx = std::max(1, static_cast<int>(std::ceil((lx.hi - lx.lo) / MaxPiece)));
				for (auto cy = static_cast<int64_t>(shared::NoiseFloor(y.lo)); cy <= cy_end; ++cy)
				{
					// The part of the column inside this cell.
					auto const ly = Interval{std::max(y.lo - static_cast<double>(cy), 0.0), std::min(y.hi - static_cast<double>(cy), 1.0)};
					auto const ny = std::max(1, static_cast<int>(std::ceil((ly.hi - ly.lo) / MaxPiece)));
					auto const cell = MakeNoiseCell(seed, cx, cy, z0, local_z);
					for (int px = 0; px != nx; ++px)
					{
						// Each piece is a box inside the cell; the union of the pieces covers the part of the box in the cell.
						auto const piece_x = Interval{lx.lo + (lx.hi - lx.lo) * px / nx, px + 1 == nx ? lx.hi : lx.lo + (lx.hi - lx.lo) * (px + 1) / nx};
						for (int py = 0; py != ny; ++py)
						{
							auto const piece_y = Interval{ly.lo + (ly.hi - ly.lo) * py / ny, py + 1 == ny ? ly.hi : ly.lo + (ly.hi - ly.lo) * (py + 1) / ny};
							auto const piece = BoundNoisePiece(cell, piece_x, piece_y);
							result = result ? Hull(*result, piece) : piece;
						}
					}
				}
			}
			return *result;
		}

		// Bound one fractal band over the box [x] x [y] of the band's input coordinates; mirrors BaselineFractal.
		IField BoundFractal(Interval x, Interval y, shared::BaselineBand const& band, bool ridged)
		{
			// Use the evaluator's exact octave phases, so each octave samples the same lattice slice.
			if (band.m_octave_count < 1 || band.m_octave_count > shared::BaselineMaxOctaveCount)
				throw BoundFailure{};

			auto sample = Constant(0.0);
			auto weight = Constant(1.0);
			auto amplitude = band.m_amplitude;
			auto frequency = double(1) / band.m_wavelength_m;
			auto slice = double(0.17320508075688773L) + static_cast<double>(band.m_seed) * (double(1) / double(65537));
			if (ridged)
				slice = double(0.38196601125010515L) + static_cast<double>(band.m_seed) * (double(1) / double(65539));

			for (int octave = 0; octave != band.m_octave_count; ++octave)
			{
				// Bound the octave's noise over the box scaled into lattice units. The frequency is positive, so scaling keeps the box ordered.
				auto z = slice + octave * double(0.6180339887498949L);
				if (ridged)
					z = slice + octave * double(0.4142135623730950L);

				auto const noise = BoundNoise(band.m_seed, frequency * x, frequency * y, z);
				auto const scaled = IField{noise.v, frequency * noise.dx, frequency * noise.dy};
				if (ridged)
				{
					// Ridged octaves are weighted by the clamped previous ridge.
					auto const ridge = Ridge(scaled, band.m_roundness);
					sample = sample + amplitude * Product(weight, ridge);
					weight = Clamp01(band.m_weight_gain * ridge);
				}
				else
				{
					sample = sample + amplitude * scaled;
				}
				frequency *= band.m_lacunarity;
				amplitude *= band.m_persistence;
			}
			return sample;
		}

		// One terrain family's blend weight and height field.
		struct Family
		{
			IField m_weight;
			IField m_height;
		};

		// Bound the normalised blend Σ wᵢ·fᵢ of families whose weights are non-negative and sum to one at every point.
		IField BoundBlend(std::span<Family const> families)
		{
			// A family whose weight is zero over the whole region has a zero weight derivative there too (the weights are continuous with continuous
			// derivatives), so it adds nothing to the value or the derivatives.
			auto value_hull = std::optional<Interval>{};
			for (auto const& family : families)
			{
				// The value hull of the active families gives the reference level for the weight-change terms below.
				if (family.m_weight.v.hi <= 0.0)
					continue;

				value_hull = value_hull ? Hull(*value_hull, family.m_height.v) : family.m_height.v;
			}
			if (!value_hull)
				throw BoundFailure{};

			// Bound Σ wᵢ·aᵢ over all weights within their ranges that sum to one, where each aᵢ lies anywhere in its own range. The weights are
			// non-negative, so the largest sum uses each aᵢ's upper end, and the best weights start every family at its lowest weight and give the
			// remaining weight to the families with the largest values first. The smallest sum is the same with lower ends and the smallest values
			// first. This keeps a family with a small weight from contributing its full range. Rounding can make the weight ranges miss a sum of
			// exactly one, so such cases fall back to the hull of the active ranges, which holds for any convex combination.
			auto weighted = [&families](auto range_of)
			{
				// Collect the active families' weight ranges and value ranges. The blend has few families, so fixed storage avoids allocation.
				struct Term
				{
					Interval w;
					Interval a;
				};
				auto constexpr MaxFamilies = 4;
				if (families.size() > MaxFamilies)
					throw BoundFailure{};

				Term terms[MaxFamilies];
				auto count = 0;
				auto hull = std::optional<Interval>{};
				auto lo_sum = 0.0;
				auto hi_sum = 0.0;
				for (auto const& family : families)
				{
					if (family.m_weight.v.hi <= 0.0)
						continue;

					auto const w = Intersect(family.m_weight.v, Interval{0.0, 1.0});
					auto const a = range_of(family);
					terms[count++] = Term{w, a};
					hull = hull ? Hull(*hull, a) : a;
					lo_sum += w.lo;
					hi_sum += w.hi;
				}
				auto constexpr Tolerance = 1e-9;
				if (!(lo_sum <= 1.0 + Tolerance && hi_sum >= 1.0 - Tolerance))
					return *hull;

				// Fill the remaining weight greedily from each end; 'pick' chooses the end of each value range and 'before' orders the families.
				auto extreme = [&terms, count, lo_sum](auto pick, auto before)
				{
					// Every family starts at its lowest weight. Repeatedly choose the best unfilled family until no weight remains.
					bool used[MaxFamilies] = {};
					auto remaining = std::max(1.0 - lo_sum, 0.0);
					auto total = 0.0;
					for (int n = 0; n != count; ++n)
					{
						// Find the best family not yet given its share.
						auto best = -1;
						for (int i = 0; i != count; ++i)
						{
							if (!used[i] && (best < 0 || before(pick(terms[i].a), pick(terms[best].a))))
								best = i;
						}
						used[best] = true;

						// Give this family as much of the remaining weight as its range allows.
						auto const extra = std::min(remaining, terms[best].w.hi - terms[best].w.lo);
						remaining -= extra;
						total += (terms[best].w.lo + extra) * pick(terms[best].a);
					}
					return total;
				};
				auto const lo = extreme([](Interval a) { return a.lo; }, [](double a, double b) { return a < b; });
				auto const hi = extreme([](Interval a) { return a.hi; }, [](double a, double b) { return a > b; });

				// Widen by a relative rounding allowance, and never exceed the hull, which always holds.
				auto const slack = Tolerance * (std::abs(hull->lo) + std::abs(hull->hi));
				return Intersect(Interval{lo - slack, hi + slack}, *hull);
			};

			// The blend's value and the Σ wᵢ·dfᵢ part of its derivatives are weighted sums of this kind. The weight derivatives sum to zero, so
			// Σ dwᵢ·fᵢ = Σ dwᵢ·(fᵢ - c) for any constant c; the middle of the value hull keeps those terms small.
			auto const c = Mid(*value_hull);
			auto value = weighted([](Family const& f) { return f.m_height.v; });
			auto dx = weighted([](Family const& f) { return f.m_height.dx; });
			auto dy = weighted([](Family const& f) { return f.m_height.dy; });
			for (auto const& family : families)
			{
				// Add the weight-change terms of the active families.
				if (family.m_weight.v.hi <= 0.0)
					continue;

				dx = dx + family.m_weight.dx * (family.m_height.v + -c);
				dy = dy + family.m_weight.dy * (family.m_height.v + -c);
			}
			return IField{value, dx, dy};
		}

	}
	namespace
	{
		// Bound the undecorated surface over the closed rectangle; mirrors BaselineEvaluate and BaselineCompose. Throws BoundFailure if no bound is proven.
		SurfaceBound BoundBaselineOrThrow(shared::BaselineRecipe const& recipe, v2d min_xy, v2d max_xy)
		{
			// The region's centre and half widths, used by every mean-value narrowing.
			auto const x = Interval{min_xy.x, max_xy.x};
			auto const y = Interval{min_xy.y, max_xy.y};
			auto const centre = shared::double2{Mid(x), Mid(y)};
			auto const half_x = 0.5 * (x.hi - x.lo);
			auto const half_y = 0.5 * (y.hi - y.lo);

			// Bound the domain warp, then the box of warped positions it can produce.
			auto const exact_warp_x = shared::BaselineFractal(centre, recipe.m_fields[6], false).x;
			auto const exact_warp_y = shared::BaselineFractal(centre, recipe.m_fields[7], false).x;
			auto const warp_x = Tighten(BoundFractal(x, y, recipe.m_fields[6], false), exact_warp_x, half_x, half_y);
			auto const warp_y = Tighten(BoundFractal(x, y, recipe.m_fields[7], false), exact_warp_y, half_x, half_y);
			auto const warped_x = x + warp_x.v;
			auto const warped_y = y + warp_y.v;
			auto const warped_centre = centre + shared::double2{exact_warp_x, exact_warp_y};

			// Bound each warped field with world-XY derivatives, then narrow it with its exact value at the centre.
			auto field = [&](int index, bool ridged)
			{
				auto const bound = ApplyWarp(BoundFractal(warped_x, warped_y, recipe.m_fields[index], ridged), warp_x, warp_y);
				return Tighten(bound, shared::BaselineFractal(warped_centre, recipe.m_fields[index], ridged).x, half_x, half_y);
			};
			auto const regional = field(0, false);
			auto const uplift = Unit(field(2, false));
			auto const selector_noise = Unit(field(1, false));
			auto const plains_detail = field(3, false);
			auto const hills_detail = field(4, false);
			auto const mountains_detail = field(5, true);
			auto const depression = Unit(field(8, false));

			// The family weights, as in BaselineCompose. The hills weight S(0.18, 0.45) - S(0.55, 0.82) is never negative, because the second step
			// is non-zero only where the first is already one; interval subtraction cannot see this, so restore it.
			auto const selector = Clamp01(selector_noise + 0.35 * (uplift + -0.5));
			auto w0 = Constant(1.0) - Smooth(0.28, 0.58, selector);
			auto w1 = Smooth(0.18, 0.45, selector) - Smooth(0.55, 0.82, selector);
			auto w2 = Smooth(0.52, 0.82, selector);
			w1.v = Intersect(w1.v, Interval{0.0, 1.0});
			auto const sum = w0 + w1 + w2;
			if (!(sum.v.lo > 2.2204460492503131e-16))
				throw BoundFailure{};

			w0 = Weight(w0, sum);
			w1 = Weight(w1, sum);
			w2 = Weight(w2, sum);

			// The family heights and their blend.
			auto const uplift_height = recipe.m_uplift_height_m;
			auto const plains = regional + uplift_height * (uplift + -0.35) + plains_detail;
			auto const hills = regional + 35.0 + uplift_height * (uplift + -0.20) + hills_detail;
			auto const mountains = regional + recipe.m_mountain_base_height_m + uplift_height * uplift + mountains_detail;
			Family const families[] = {{w0, plains}, {w1, hills}, {w2, mountains}};
			auto const land = BoundBlend(families);

			// Blend in the basin floor: h = (1 - b)·land + b·floor, with b in [0, 1]. The value lies between land and floor, and
			// dh = (1 - b)·dland + b·dfloor + db·(floor - land), whose first two terms lie in the hull of the land and floor derivatives.
			auto const shore = Smooth(recipe.m_basin_threshold - 0.1, recipe.m_basin_threshold + 0.1, depression);
			auto basin = Product(shore, Constant(1.0) - w2);
			basin.v = Intersect(basin.v, Interval{0.0, 1.0});
			auto height = land;
			if (basin.v.hi > 0.0)
			{
				// Basins can reach this region.
				auto const floor = plains + -recipe.m_basin_depth_m;
				auto const gap = floor.v - land.v;
				height.v = Intersect(land.v + basin.v * gap, Hull(land.v, floor.v));
				height.dx = Hull(land.dx, floor.dx) + basin.dx * gap;
				height.dy = Hull(land.dy, floor.dy) + basin.dy * gap;
			}

			// Narrow the height with the exact height at the centre, and add the datum.
			auto const exact = shared::BaselineEvaluate(recipe, centre);
			if (exact.m_status != 0)
				throw BoundFailure{};

			auto const slope_x = Magnitude(height.dx);
			auto const slope_y = Magnitude(height.dy);
			auto const radius = slope_x * half_x + slope_y * half_y;
			auto const absolute = Intersect(height.v + recipe.m_sea_level_bias_m, Interval{exact.m_height - radius, exact.m_height + radius});

			// Widen by a margin that covers the rounding of both this evaluator and the surface evaluator.
			auto const bound = SurfaceBound{
				.m_height_min = absolute.lo - (1e-6 + 1e-12 * std::abs(absolute.lo)),
				.m_height_max = absolute.hi + (1e-6 + 1e-12 * std::abs(absolute.hi)),
				.m_slope_max = std::sqrt(slope_x * slope_x + slope_y * slope_y) * (1.0 + 1e-12) + 1e-9,
			};
			if (!bound.Bounded())
				throw BoundFailure{};

			return bound;
		}

		// Throw invalid_argument unless [min_xy, max_xy] is a finite, ordered rectangle.
		void ValidateRectangle(v2d min_xy, v2d max_xy)
		{
			if (!std::isfinite(min_xy.x) || !std::isfinite(min_xy.y) || !std::isfinite(max_xy.x) || !std::isfinite(max_xy.y))
				throw std::invalid_argument("Surface bound rectangle must be finite");
			if (!(min_xy.x <= max_xy.x) || !(min_xy.y <= max_xy.y))
				throw std::invalid_argument("Surface bound rectangle must have min <= max on both axes");
		}

		// Return true if a decal's blend disc reaches the closed rectangle. Points on the blend radius have zero weight, but are kept to stay conservative.
		bool DecalTouches(TerrainDecal const& decal, v2d min_xy, v2d max_xy)
		{
			auto const dx = std::max(std::max(min_xy.x - decal.m_centre.x, 0.0), decal.m_centre.x - max_xy.x);
			auto const dy = std::max(std::max(min_xy.y - decal.m_centre.y, 0.0), decal.m_centre.y - max_xy.y);
			return dx * dx + dy * dy <= decal.m_blend_radius * decal.m_blend_radius;
		}

		// The decals that reach one region: the range of their heights and the sum of their largest weight slopes.
		struct DecalReach
		{
			double m_height_min = std::numeric_limits<double>::infinity();
			double m_height_max = -std::numeric_limits<double>::infinity();
			double m_weight_slope_sum = 0.0;

			// Include one decal that reaches the region.
			void Add(TerrainDecal const& decal)
			{
				// A decal weight is a smooth step across the blend ring, whose slope is at most 1.5 / ring width.
				m_height_min = std::min(m_height_min, decal.m_height);
				m_height_max = std::max(m_height_max, decal.m_height);
				m_weight_slope_sum += 1.5 / (decal.m_blend_radius - decal.m_pad_radius);
			}

			// Return 'surface' widened to cover the decorated surface.
			SurfaceBound Apply(SurfaceBound surface) const
			{
				// With P = Π(1 - wᵢ) and T the weighted mean of the decal heights, h = P·s + (1 - P)·T, so h lies between s and T. Its gradient is
				// P·∇s + ∇P·(s - T) + (1 - P)·∇T. Here |∇P| <= Σ|∇wᵢ|, |s - T| <= D (the width of the height range), and
				// |(1 - P)·∇T| <= Σ|∇wᵢ|·D because 1 - P <= Σwᵢ. So |∇h| <= |∇s| + 2·D·Σ|∇wᵢ|.
				if (m_weight_slope_sum == 0.0)
					return surface;

				auto const lo = std::min(surface.m_height_min, m_height_min);
				auto const hi = std::max(surface.m_height_max, m_height_max);
				return SurfaceBound{
					.m_height_min = lo,
					.m_height_max = hi,
					.m_slope_max = (surface.m_slope_max + 2.0 * (hi - lo) * m_weight_slope_sum) * (1.0 + 1e-12),
				};
			}
		};

		// Combine two bounds into one that holds over both regions.
		SurfaceBound Merge(SurfaceBound a, SurfaceBound b)
		{
			return SurfaceBound{
				.m_height_min = std::min(a.m_height_min, b.m_height_min),
				.m_height_max = std::max(a.m_height_max, b.m_height_max),
				.m_slope_max = std::max(a.m_slope_max, b.m_slope_max),
			};
		}

		// The identity for Merge: an empty region.
		SurfaceBound Empty()
		{
			auto constexpr inf = std::numeric_limits<double>::infinity();
			return SurfaceBound{.m_height_min = inf, .m_height_max = -inf, .m_slope_max = 0.0};
		}
	}

	// Return a bound that proves nothing.
	SurfaceBound SurfaceBound::Unbounded() noexcept
	{
		auto constexpr inf = std::numeric_limits<double>::infinity();
		return SurfaceBound{.m_height_min = -inf, .m_height_max = inf, .m_slope_max = inf};
	}

	// Return true if every limit is finite.
	bool SurfaceBound::Bounded() const noexcept
	{
		return std::isfinite(m_height_min) && std::isfinite(m_height_max) && std::isfinite(m_slope_max);
	}

	// Bound the undecorated surface over a rectangle.
	SurfaceBound BoundBaseline(shared::BaselineRecipe const& recipe, v2d min_xy, v2d max_xy)
	{
		// Outside the supported range the surface is undefined, so nothing can be proven.
		ValidateRectangle(min_xy, max_xy);
		auto const limit = recipe.m_supported_coordinate_abs_m;
		if (!(min_xy.x >= -limit && max_xy.x <= limit && min_xy.y >= -limit && max_xy.y <= limit))
			return SurfaceBound::Unbounded();

		try
		{
			return BoundBaselineOrThrow(recipe, min_xy, max_xy);
		}
		catch (BoundFailure const&)
		{
			return SurfaceBound::Unbounded();
		}
	}

	// Bound the decorated surface over a rectangle.
	SurfaceBound BoundSurface(BaselineSurface const& surface, v2d min_xy, v2d max_xy)
	{
		// Widen the undecorated bound by every decal that reaches the rectangle.
		auto const baseline = BoundBaseline(surface.Recipe(), min_xy, max_xy);
		auto reach = DecalReach{};
		for (auto const& decal : surface.Decals())
		{
			if (DecalTouches(decal, min_xy, max_xy))
				reach.Add(decal);
		}
		return reach.Apply(baseline);
	}

	// Bound every cell of the grid in parallel, then decorate them.
	SurfaceBounds::SurfaceBounds(BaselineSurface const& surface, v2d origin_xy, double cell_size, int cells_per_side)
		: m_recipe(surface.Recipe())
		, m_origin_xy(origin_xy)
		, m_cell_size(cell_size)
		, m_cells_per_side(cells_per_side)
		, m_undecorated()
		, m_levels()
	{
		// The whole region must be finite so every cell rectangle is valid.
		if (!std::isfinite(origin_xy.x) || !std::isfinite(origin_xy.y))
			throw std::invalid_argument("Surface bounds origin must be finite");
		if (!std::isfinite(cell_size) || !(cell_size > 0.0))
			throw std::invalid_argument("Surface bounds cell size must be finite and positive");
		if (cells_per_side < 1 || cells_per_side > MaxCellsPerSide)
			throw std::invalid_argument(std::format("Surface bounds cells per side must be in [1, {}]", MaxCellsPerSide));
		if (!std::isfinite(origin_xy.x + cell_size * cells_per_side) || !std::isfinite(origin_xy.y + cell_size * cells_per_side))
			throw std::invalid_argument("Surface bounds region must be finite");

		// Rows are independent and the recipe is immutable, so rows run in parallel.
		auto const n = static_cast<size_t>(cells_per_side);
		auto cells = std::vector<SurfaceBound>(n * n);
		auto rows = std::vector<int>(cells_per_side);
		std::iota(rows.begin(), rows.end(), 0);
		std::for_each(std::execution::par, rows.begin(), rows.end(), [&](int y)
		{
			// Bound each cell of this row.
			for (int x = 0; x != cells_per_side; ++x)
			{
				auto const min_xy = v2d{origin_xy.x + x * cell_size, origin_xy.y + y * cell_size};
				auto const max_xy = v2d{origin_xy.x + (x + 1) * cell_size, origin_xy.y + (y + 1) * cell_size};
				cells[y * n + x] = BoundBaseline(m_recipe, min_xy, max_xy);
			}
		});
		m_undecorated = std::make_shared<std::vector<SurfaceBound> const>(std::move(cells));
		Decorate(surface.Decals());
	}

	// Share the source's undecorated cells and decorate them.
	SurfaceBounds::SurfaceBounds(SurfaceBounds const& source, std::span<TerrainDecal const> decals)
		: m_recipe(source.m_recipe)
		, m_origin_xy(source.m_origin_xy)
		, m_cell_size(source.m_cell_size)
		, m_cells_per_side(source.m_cells_per_side)
		, m_undecorated(source.m_undecorated)
		, m_levels()
	{
		Decorate(decals);
	}

	// Reuse the undecorated cells for a surface with the same recipe.
	SurfaceBounds SurfaceBounds::Redecorate(BaselineSurface const& surface) const
	{
		// The recipe is plain data, so byte equality means the same undecorated surface.
		if (std::memcmp(&surface.Recipe(), &m_recipe, sizeof(m_recipe)) != 0)
			throw std::invalid_argument("Surface bounds can only be redecorated for a surface with the same recipe");

		return SurfaceBounds(*this, surface.Decals());
	}

	// Return the lowest corner of the covered region.
	v2d SurfaceBounds::Origin() const noexcept
	{
		return m_origin_xy;
	}

	// Return the edge length of a cell.
	double SurfaceBounds::CellSize() const noexcept
	{
		return m_cell_size;
	}

	// Return the number of cells along each side.
	int SurfaceBounds::CellsPerSide() const noexcept
	{
		return m_cells_per_side;
	}

	// Return the decorated cells.
	std::span<SurfaceBound const> SurfaceBounds::Cells() const noexcept
	{
		return m_levels.front();
	}

	// Union the pyramid entries that cover a rectangle.
	SurfaceBound SurfaceBounds::Query(v2d min_xy, v2d max_xy) const
	{
		// Only rectangles wholly inside the region are covered.
		ValidateRectangle(min_xy, max_xy);
		auto const extent = m_cell_size * m_cells_per_side;
		if (!(min_xy.x >= m_origin_xy.x && max_xy.x <= m_origin_xy.x + extent && min_xy.y >= m_origin_xy.y && max_xy.y <= m_origin_xy.y + extent))
			return SurfaceBound::Unbounded();

		// The level-0 cells that hold the rectangle's corners. The division can round across a cell edge, so each index is then moved until the cell edges,
		// computed exactly as the cells were built, enclose the corner. A corner on a cell edge may pick either neighbour, and both bounds cover it.
		auto index = [&](double coordinate, double origin)
		{
			auto cell = std::clamp(static_cast<int>(std::floor((coordinate - origin) / m_cell_size)), 0, m_cells_per_side - 1);
			while (cell != 0 && origin + cell * m_cell_size > coordinate)
				--cell;

			while (cell != m_cells_per_side - 1 && origin + (cell + 1) * m_cell_size < coordinate)
				++cell;

			return cell;
		};
		auto const x0 = index(min_xy.x, m_origin_xy.x);
		auto const x1 = index(max_xy.x, m_origin_xy.x);
		auto const y0 = index(min_xy.y, m_origin_xy.y);
		auto const y1 = index(max_xy.y, m_origin_xy.y);

		// Climb to the first level at which the rectangle spans at most 2x2 entries. Entry i at one level is the parent of entries 2i and 2i + 1 below.
		auto level = 0;
		auto side = m_cells_per_side;
		while ((x1 >> level) - (x0 >> level) > 1 || (y1 >> level) - (y0 >> level) > 1)
		{
			side = (side + 1) / 2;
			++level;
		}

		// Union the covering entries.
		auto const& entries = m_levels[level];
		auto result = Empty();
		for (auto y = y0 >> level; y <= (y1 >> level); ++y)
		{
			for (auto x = x0 >> level; x <= (x1 >> level); ++x)
				result = Merge(result, entries[static_cast<size_t>(y) * side + x]);
		}
		return result;
	}

	// Decorate the undecorated cells and build the pyramid.
	void SurfaceBounds::Decorate(std::span<TerrainDecal const> decals)
	{
		// Gather, for each cell, the decals whose blend disc reaches it. Only the cells under each decal's bounding square can be reached.
		auto const n = m_cells_per_side;
		auto level0 = std::vector<SurfaceBound>(*m_undecorated);
		if (!decals.empty())
		{
			auto reach = std::vector<DecalReach>(level0.size());
			for (auto const& decal : decals)
			{
				// The cell range under the decal's bounding square, clipped to the grid. One extra cell on each side absorbs rounding in the division;
				// DecalTouches() makes the exact test.
				auto cell = [&](double coordinate, double origin)
				{
					return std::floor(std::clamp((coordinate - origin) / m_cell_size, -2.0, static_cast<double>(n) + 1.0));
				};
				auto const r = decal.m_blend_radius;
				auto const x0 = std::max(static_cast<int>(cell(decal.m_centre.x - r, m_origin_xy.x)) - 1, 0);
				auto const x1 = std::min(static_cast<int>(cell(decal.m_centre.x + r, m_origin_xy.x)) + 1, n - 1);
				auto const y0 = std::max(static_cast<int>(cell(decal.m_centre.y - r, m_origin_xy.y)) - 1, 0);
				auto const y1 = std::min(static_cast<int>(cell(decal.m_centre.y + r, m_origin_xy.y)) + 1, n - 1);
				for (auto y = y0; y <= y1; ++y)
				{
					// Test each candidate cell against the disc.
					for (auto x = x0; x <= x1; ++x)
					{
						auto const min_xy = v2d{m_origin_xy.x + x * m_cell_size, m_origin_xy.y + y * m_cell_size};
						auto const max_xy = v2d{m_origin_xy.x + (x + 1) * m_cell_size, m_origin_xy.y + (y + 1) * m_cell_size};
						if (DecalTouches(decal, min_xy, max_xy))
							reach[static_cast<size_t>(y) * n + x].Add(decal);
					}
				}
			}
			for (size_t i = 0; i != level0.size(); ++i)
				level0[i] = reach[i].Apply(level0[i]);
		}

		// Each higher level merges 2x2 entries of the level below, rounding its side up, until one entry remains.
		m_levels.clear();
		m_levels.push_back(std::move(level0));
		for (auto side = n; side > 1;)
		{
			// Merge each entry into its parent.
			auto const next = (side + 1) / 2;
			auto level = std::vector<SurfaceBound>(static_cast<size_t>(next) * next, Empty());
			auto const& below = m_levels.back();
			for (int y = 0; y != side; ++y)
			{
				for (int x = 0; x != side; ++x)
				{
					auto& parent = level[static_cast<size_t>(y / 2) * next + x / 2];
					parent = Merge(parent, below[static_cast<size_t>(y) * side + x]);
				}
			}
			m_levels.push_back(std::move(level));
			side = next;
		}
	}
}
