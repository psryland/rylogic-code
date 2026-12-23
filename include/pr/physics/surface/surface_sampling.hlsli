//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#ifndef PR_PHYSICS_SURFACE_SAMPLING_HLSLI
#define PR_PHYSICS_SURFACE_SAMPLING_HLSLI

#ifdef __cplusplus
#include "pr/hlsl/interop.h"
#define PR_SURFACE_ODR inline
#define PR_SURFACE_IN(type) type const&
namespace pr::physics::surface
{
	using namespace pr::hlsl;
#else
#define PR_SURFACE_ODR
#define PR_SURFACE_IN(type) in type
#endif

// Compact shape-local quadrature patch. Plans are validated by BuildPlan before CPU/GPU emission.
// Kind 0 is a rectangle, 1 a tapered strip, 2 a sphere face, 3 a hemisphere face, 4 a cylinder, 5 a zero-area segment, 6 a flat disc,
// and 7 a row of equal-area cell centroids (origin is the first centre, v the step and measure the area per cell).
struct SurfacePatch
{
	float4 m_origin;
	float4 m_u;
	float4 m_v;
	float4 m_normal;
	uint m_nu;
	uint m_nv;
	uint m_kind;
	uint m_sample_end;
	float m_taper;
	float m_measure;
	uint m_pad0;
	uint m_pad1;
};

// One surface point with its represented area and outward normal, or zero area and normal for a point or segment.
// Coincident features retain each face contribution.
struct SurfaceSample
{
	float4 m_pos_local;
	float4 m_normal_local;
	float m_darea;
};

// Solid angle of a small spherical triangle. Edge differences avoid subtracting nearly equal large determinants.
PR_SURFACE_ODR float SurfaceSolidAngle(float4 a, float4 b, float4 c)
{
	float determinant = abs(dot(a.xyz, cross((b - a).xyz, (c - a).xyz)));
	return 2.0f * atan2(determinant, 1.0f + dot(a.xyz, b.xyz) + dot(b.xyz, c.xyz) + dot(c.xyz, a.xyz));
}

// Area on the unit sphere of a projected rectangular cube-face cell.
PR_SURFACE_ODR float SurfaceSphereCell(float x0, float y0, float x1, float y1)
{
	float4 a = normalize(float4(x0, y0, 1, 0));
	float4 b = normalize(float4(x1, y0, 1, 0));
	float4 c = normalize(float4(x1, y1, 1, 0));
	float4 d = normalize(float4(x0, y1, 1, 0));
	return SurfaceSolidAngle(a, b, c) + SurfaceSolidAngle(a, c, d);
}

// Emit a zero-based patch-local ordinal. The same arithmetic is compiled as C++ and HLSL.
PR_SURFACE_ODR SurfaceSample EmitSurfaceSample(PR_SURFACE_IN(SurfacePatch) patch, uint index)
{
	uint i = index / (patch.m_nv + 1);
	uint j = index % (patch.m_nv + 1);
	float u = (float)i / (float)patch.m_nu;
	float v = (float)j / (float)patch.m_nv;
	float wu = (i == 0 || i == patch.m_nu) ? 0.5f : 1.0f;
	float wv = (j == 0 || j == patch.m_nv) ? 0.5f : 1.0f;
	SurfaceSample sample;
	sample.m_pos_local = patch.m_origin + patch.m_u * u + patch.m_v * v;
	sample.m_normal_local = patch.m_normal;
	sample.m_darea = patch.m_measure * wu * wv / ((float)patch.m_nu * (float)patch.m_nv);
	switch (patch.m_kind)
	{
		case 7:
		{
			// The plan stores the centroid row directly, without boundary nodes.
			sample.m_pos_local = patch.m_origin + patch.m_v * (float)index;
			sample.m_darea = patch.m_measure;
			return sample;
		}
		case 0:
		{
			return sample;
		}
		case 1:
		{
			// Integrate the bilinear nodal basis against the strip's linearly varying width.
			sample.m_pos_local = patch.m_origin + patch.m_u * u + patch.m_v * (v * (1.0f - patch.m_taper * u));
			wu = i == 0 ? (3.0f - patch.m_taper) / 6.0f : (3.0f - 2.0f * patch.m_taper) / 6.0f;
			sample.m_darea = patch.m_measure * wu * wv / (float)patch.m_nv;
			if (i == 1 && patch.m_taper == 1.0f)
				sample.m_darea = patch.m_measure / 6.0f;

			return sample;
		}
		case 2:
		case 3:
		{
			// Each node owns a quarter of every incident spherical cell, including face-boundary nodes.
			float4 direction = sample.m_pos_local;
			direction.w = 0.0f;
			direction = normalize(direction);
			sample.m_normal_local = direction;
			sample.m_pos_local = direction * patch.m_taper;
			sample.m_pos_local.w = 1.0f;
			float area = 0.0f;
			for (uint di = 0; di != 2; ++di)
			{
				for (uint dj = 0; dj != 2; ++dj)
				{
					if (i + di == 0 || i + di > patch.m_nu || j + dj == 0 || j + dj > patch.m_nv)
						continue;

					float x0 = -1.0f + 2.0f * (float)(i + di - 1) / (float)patch.m_nu;
					float y0 = -1.0f + 2.0f * (float)(j + dj - 1) / (float)patch.m_nv;
					float x1 = -1.0f + 2.0f * (float)(i + di) / (float)patch.m_nu;
					float y1 = -1.0f + 2.0f * (float)(j + dj) / (float)patch.m_nv;
					if (patch.m_kind == 2)
					{
						area += SurfaceSphereCell(x0, y0, x1, y1);
					}
					else
					{
						// Hemisphere patches may cover half a cube face, so derive their solid angles from the actual patch corners.
						float4 a = patch.m_origin + patch.m_u * ((x0 + 1) * 0.5f) + patch.m_v * ((y0 + 1) * 0.5f);
						float4 b = patch.m_origin + patch.m_u * ((x1 + 1) * 0.5f) + patch.m_v * ((y0 + 1) * 0.5f);
						float4 c = patch.m_origin + patch.m_u * ((x1 + 1) * 0.5f) + patch.m_v * ((y1 + 1) * 0.5f);
						float4 d = patch.m_origin + patch.m_u * ((x0 + 1) * 0.5f) + patch.m_v * ((y1 + 1) * 0.5f);
						a.w = b.w = c.w = d.w = 0;
						a = normalize(a); b = normalize(b); c = normalize(c); d = normalize(d);
						area += SurfaceSolidAngle(a, b, c) + SurfaceSolidAngle(a, c, d);
					}
				}
			}
			sample.m_darea = 0.25f * patch.m_measure * area;
			if (patch.m_kind == 3)
				sample.m_pos_local += patch.m_normal;
			return sample;
		}
		case 4:
		{
			// Use radial normals on the periodic cylindrical side while retaining the rectangular grid's area weights.
			float angle = 6.2831853071795864769f * v;
			sample.m_normal_local = float4(cos(angle), sin(angle), 0, 0);
			sample.m_pos_local = patch.m_origin + u * patch.m_u + patch.m_taper * sample.m_normal_local;
			return sample;
		}
		case 5:
		{
			// Emit endpoint-inclusive positional coverage without assigning area or a normal to lower-dimensional geometry.
			sample.m_pos_local = patch.m_origin + patch.m_u * ((float)index / (float)patch.m_nu);
			sample.m_normal_local = float4(0, 0, 0, 0);
			sample.m_darea = 0;
			return sample;
		}
		case 6:
		{
			// Place nodes on a polar grid over the disc spanned by 'm_u' and 'm_v'. 'u' is the radius fraction and 'v' the angle fraction.
			// Each node owns the ring between the radial mid-points on either side of it, so the weights sum exactly to the disc area.
			// The angular rule is periodic, so the first and last angular nodes coincide and each carries half weight.
			float angle = 6.2831853071795864769f * v;
			sample.m_pos_local = patch.m_origin + u * (cos(angle) * patch.m_u + sin(angle) * patch.m_v);
			float s_lo = max(0.0f, ((float)i - 0.5f) / (float)patch.m_nu);
			float s_hi = min(1.0f, ((float)i + 0.5f) / (float)patch.m_nu);
			sample.m_darea = patch.m_measure * (s_hi * s_hi - s_lo * s_lo) * wv / (float)patch.m_nv;
			return sample;
		}
		default:
		{
			// Host validation excludes unknown patch kinds from uploaded plans.
			sample.m_darea = 0.0f;
			return sample;
		}
	}
}

#ifdef __cplusplus
}
#endif
#undef PR_SURFACE_ODR
#undef PR_SURFACE_IN
#endif
