//***********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2010
//***********************************************
#ifndef PR_VIEW3D_SHADER_PHONG_LIGHTING_HLSLI
#define PR_VIEW3D_SHADER_PHONG_LIGHTING_HLSLI
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/lighting_cbuf.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/lights.hlsli"

// Returns the intensity of light travelling in 'ws_light_dir' that reflects from a surface with normal 'ws_norm' and transparency 'alpha'.
// Semi-transparent surfaces are also lit from behind, in proportion to their transparency.
float LightFacing(in float4 ws_light_dir, in float4 ws_norm, in float alpha)
{
	float brightness = -dot(ws_light_dir, ws_norm);
	return lerp(saturate(brightness), (1.0 - alpha) * abs(brightness), 1.0 - alpha);
}

// Returns the normalised Blinn-Phong specular response for a given incident light direction and surface normal.
float LightSpecular(in float4 ws_light_direction, in float specular_power, in float4 ws_norm, in float4 ws_toeye_norm, in float alpha)
{
	float4 ws_H = normalize(ws_toeye_norm - ws_light_direction);
	float brightness = dot(ws_norm, ws_H);
	brightness = lerp(saturate(brightness), (1.0 - alpha) * abs(brightness), 1.0 - alpha);
	specular_power = max(specular_power, 1.0f);
	return ((specular_power + 8.0f) / (4.0f * tau)) * pow(saturate(brightness), specular_power);
}

// Returns the specular light, per unit of light intensity, that a surface made of many tiny mirrors reflects towards the eye from a light travelling
// in 'ws_light_direction'. 'fresnel_f0' is the reflectivity viewed straight on, and 'slope_variance' is the mean square slope of the mirrors, which
// must be positive. Variances above 1 give the same, widest highlight as 1. 'light_radius' is the angular radius, in radians, of the light's disc,
// or zero for a point light. The facing factor (N.L) is included. Unlike 'LightSpecular', the highlight brightens towards grazing angles and stretches
// along the view, the way sunlight on water forms a column, and it is lit only from the front. A disc whose centre is below the surface's horizon
// still lights it while part of the disc is above the horizon.
float LightSpecularMicrofacet(in float4 ws_light_direction, in float4 ws_norm, in float4 ws_toeye_norm, in float fresnel_f0, in float slope_variance, in float light_radius)
{
	// Only light arriving at the front, seen from the front, reflects. Part of a disc is in front while its centre is less than its radius below the horizon.
	float3 n = normalize(ws_norm.xyz);
	float3 l0 = -ws_light_direction.xyz;
	float3 v = ws_toeye_norm.xyz;
	float n_dot_v = dot(n, v);
	if (dot(n, l0) <= -sin(light_radius) || n_dot_v <= 0.0f)
		return 0.0f;

	// A light with a disc is treated as a point light at the point of its disc closest to the mirror direction. Inside the disc's reflection the
	// surface sees the light straight on, so a calm surface reflects an image as wide as the disc in every direction, even at grazing angles where
	// tilting the mirrors sideways barely moves the reflection.
	float3 l = l0;
	if (light_radius > 0.0f)
	{
		// Move the light direction towards the mirror direction by at most the disc's radius.
		float3 r = 2.0f * n_dot_v * n - v;
		float cos_r = dot(r, l0);
		float3 towards = r - l0 * cos_r;
		float towards_len = length(towards);
		if (cos_r >= cos(light_radius))
			l = r;
		else if (towards_len > TINY)
			l = l0 * cos(light_radius) + (towards / towards_len) * sin(light_radius);
	}
	// The chosen point of a disc can still be behind the surface when the mirror direction is far from the disc.
	float n_dot_l = dot(n, l);
	if (n_dot_l <= 0.0f)
		return 0.0f;

	// The mirrors that reflect the light to the eye face along the half vector. Their share comes from a normalised Blinn-Phong distribution whose
	// power matches the mean square slope 'm2' (power = 2/m2 - 2). The power is zero, a uniform spread, at m2 = 1, and a larger variance would make it
	// negative and brighten the highlight away from the mirror direction, so 'm2' stops at 1. Widening the highlight by the disc would add energy, so its
	// peak is lowered by the ratio of the mirrors' slope variance to the variance including the disc. A disc of radius 'R' spreads the half vector by about R/2.
	float3 h = normalize(l + v);
	float m2 = min(slope_variance, 1.0f);
	float power = 2.0f / m2 - 2.0f;
	float disc_normalisation = m2 / (m2 + 0.25f * light_radius * light_radius);
	float distribution = disc_normalisation * ((power + 2.0f) / tau) * pow(saturate(dot(n, h)), power);

	// Schlick's approximation of the Fresnel reflectance uses the view angle to the surface normal, not to the half vector. Near the mirror direction
	// the two are the same. Away from it, the half vector is far from the normal only because the highlight is wider than the real light's disc, so
	// the surface's own reflectance keeps the highlight as faint as the environment reflection where the surface is viewed from above.
	float fresnel = fresnel_f0 + (1.0f - fresnel_f0) * pow(1.0f - saturate(n_dot_v), 5.0f);

	// Mirrors hide each other at grazing angles. Smith's masking with Schlick's fit for this slope variance limits the brightness there, instead of
	// letting it grow without bound as the view becomes parallel to the surface. The reflected light is D F G / (4 N.L N.V), times N.L.
	float k = sqrt(m2 * (4.0f / tau));
	float masking = (n_dot_l / (n_dot_l * (1.0f - k) + k)) * (n_dot_v / (n_dot_v * (1.0f - k) + k));
	return distribution * fresnel * masking / (4.0f * n_dot_v);
}

// Return the colour due to scene lighting. Returns 'unlit_diff' if 'ws_norm' is zero.
// 'lights' contains 'light_count' world space lights. Shadows are sampled with 'SampleLightShadow', see lights.hlsli.
// 'specular_scale' scales the specular highlights of every light: 1 for the full highlights, 0 for a matte surface.
// 'fresnel_f0' selects the highlight model. Zero gives the Blinn-Phong highlight with each light's specular power. A positive value gives a microfacet
// highlight (see LightSpecularMicrofacet) with that straight-on reflectivity, whose width comes from 'slope_variance', the positive mean square slope
// of the surface detail too fine for 'ws_norm' to show. The microfacet highlight ignores the lights' specular powers. 'light_radius' is the angular
// radius, in radians, of directional lights' discs for the microfacet highlight; other lights are points.
float4 Illuminate(StructuredBuffer<Light> lights, int light_count, float3 ambient, float4 ws_pos, float4 ws_norm, float4 ws_cam, float4 unlit_diff, float specular_scale, float fresnel_f0, float slope_variance, float light_radius)
{
	// Notes:
	//  - Lighting should not change the alpha value.
	//    If the thing was semi transparent coming in, casting light on it shouldn't change it.
	//  - Simple lighting is calibrated to approximately match PBR for rough dielectric materials under the same light values.
	//  - Light intensity is carried in 'light.colour.a' and scales diffuse and specular light, but not ambient or emissive/unlit colour.

	// Surfaces without normals cannot be lit
	float has_norm = dot(ws_norm, ws_norm); // 1 for normals, 0 for not
	if (has_norm <= TINY)
	{
		return unlit_diff;
	}

	// Ambient light is applied once, independent of the lights
	float4 ws_toeye_norm = normalize(ws_cam - ws_pos);
	float3 lit = ambient * unlit_diff.rgb;

	// Accumulate the diffuse and specular light from each light
	for (int i = 0; i != light_count; ++i)
	{
		// Skip lights that cannot reach this point
		Light light = lights[i];
		float attenuation = LightAttenuation(light, ws_pos);
		if (attenuation <= 0.0f)
			continue;

		// Skip lights that do not face the surface. A microfacet highlight from a light's disc can remain while part of the disc is above the horizon.
		float4 ws_light_dir = LightDirectionAt(light, ws_pos);
		float disc_radius = fresnel_f0 > 0.0f && DirectionalLight(light) ? light_radius : 0.0f;
		float facing = LightFacing(ws_light_dir, ws_norm, unlit_diff.a);
		if (facing <= 0.0f && -dot(ws_light_dir.xyz, normalize(ws_norm.xyz)) <= -sin(disc_radius))
			continue;

		// Lambert diffuse plus the specular highlight, scaled by the light intensity and shadowing. The Blinn-Phong highlight is scaled by the facing
		// like the diffuse light; the microfacet highlight includes its own facing factor.
		float scale = attenuation * light.colour.a * LightShadowVisibility(light, ws_pos, ws_norm);
		float3 diffuse = facing * (light.colour.rgb * unlit_diff.rgb) / (0.5f * tau);
		float highlight = fresnel_f0 > 0.0f
			? LightSpecularMicrofacet(ws_light_dir, ws_norm, ws_toeye_norm, fresnel_f0, slope_variance, disc_radius)
			: facing * LightSpecular(ws_light_dir, light.specular.a, ws_norm, ws_toeye_norm, unlit_diff.a);
		float3 specular = specular_scale * light.specular.rgb * highlight;
		lit += scale * (diffuse + specular);
	}

	return float4(saturate(lit), unlit_diff.a);
}

#endif
