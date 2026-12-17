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

// Return the facing cosine 'cos_angle' between a mean surface normal and a direction, softened for a surface whose RMS slope is 'width'. It equals
// 'cos_angle' from 'width' up, falls smoothly to zero at '-width', and is zero below that. The value and slope are continuous, so a highlight that uses
// it fades out, rather than stopping, as the direction passes behind the mean surface. The result is in [0, 1], like a facing cosine, even for widths above 1.
float MicrofacetFacing(float cos_angle, float width)
{
	// The blend is the quadratic that meets the line with the same value and slope at 'width', and is zero with zero slope at '-width'.
	// A width above 1 is never reached by 'cos_angle', and the quadratic would then exceed 1, so it stops at 1.
	if (cos_angle >= width)
		return cos_angle;

	float t = max(cos_angle + width, 0.0f);
	return min(t * t / (4.0f * width), 1.0f);
}

// Returns the specular light, per unit of light intensity, that a surface made of many tiny mirrors reflects towards the eye from a light travelling
// in 'ws_light_direction'. 'fresnel_f0' is the reflectivity viewed straight on, and 'slope_variance' is the mean square slope of the mirrors, which
// must be positive. 'light_radius' is the angular radius, in radians, of the light's disc, or zero for a point light. The facing factor (N.L) is
// included. Unlike 'LightSpecular', the highlight brightens towards grazing angles and stretches along the view, the way sunlight on water forms a
// column. 'ws_norm' is the mean direction of the mirrors, so the highlight fades out smoothly, rather than stopping, as the light or the eye passes
// behind it by up to the mirrors' RMS slope: some mirrors still face both. A disc whose centre is below the surface's horizon still lights it while part
// of the disc is above the horizon.
float LightSpecularMicrofacet(in float4 ws_light_direction, in float4 ws_norm, in float4 ws_toeye_norm, in float fresnel_f0, in float slope_variance, in float light_radius)
{
	// The mirrors tilt from the mean normal by about their RMS slope, so light and views up to that far behind the mean surface still reach some of them.
	// Beyond that nothing reflects. A disc can still reach them while its centre is less than its radius further behind. The light is tested again
	// after a disc picks its point nearest the mirror direction, since that point can face the mirrors while the disc's centre does not.
	float3 n = normalize(ws_norm.xyz);
	float3 l0 = -ws_light_direction.xyz;
	float3 v = ws_toeye_norm.xyz;
	float n_dot_v = dot(n, v);
	float rms_slope = sqrt(slope_variance);
	if (dot(n, l0) <= -(sin(light_radius) + rms_slope) || n_dot_v <= -rms_slope)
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
	float n_dot_l = MicrofacetFacing(dot(n, l), rms_slope);
	if (n_dot_l <= 0.0f)
		return 0.0f;

	// The view's facing is softened in the same way.
	float n_dot_v_soft = MicrofacetFacing(n_dot_v, rms_slope);

	// The mirrors that reflect the light to the eye face along the half vector. Their share comes from the Beckmann distribution, in which the mirror
	// slopes have a Gaussian spread with mean square slope 'm2', as measured for wind-blown sea. It is valid for any positive 'm2', including slopes
	// steeper than 45 degrees. With 'c' the cosine of the half vector to the mean normal, it is exp(-tan²/m2) / (π m2 c⁴), peaking at 1/(π m2).
	// Widening the highlight by the disc would add energy, so its peak is lowered by the ratio of the mirrors' slope variance to the variance
	// including the disc. A disc of radius 'R' spreads the half vector by about R/2.
	float3 h = normalize(l + v);
	float m2 = slope_variance;
	float c = saturate(dot(n, h));
	float c2 = max(c * c, TINY);
	float disc_normalisation = m2 / (m2 + 0.25f * light_radius * light_radius);
	float distribution = disc_normalisation * exp((c2 - 1.0f) / (m2 * c2)) / (0.5f * tau * m2 * c2 * c2);

	// Schlick's approximation of the Fresnel reflectance uses the view angle to the surface normal, not to the half vector. Near the mirror direction
	// the two are the same. Away from it, the half vector is far from the normal only because the highlight is wider than the real light's disc, so
	// the surface's own reflectance keeps the highlight as faint as the environment reflection where the surface is viewed from above.
	float fresnel = fresnel_f0 + (1.0f - fresnel_f0) * pow(1.0f - saturate(n_dot_v), 5.0f);

	// Mirrors hide each other at grazing angles. Smith's masking with Schlick's fit for this slope variance limits the brightness there, instead of
	// letting it grow without bound as the view becomes parallel to the surface. The reflected light is D F G / (4 N.L N.V), times N.L. The softened
	// facings keep this finite and positive while the light or the eye is slightly behind the mean surface.
	float k = sqrt(m2 * (4.0f / tau));
	float masking = (n_dot_l / (n_dot_l * (1.0f - k) + k)) * (n_dot_v_soft / (n_dot_v_soft * (1.0f - k) + k));

	// The view's softened facing in 'masking' cancels against the 1/N.V term, so it does not fade the highlight. A separate fade, from full while the
	// eye is in front of the mean surface to zero at the RMS slope behind it, makes moving wave normals lose the highlight gradually.
	float view_fade = smoothstep(-rms_slope, 0.0f, n_dot_v);
	return distribution * fresnel * masking * view_fade / (4.0f * max(n_dot_v_soft, TINY));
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

		// Skip lights that do not face the surface. The microfacet highlight has its own softer facing test (see LightSpecularMicrofacet), so lights
		// slightly behind a rough surface still give it a highlight.
		float4 ws_light_dir = LightDirectionAt(light, ws_pos);
		float disc_radius = fresnel_f0 > 0.0f && DirectionalLight(light) ? light_radius : 0.0f;
		float facing = LightFacing(ws_light_dir, ws_norm, unlit_diff.a);
		if (facing <= 0.0f && fresnel_f0 <= 0.0f)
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
