using System;

namespace Rylogic.Audio.Authoring;

/// <summary>
/// Changes the pitch and the length of audio independently. The audio is first stretched in time without changing its pitch, then resampled, which
/// scales its pitch and length together. Choosing the stretch so the two stages combine gives any pitch factor with any length factor.
/// </summary>
public static class PitchStretcher
{
	/// <summary>
	/// The length of each overlapping grain used by the time stretch, in frames (32 ms). Buffers too short to hold several grains use shorter grains,
	/// down to <see cref="MinGrainFrames"/>.
	/// </summary>
	public const int GrainFrames = 1536;

	/// <summary>The shortest grain the time stretch uses, in frames.</summary>
	public const int MinGrainFrames = 32;

	/// <summary>The number of zero crossings each side of the resampling filter's centre. More gives a sharper filter at a higher cost.</summary>
	private const int FilterZeroCrossings = 16;

	/// <summary>
	/// 'buffer' with its pitch multiplied by 'pitch' and its length by 'length'; both must be positive. The result has at least one frame, the same
	/// channels and no loop start.
	/// </summary>
	public static AudioBuffer Process(AudioBuffer buffer, double pitch, double length)
	{
		// Resampling by 'pitch' scales the length by 1/pitch, so the stretch makes up the difference to reach 'length'
		var frames = Math.Max(1, (int)Math.Round(buffer.Frames * length));
		var stretched = Stretch(buffer, length * pitch);
		return Resample(stretched, frames);
	}

	/// <summary>
	/// 'buffer' made 'factor' times longer without changing its pitch. Grains of the input are overlap-added at a fixed spacing in the output. Each grain
	/// is read with its centre near where the output grain's centre maps to in the input, at the offset that best matches the audio that would naturally
	/// have followed the previous grain, so waveforms join without phase jumps.
	/// </summary>
	private static AudioBuffer Stretch(AudioBuffer buffer, double factor)
	{
		// An unchanged length needs no grains
		var channels = buffer.Channels;
		var in_frames = buffer.Frames;
		var out_frames = Math.Max(1, (int)Math.Round(in_frames * factor));
		if (out_frames == in_frames)
			return buffer;

		// Short buffers use shorter (even length) grains, so at least four hops fit in both the input and the output and the content is spread across the
		// whole output rather than copied in place. The alignment search range scales with the grain.
		var grain = Math.Clamp((Math.Min(in_frames, out_frames) / 2) & ~1, MinGrainFrames, GrainFrames);
		var search = grain / 4;

		// Grains overlap by half; a periodic Hann window at that spacing sums to one, so overlap-adding keeps the level
		var hop = grain / 2;
		var window = new double[grain];
		for (int i = 0; i != grain; ++i)
			window[i] = 0.5 - 0.5 * Math.Cos(2 * Math.PI * i / grain);

		// The alignment search compares every channel, padded with silence so grains near either end can be read without bounds checks.
		// A mono mix would cancel out channels in opposite phase and leave nothing to align.
		var pad = grain + search + hop;
		var padded = new double[(in_frames + 2 * pad) * channels];
		for (int i = 0; i != in_frames * channels; ++i)
			padded[pad * channels + i] = buffer.Samples[i];

		// The first grain starts half a grain before the output and is read from the same place in the input, so the start is unchanged.
		// The output accumulates grains plus the window weight at each frame, which corrects the level where fewer grains overlap, at the ends.
		var output = new double[out_frames * channels];
		var weight = new double[out_frames];
		var previous = -hop;
		for (var out_start = -hop; out_start < out_frames; out_start += hop)
		{
			// Later grains search around where this grain's centre maps to in the input, for the best match with what followed the previous grain
			var nominal = (int)Math.Round((out_start + hop) / factor) - hop;
			var source = out_start == -hop ? -hop : BestOffset(padded, channels, pad, grain, search, previous + hop, nominal);
			previous = source;

			// Overlap-add the grain, reading silence outside the input
			for (int i = 0; i != grain; ++i)
			{
				// Output frames past either end are dropped
				var o = out_start + i;
				var s = source + i;
				if (o < 0 || o >= out_frames)
					continue;

				weight[o] += window[i];
				if (s < 0 || s >= in_frames)
					continue;

				for (int c = 0; c != channels; ++c)
					output[o * channels + c] += buffer.Samples[s * channels + c] * window[i];
			}
		}

		// Normalise by the window weight, which is one wherever two grains overlap
		var samples = new float[output.Length];
		for (int f = 0; f != out_frames; ++f)
		{
			// The weight is only near zero at a frame no grain covers, which can only happen at the very edges
			var w = weight[f] > 1e-6 ? weight[f] : 1.0;
			for (int c = 0; c != channels; ++c)
				samples[f * channels + c] = (float)(output[f * channels + c] / w);
		}
		return new AudioBuffer(samples, channels);
	}

	/// <summary>
	/// The input frame within 'search' frames of 'nominal' where a grain of 'grain' frames best matches the grain at 'target'. The score is the sum of
	/// each channel's correlation over the padded, interleaved samples 'padded', whose frame 0 is at frame 'pad'; all channels share the offset.
	/// </summary>
	private static int BestOffset(double[] padded, int channels, int pad, int grain, int search, int target, int nominal)
	{
		// Positions are clamped so every compared sample lies in the padded input; every second frame is enough to find the alignment
		var limit = padded.Length / channels - pad - grain;
		target = Math.Clamp(target, -pad, limit);
		var best = Math.Clamp(nominal, -pad + search, limit - search);
		var best_score = double.NegativeInfinity;
		for (int offset = -search; offset <= search; ++offset)
		{
			// Unnormalised correlation, which favours both a matching shape and a similar level
			var candidate = Math.Clamp(nominal + offset, -pad, limit);
			var score = 0.0;
			for (int i = 0; i < grain; i += 2)
			{
				// Each channel is matched against itself, so channels in opposite phase add to the score rather than cancelling
				var a = (pad + candidate + i) * channels;
				var b = (pad + target + i) * channels;
				for (int c = 0; c != channels; ++c)
					score += padded[a + c] * padded[b + c];
			}
			if (score > best_score)
			{
				best_score = score;
				best = candidate;
			}
		}
		return best;
	}

	/// <summary>
	/// 'buffer' resampled to 'frames' frames, which scales its pitch by the ratio of the input length to the output length. A windowed-sinc filter
	/// interpolates between samples and, when shortening, removes frequencies that would otherwise fold back as distortion.
	/// </summary>
	private static AudioBuffer Resample(AudioBuffer buffer, int frames)
	{
		// The same length needs no resampling
		var channels = buffer.Channels;
		var in_frames = buffer.Frames;
		if (frames == in_frames)
			return buffer;

		// 'step' is the input distance between output frames. The filter's cutoff, as a fraction of the input Nyquist frequency, drops below one when
		// output frames are further apart than input frames, and the filter widens to match.
		var step = (double)in_frames / frames;
		var cutoff = Math.Min(1.0, 1.0 / step);
		var half_width = FilterZeroCrossings / cutoff;
		var samples = new float[frames * channels];
		var sums = new double[channels];
		for (int j = 0; j != frames; ++j)
		{
			// The output frame's position in the input, and the input frames under the filter; samples outside the input are silent
			var x = j * step;
			var first = Math.Max(0, (int)Math.Ceiling(x - half_width));
			var last = Math.Min(in_frames - 1, (int)Math.Floor(x + half_width));
			Array.Clear(sums);
			for (int i = first; i <= last; ++i)
			{
				// A low-pass sinc tapered by a Blackman window, so the filter ends smoothly at its half width
				var t = x - i;
				var u = t / half_width;
				var blackman = 0.42 + 0.5 * Math.Cos(Math.PI * u) + 0.08 * Math.Cos(2 * Math.PI * u);
				var arg = Math.PI * cutoff * t;
				var sinc = Math.Abs(arg) < 1e-12 ? 1.0 : Math.Sin(arg) / arg;
				var h = cutoff * sinc * blackman;
				for (int c = 0; c != channels; ++c)
					sums[c] += buffer.Samples[i * channels + c] * h;
			}
			for (int c = 0; c != channels; ++c)
				samples[j * channels + c] = (float)sums[c];
		}
		return new AudioBuffer(samples, channels);
	}
}
