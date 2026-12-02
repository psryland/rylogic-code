using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace Rylogic.Audio.Authoring;

/// <summary>
/// Applies a recipe to decoded original audio. Rendering is a pure function of the original samples and the enabled steps, so the same inputs always
/// give identical output on any run, whether for preview, live update or cooking.
/// </summary>
public static class RecipeRenderer
{
	/// <summary>Identifies the renderer's behaviour. Changing any step's processing must change this, so that every cached render is rebuilt.</summary>
	public const string PreparationVersion = "rylogic-audio-prep-1";

	/// <summary>The crossfade used to join the two sides of a cut, in seconds.</summary>
	public const double CutCrossfadeSeconds = 0.010;

	/// <summary>
	/// Render 'recipe' applied to 'original'. 'inputs' holds the decoded original of every source the recipe's mix steps add, by source ID (see
	/// <see cref="InputSources"/>). No buffer is modified. Throws <see cref="InvalidDataException"/> naming the bad step.
	/// </summary>
	public static AudioBuffer Render(AudioBuffer original, IReadOnlyList<RecipeStep> recipe, IReadOnlyDictionary<string, AudioBuffer>? inputs = null)
	{
		// Each enabled step transforms the result of the previous one; bypassed steps are skipped entirely
		var buffer = original.Clone();
		for (int i = 0; i != recipe.Count; ++i)
		{
			var step = recipe[i];
			if (step.Bypass)
				continue;

			try
			{
				// A loop region is a frame index, so steps that change the length cannot follow it. Other steps keep it.
				var loop_start = buffer.LoopStart;
				if (loop_start is not null && ChangesLength(step.Step))
					throw new InvalidDataException("This step changes the sound's length, so it must come before the loop step that sets a loop start.");

				buffer = Apply(buffer, step, inputs);
				if (loop_start is not null && buffer.LoopStart is null)
					buffer = new AudioBuffer(buffer.Samples, buffer.Channels, loop_start);
			}
			catch (InvalidDataException ex)
			{
				throw new InvalidDataException($"Step {i + 1} ({step.Step}): {ex.Message}", ex);
			}
		}
		return buffer;
	}

	/// <summary>
	/// The recording of a variant: the part of 'original' that 'clip' selects, or 'original' itself when 'clip' is null. Throws
	/// <see cref="InvalidDataException"/> when the clip is not inside the original.
	/// </summary>
	public static AudioBuffer Clip(AudioBuffer original, ClipRange? clip)
	{
		// A clip that reaches past the end would silently shorten, so it is refused instead
		if (clip == null)
			return original;
		if (!double.IsFinite(clip.Start) || !double.IsFinite(clip.End) || clip.Start < 0 || clip.End <= clip.Start)
			throw new InvalidDataException("The clip must have finite times, with 0 <= start < end.");
		if (Math.Round(clip.End * AudioBuffer.SampleRate) > original.Frames)
			throw new InvalidDataException(FormattableString.Invariant($"The clip ends at {clip.End:0.###} s, after the end of the {original.Seconds:0.###} s original."));

		var start = original.FrameAt(clip.Start);
		var end = original.FrameAt(clip.End);
		if (end <= start)
			throw new InvalidDataException("The clip is shorter than one sample.");

		return Slice(original, start, end);
	}

	/// <summary>
	/// The source IDs of the originals the enabled mix steps of 'recipe' add, each once, in recipe order. Throws <see cref="InvalidDataException"/> for
	/// an input whose original has not been imported.
	/// </summary>
	public static IReadOnlyList<string> InputSources(IReadOnlyList<RecipeStep> recipe)
	{
		// Bypassed steps need nothing, so a missing input does not stop the rest of the recipe from rendering
		var sources = new List<string>();
		foreach (var input in recipe.Where(x => !x.Bypass).SelectMany(x => x.Inputs ?? []))
		{
			var source = input.Source ?? throw NotReady(input);
			if (!sources.Contains(source))
				sources.Add(source);
		}
		return sources;
	}

	/// <summary>The error for mix input 'input', which has no imported original.</summary>
	private static InvalidDataException NotReady(MixInput input)
	{
		// An input added on the page has no recording until one is picked
		return input.Origin.Length == 0
			? new InvalidDataException("Pick a recording for each mix input.")
			: new InvalidDataException($"The mix input '{input.Origin}' has not been imported yet.");
	}

	/// <summary>True if a step of kind 'step' can change the number of frames.</summary>
	private static bool ChangesLength(ERecipeStep step)
	{
		switch (step)
		{
			case ERecipeStep.Trim:
			case ERecipeStep.Cut:
			case ERecipeStep.Loop:
			case ERecipeStep.Mix:
			{
				return true;
			}
			case ERecipeStep.FadeIn:
			case ERecipeStep.FadeOut:
			case ERecipeStep.Gain:
			case ERecipeStep.Loudness:
			case ERecipeStep.HighPass:
			case ERecipeStep.LowPass:
			case ERecipeStep.Eq:
			case ERecipeStep.Denoise:
			{
				return false;
			}
			default:
			{
				throw new InvalidDataException($"Unknown step '{step}'.");
			}
		}
	}

	/// <summary>Apply one step.</summary>
	private static AudioBuffer Apply(AudioBuffer buffer, RecipeStep step, IReadOnlyDictionary<string, AudioBuffer>? inputs)
	{
		switch (step.Step)
		{
			case ERecipeStep.Trim:
			{
				// Keep the region; an unset end means the end of the sound
				var start = buffer.FrameAt(NonNegative(step.Start, "start"));
				var end = step.End is double end_s ? buffer.FrameAt(end_s) : buffer.Frames;
				if (end <= start)
					throw new InvalidDataException("The trim keeps nothing; 'end' must be after 'start'.");

				return Slice(buffer, start, end);
			}
			case ERecipeStep.Cut:
			{
				var start = buffer.FrameAt(NonNegative(step.Start, "start"));
				var end = buffer.FrameAt(Required(step.End, "end"));
				if (end <= start)
					throw new InvalidDataException("'end' must be after 'start'.");

				return Cut(buffer, start, end);
			}
			case ERecipeStep.FadeIn:
			{
				Fade(buffer, Positive(step.Duration, "duration"), step.Curve ?? EFadeCurve.Sine, fade_in: true);
				return buffer;
			}
			case ERecipeStep.FadeOut:
			{
				Fade(buffer, Positive(step.Duration, "duration"), step.Curve ?? EFadeCurve.Sine, fade_in: false);
				return buffer;
			}
			case ERecipeStep.Gain:
			{
				Scale(buffer, DbToLinear(Required(step.Db, "db")));
				return buffer;
			}
			case ERecipeStep.Loudness:
			{
				// The gain is measured from the audio reaching this step, then applied as one static gain
				var target = Required(step.Lufs, "lufs");
				var measured = LoudnessMeter.Integrated(buffer);
				if (double.IsNegativeInfinity(measured))
					throw new InvalidDataException("The audio is silent, so its loudness cannot be matched.");

				Scale(buffer, DbToLinear(target - measured));
				return buffer;
			}
			case ERecipeStep.HighPass:
			case ERecipeStep.LowPass:
			{
				// A slope of 12n dB per octave is an order-2n Butterworth filter, made from n second-order sections
				var frequency = Frequency(step.Frequency);
				var slope = step.Slope ?? 12;
				if (slope is not (12 or 24 or 36 or 48))
					throw new InvalidDataException("'slope' must be 12, 24, 36 or 48 dB per octave.");

				var sections = slope / 12;
				for (int k = 1; k <= sections; ++k)
				{
					var q = 1.0 / (2.0 * Math.Cos(Math.PI * (2 * k - 1) / (4.0 * sections)));
					var biquad = step.Step == ERecipeStep.HighPass ? Biquad.HighPass(frequency, q) : Biquad.LowPass(frequency, q);
					biquad.Process(buffer);
				}
				return buffer;
			}
			case ERecipeStep.Eq:
			{
				var q = Positive(step.Q, "q");
				Biquad.Peaking(Frequency(step.Frequency), Required(step.Db, "db"), q).Process(buffer);
				return buffer;
			}
			case ERecipeStep.Denoise:
			{
				// The noise section is located in the audio reaching this step, and must hold at least one analysis window
				var start = buffer.FrameAt(NonNegative(step.Start, "start"));
				var end = buffer.FrameAt(Required(step.End, "end"));
				if (end - start < Denoiser.WindowFrames)
					throw new InvalidDataException($"The noise section must lie within the sound and be at least {(double)Denoiser.WindowFrames / AudioBuffer.SampleRate:0.###} s long.");

				return Denoiser.Process(buffer, start, end, Positive(step.Db, "db"));
			}
			case ERecipeStep.Loop:
			{
				// Without a start the whole sound loops; with one, the sound keeps its length and only the region from the start to the end loops
				var length = buffer.FrameAt(Positive(step.Duration, "duration"));
				if (step.Start is not double start_s)
				{
					if (length == 0 || length > buffer.Frames / 2)
						throw new InvalidDataException("The loop crossfade must be at least one sample and at most half the sound's length.");

					return Loop(buffer, length);
				}

				var start = buffer.FrameAt(NonNegative(start_s, "start"));
				if (length == 0 || length > start || length > (buffer.Frames - start) / 2)
					throw new InvalidDataException("The loop crossfade must be at least one sample, no longer than the audio before 'start', and at most half the loop's length.");

				return LoopRegion(buffer, start, length);
			}
			case ERecipeStep.Mix:
			{
				// The audio so far is the first part; each input joins from its start point, which must leave some of it to hear
				var parts = new List<MixPart> { new(buffer, 0, DbToLinear(Required(step.Db, "db"))) };
				foreach (var input in step.Inputs ?? [])
				{
					var source = input.Source ?? throw NotReady(input);
					var audio = inputs?.GetValueOrDefault(source) ?? throw new InvalidDataException($"The mix input '{input.Origin}' was not provided.");
					var start = audio.FrameAt(NonNegative(input.Start, "start"));
					if (start == audio.Frames)
						throw new InvalidDataException($"The mix input '{input.Origin}' starts at or after its end ({audio.Seconds:0.###} s).");

					parts.Add(new MixPart(audio, start, DbToLinear(Required(input.Db, "db"))));
				}
				if (parts.Count == 1)
					throw new InvalidDataException("Add at least one recording to mix.");

				return Mix(parts);
			}
			default:
			{
				throw new InvalidDataException($"Unknown step '{step.Step}'.");
			}
		}
	}

	/// <summary>Frames 'start' to 'end'.</summary>
	private static AudioBuffer Slice(AudioBuffer buffer, int start, int end)
	{
		var channels = buffer.Channels;
		return new AudioBuffer(buffer.Samples[(start * channels)..(end * channels)], channels);
	}

	/// <summary>Remove frames 'start' to 'end', overlapping the two sides with an equal-power crossfade so the join has no click.</summary>
	private static AudioBuffer Cut(AudioBuffer buffer, int start, int end)
	{
		// The crossfade cannot be longer than the audio on either side of the cut
		var channels = buffer.Channels;
		var frames = buffer.Frames;
		var xfade = Math.Min((int)Math.Round(CutCrossfadeSeconds * AudioBuffer.SampleRate), Math.Min(start, frames - end));
		var output = new float[(start + (frames - end) - xfade) * channels];

		// The head runs up to the crossfade, the overlap blends the head's end into the tail's start, then the tail continues
		var src = buffer.Samples;
		Array.Copy(src, 0, output, 0, (start - xfade) * channels);
		for (int i = 0; i != xfade; ++i)
		{
			var t = (i + 0.5) / xfade;
			var fade_out = Math.Cos(t * Math.PI / 2);
			var fade_in = Math.Sin(t * Math.PI / 2);
			for (int c = 0; c != channels; ++c)
			{
				var head = src[(start - xfade + i) * channels + c];
				var tail = src[(end + i) * channels + c];
				output[(start - xfade + i) * channels + c] = (float)(head * fade_out + tail * fade_in);
			}
		}
		Array.Copy(src, (end + xfade) * channels, output, start * channels, (frames - end - xfade) * channels);
		return new AudioBuffer(output, channels);
	}

	/// <summary>Fade the start in from silence, or the end out to silence, over 'seconds'.</summary>
	private static void Fade(AudioBuffer buffer, double seconds, EFadeCurve curve, bool fade_in)
	{
		// 't' runs from 0 at the silent end to 1 where the fade meets full level
		var length = Math.Min(buffer.FrameAt(seconds), buffer.Frames);
		var channels = buffer.Channels;
		for (int i = 0; i != length; ++i)
		{
			var t = (double)i / length;
			var gain = curve switch
			{
				EFadeCurve.Linear => t,
				EFadeCurve.Sine => Math.Sin(t * Math.PI / 2),
				_ => throw new InvalidDataException($"Unknown fade curve '{curve}'."),
			};
			var frame = fade_in ? i : buffer.Frames - 1 - i;
			for (int c = 0; c != channels; ++c)
				buffer.Samples[frame * channels + c] = (float)(buffer.Samples[frame * channels + c] * gain);
		}
	}

	/// <summary>
	/// Crossfade the last 'length' frames into the first 'length' frames and drop them. The result's last frame is followed, when looped, by what
	/// originally followed it, so the seam is continuous.
	/// </summary>
	private static AudioBuffer Loop(AudioBuffer buffer, int length)
	{
		// At the start the tail dominates (continuing from the end of the result); by the end of the overlap only the head remains
		var channels = buffer.Channels;
		var frames = buffer.Frames - length;
		var src = buffer.Samples;
		var output = src[..(frames * channels)];
		for (int i = 0; i != length; ++i)
		{
			var t = (double)i / length;
			var head_gain = Math.Sin(t * Math.PI / 2);
			var tail_gain = Math.Cos(t * Math.PI / 2);
			for (int c = 0; c != channels; ++c)
				output[i * channels + c] = (float)(src[i * channels + c] * head_gain + src[(frames + i) * channels + c] * tail_gain);
		}
		return new AudioBuffer(output, channels);
	}

	/// <summary>
	/// Make the region from frame 'start' to the end loop seamlessly, keeping the sound's length. The last 'length' frames crossfade into the
	/// 'length' frames before 'start', so the last frame is followed, when the region repeats, by what originally followed its partner.
	/// </summary>
	private static AudioBuffer LoopRegion(AudioBuffer buffer, int start, int length)
	{
		// At the start of the overlap the end dominates (continuing from the frame before it); by its end only the audio before 'start' remains
		var channels = buffer.Channels;
		var frames = buffer.Frames;
		var src = buffer.Samples;
		var output = (float[])src.Clone();
		for (int i = 0; i != length; ++i)
		{
			var t = (double)i / length;
			var end_gain = Math.Cos(t * Math.PI / 2);
			var lead_gain = Math.Sin(t * Math.PI / 2);
			for (int c = 0; c != channels; ++c)
				output[(frames - length + i) * channels + c] = (float)(src[(frames - length + i) * channels + c] * end_gain + src[(start - length + i) * channels + c] * lead_gain);
		}
		return new AudioBuffer(output, channels, start);
	}

	/// <summary>One part of a mix: 'audio' from frame 'start', scaled by 'gain'.</summary>
	private readonly record struct MixPart(AudioBuffer Audio, int Start, double Gain);

	/// <summary>Sum 'parts', stopping at the end of the shortest. The result is stereo if any part is; a mono part is heard equally on both channels.</summary>
	private static AudioBuffer Mix(IReadOnlyList<MixPart> parts)
	{
		// Every part has at least one frame from its start, so the result is never empty
		var frames = parts.Min(x => x.Audio.Frames - x.Start);
		var channels = parts.Max(x => x.Audio.Channels);
		var output = new float[frames * channels];
		foreach (var part in parts)
		{
			// A mono part reads its only channel for every output channel
			var src = part.Audio.Samples;
			var src_channels = part.Audio.Channels;
			for (int i = 0; i != frames; ++i)
			{
				var frame = (part.Start + i) * src_channels;
				for (int c = 0; c != channels; ++c)
					output[i * channels + c] += (float)(src[frame + Math.Min(c, src_channels - 1)] * part.Gain);
			}
		}
		return new AudioBuffer(output, channels);
	}

	/// <summary>Multiply every sample by 'gain'.</summary>
	private static void Scale(AudioBuffer buffer, double gain)
	{
		var samples = buffer.Samples;
		for (int i = 0; i != samples.Length; ++i)
			samples[i] = (float)(samples[i] * gain);
	}

	/// <summary>Convert decibels to a linear amplitude factor.</summary>
	public static double DbToLinear(double db)
	{
		return Math.Pow(10.0, db / 20.0);
	}

	/// <summary>A required parameter.</summary>
	private static double Required(double? value, string name)
	{
		return value is double v && double.IsFinite(v) ? v : throw new InvalidDataException($"'{name}' must be set to a finite number.");
	}

	/// <summary>A required, non-negative parameter.</summary>
	private static double NonNegative(double? value, string name)
	{
		return Required(value, name) is var v && v >= 0 ? v : throw new InvalidDataException($"'{name}' must not be negative.");
	}

	/// <summary>A required, positive parameter.</summary>
	private static double Positive(double? value, string name)
	{
		return Required(value, name) is var v && v > 0 ? v : throw new InvalidDataException($"'{name}' must be positive.");
	}

	/// <summary>A filter frequency, which must be between 0 and the Nyquist frequency.</summary>
	private static double Frequency(double? value)
	{
		return Positive(value, "frequency") is var f && f < AudioBuffer.SampleRate / 2.0 ? f : throw new InvalidDataException($"'frequency' must be below {AudioBuffer.SampleRate / 2} Hz.");
	}
}

/// <summary>A second-order IIR filter section, processed independently on each channel from silence.</summary>
public readonly record struct Biquad(double B0, double B1, double B2, double A1, double A2)
{
	/// <summary>Make a section from coefficients with 'a0' not yet divided out.</summary>
	private static Biquad Normalised(double b0, double b1, double b2, double a0, double a1, double a2)
	{
		return new Biquad(b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0);
	}

	/// <summary>A low-pass section with corner 'frequency' Hz and quality 'q'.</summary>
	public static Biquad LowPass(double frequency, double q)
	{
		var (cos, alpha) = Prewarp(frequency, q);
		return Normalised((1 - cos) / 2, 1 - cos, (1 - cos) / 2, 1 + alpha, -2 * cos, 1 - alpha);
	}

	/// <summary>A high-pass section with corner 'frequency' Hz and quality 'q'.</summary>
	public static Biquad HighPass(double frequency, double q)
	{
		var (cos, alpha) = Prewarp(frequency, q);
		return Normalised((1 + cos) / 2, -(1 + cos), (1 + cos) / 2, 1 + alpha, -2 * cos, 1 - alpha);
	}

	/// <summary>A peaking section that changes the level by 'db' around 'frequency' Hz with bandwidth 'q'.</summary>
	public static Biquad Peaking(double frequency, double db, double q)
	{
		var (cos, alpha) = Prewarp(frequency, q);
		var a = Math.Pow(10.0, db / 40.0);
		return Normalised(1 + alpha * a, -2 * cos, 1 - alpha * a, 1 + alpha / a, -2 * cos, 1 - alpha / a);
	}

	/// <summary>The shared terms of the standard audio-EQ section formulas.</summary>
	private static (double cos, double alpha) Prewarp(double frequency, double q)
	{
		var w0 = 2 * Math.PI * frequency / AudioBuffer.SampleRate;
		return (Math.Cos(w0), Math.Sin(w0) / (2 * q));
	}

	/// <summary>Filter every channel of 'buffer' in place.</summary>
	public void Process(AudioBuffer buffer)
	{
		// State is kept in double precision so long filters do not drift
		var channels = buffer.Channels;
		var samples = buffer.Samples;
		for (int c = 0; c != channels; ++c)
		{
			double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
			for (int i = c; i < samples.Length; i += channels)
			{
				double x0 = samples[i];
				var y0 = B0 * x0 + B1 * x1 + B2 * x2 - A1 * y1 - A2 * y2;
				x2 = x1; x1 = x0;
				y2 = y1; y1 = y0;
				samples[i] = (float)y0;
			}
		}
	}
}

/// <summary>Measures loudness as specified by ITU-R BS.1770: K-weighted, gated, integrated over the whole sound, in LUFS.</summary>
public static class LoudnessMeter
{
	/// <summary>The integrated loudness of 'buffer' in LUFS, or negative infinity for silence.</summary>
	public static double Integrated(AudioBuffer buffer)
	{
		// K-weighting is a high-frequency shelf followed by a low-cut, with the standard 48 kHz coefficients
		var weighted = buffer.Clone();
		new Biquad(1.53512485958697, -2.69169618940638, 1.19839281085285, -1.69065929318241, 0.73248077421585).Process(weighted);
		new Biquad(1.0, -2.0, 1.0, -1.99004745483398, 0.99007225036621).Process(weighted);

		// Mean-square power of overlapping 400 ms blocks every 100 ms, summed over channels; a sound shorter than a block is one block
		var block = Math.Min(AudioBuffer.SampleRate * 4 / 10, weighted.Frames);
		var hop = AudioBuffer.SampleRate / 10;
		var powers = new List<double>();
		for (var start = 0; block > 0 && start + block <= weighted.Frames; start += hop)
		{
			var sum = 0.0;
			for (int i = start * weighted.Channels, end = (start + block) * weighted.Channels; i != end; ++i)
				sum += (double)weighted.Samples[i] * weighted.Samples[i];

			powers.Add(sum / block);
		}

		// The absolute gate drops silence, then the relative gate drops blocks 10 LU quieter than the remaining average
		var absolute = powers.FindAll(p => Lufs(p) > -70.0);
		if (absolute.Count == 0)
			return double.NegativeInfinity;

		var relative_threshold = Lufs(Average(absolute)) - 10.0;
		var gated = absolute.FindAll(p => Lufs(p) > relative_threshold);
		return Lufs(Average(gated));
	}

	/// <summary>Convert a block power to LUFS.</summary>
	private static double Lufs(double power)
	{
		return -0.691 + 10.0 * Math.Log10(power);
	}

	/// <summary>The mean of 'values'.</summary>
	private static double Average(List<double> values)
	{
		var sum = 0.0;
		foreach (var value in values)
			sum += value;

		return sum / values.Count;
	}
}
