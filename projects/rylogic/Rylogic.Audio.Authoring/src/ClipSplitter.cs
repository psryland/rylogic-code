using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace Rylogic.Audio.Authoring;

/// <summary>The settings that control how <see cref="ClipSplitter"/> finds separate sounds and pads them into clips. Times are in seconds.</summary>
public sealed record ClipSplitSettings
{
	/// <summary>Audio quieter than this many decibels below the loudest part of the recording is treated as background.</summary>
	public double RangeDb { get; init; } = 40;

	/// <summary>A sound must be at least this many decibels above the recording's background level. Lower values find quieter sounds.</summary>
	public double MarginDb { get; init; } = 12;

	/// <summary>Louder stretches shorter than this are treated as clicks rather than sounds.</summary>
	public double MinSound { get; init; } = 0.02;

	/// <summary>Sounds separated by less quiet than this are one clip.</summary>
	public double MinGap { get; init; } = 0.5;

	/// <summary>The audio kept before each sound.</summary>
	public double Lead { get; init; } = 0.01;

	/// <summary>The audio kept after each sound, unless the next clip starts first.</summary>
	public double Tail { get; init; } = 0.5;

	/// <summary>Throw <see cref="InvalidOperationException"/> when a setting is outside its valid range.</summary>
	public void Validate()
	{
		// Each setting is a level difference or a duration, so none can be negative, and a zero range would treat everything as background
		if (!(RangeDb > 0))
			throw new InvalidOperationException("The split range must be more than 0 dB.");
		if (!(MarginDb >= 0) || !(MinSound >= 0) || !(MinGap >= 0) || !(Lead >= 0) || !(Tail >= 0))
			throw new InvalidOperationException("The split settings cannot be negative.");
	}
}

/// <summary>The sounds that <see cref="ClipSplitter.Find(double[], double, ClipSplitSettings)"/> found, and the levels it used to find them, in decibels.</summary>
/// <param name="Peak">The loudest window level.</param>
/// <param name="Floor">The background level of the recording.</param>
/// <param name="Threshold">Windows louder than this hold sound.</param>
/// <param name="Clips">The start and end time of each clip in seconds, in time order.</param>
public sealed record ClipSplit(double Peak, double Floor, double Threshold, List<(double start, double end)> Clips);

/// <summary>
/// Finds the separate sounds in a recording of several, such as a series of hits, and the clip of the recording that holds each one. A sound is a
/// stretch of audio that is clearly louder than the recording's background. See <see cref="ClipSplitSettings"/> for the settings that control this.
/// </summary>
public static class ClipSplitter
{
	/// <summary>The length of each loudness measurement, in seconds.</summary>
	public const double Window = 0.01;

	/// <summary>The clips of 'audio' that each hold one sound; see <see cref="Find(double[], double, ClipSplitSettings)"/>.</summary>
	public static List<(double start, double end)> Find(AudioBuffer audio, ClipSplitSettings settings)
	{
		return Find(Levels(audio), audio.Seconds, settings).Clips;
	}

	/// <summary>The loudness of each <see cref="Window"/> of 'audio' in decibels relative to full scale. The last window may be partial.</summary>
	public static double[] Levels(AudioBuffer audio)
	{
		// Combine channels by power so that out-of-phase channels do not cancel
		var window_frames = (int)Math.Round(Window * AudioBuffer.SampleRate);
		var windows = (audio.Frames + window_frames - 1) / window_frames;
		var level = new double[windows];
		for (int w = 0; w != windows; ++w)
		{
			// Mean power over the window's samples, with a tiny offset so silence has a finite level
			var beg = w * window_frames * audio.Channels;
			var end = Math.Min(audio.Frames, (w + 1) * window_frames) * audio.Channels;
			var sum = 0.0;
			for (int i = beg; i != end; ++i)
				sum += (double)audio.Samples[i] * audio.Samples[i];

			level[w] = 10 * Math.Log10(sum / (end - beg) + 1e-20);
		}
		return level;
	}

	/// <summary>
	/// Find the sounds in a recording of 'seconds' length whose window levels are 'levels' (see <see cref="Levels"/>). Each clip starts
	/// 'settings.Lead' before its sound, limited by the preceding sound's end, and ends 'settings.Tail' after it, but never overlaps the next clip's lead
	/// or extends past the recording. Sounds separated by less than 'settings.MinGap' are one clip. Finds no clips when no sound is clearly louder than the background.
	/// </summary>
	/// <exception cref="InvalidDataException">A window level is not finite.</exception>
	public static ClipSplit Find(double[] levels, double seconds, ClipSplitSettings settings)
	{
		// An empty recording has no sounds
		var windows = levels.Length;
		if (windows == 0)
			return new ClipSplit(0, 0, 0, []);

		// A window holds sound when it is within 'RangeDb' of the peak and clearly above the background. The background is a low percentile
		// of the window levels, because most of a recording of separate sounds is the quiet between them.
		var peak = double.NegativeInfinity;
		foreach (var level in levels)
		{
			// Decoded floating-point audio can contain non-finite samples, which cannot define a threshold or an advancing sound scan.
			if (!double.IsFinite(level))
				throw new InvalidDataException("Cannot split audio with non-finite window levels.");

			peak = Math.Max(peak, level);
		}
		var floor = levels.Order().ElementAt(windows / 10);
		var threshold = Math.Max(peak - settings.RangeDb, floor + settings.MarginDb);

		// Find the runs of loud windows, joining runs whose gap is shorter than the minimum gap
		var sounds = new List<(int beg, int end)>();
		for (int w = 0; w != windows;)
		{
			// Skip quiet windows, then take the run of loud ones
			if (levels[w] <= threshold)
			{
				++w;
				continue;
			}
			var beg = w;
			while (w != windows && levels[w] > threshold)
				++w;

			// A click cannot become a sound by joining another run, or bridge the quiet between real sounds
			if ((w - beg) * Window < settings.MinSound)
				continue;

			if (sounds.Count != 0 && (beg - sounds[^1].end) * Window < settings.MinGap)
				sounds[^1] = (sounds[^1].beg, w);
			else
				sounds.Add((beg, w));
		}

		// Pad each sound with its lead and tail, limited by the recording and the next clip's lead
		var clips = new List<(double start, double end)>(sounds.Count);
		for (int i = 0; i != sounds.Count; ++i)
		{
			// Padding may fill a gap, but must never cut into either sound
			var start = Math.Max(i != 0 ? sounds[i - 1].end * Window : 0, sounds[i].beg * Window - settings.Lead);
			var end = Math.Min(seconds, sounds[i].end * Window + settings.Tail);
			if (i + 1 != sounds.Count)
				end = Math.Min(end, Math.Max(sounds[i].end * Window, sounds[i + 1].beg * Window - settings.Lead));

			clips.Add((start, end));
		}
		return new ClipSplit(peak, floor, threshold, clips);
	}
}