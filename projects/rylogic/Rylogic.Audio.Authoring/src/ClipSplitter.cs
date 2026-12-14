using System;
using System.Collections.Generic;
using System.Linq;

namespace Rylogic.Audio.Authoring;

/// <summary>
/// Finds the separate sounds in a recording of several, such as a series of hits, and the clip of the recording that holds each one. A sound is a
/// stretch of audio that is clearly louder than the recording's background. Sounds separated by less than the clip tail join into one clip.
/// </summary>
public static class ClipSplitter
{
	/// <summary>The length of each loudness measurement, in seconds.</summary>
	public const double Window = 0.01;

	/// <summary>Audio quieter than this many decibels below the loudest part of the recording is treated as background.</summary>
	public const double RangeDb = 40;

	/// <summary>A sound must be at least this many decibels above the recording's background level.</summary>
	public const double FloorMarginDb = 12;

	/// <summary>Louder stretches shorter than this, in seconds, are treated as clicks rather than sounds.</summary>
	public const double MinSound = 0.02;

	/// <summary>
	/// The clips of 'audio' that each hold one sound, as start and end times in seconds, in time order. Each clip starts 'lead' seconds before its
	/// sound and ends 'tail' seconds after it, but never overlaps the lead of the next clip or extends past the recording. Sounds separated by
	/// less than 'tail' seconds are one clip. Returns no clips when the recording has no sound clearly louder than its background.
	/// </summary>
	public static List<(double start, double end)> Find(AudioBuffer audio, double lead = 0.01, double tail = 0.5)
	{
		// Measure the loudness of each window, combining channels by power so that out-of-phase channels do not cancel
		var window_frames = (int)Math.Round(Window * AudioBuffer.SampleRate);
		var windows = (audio.Frames + window_frames - 1) / window_frames;
		if (windows == 0)
			return [];

		var level = new double[windows];
		for (int w = 0; w != windows; ++w)
		{
			// The last window may be partial
			var beg = w * window_frames * audio.Channels;
			var end = Math.Min(audio.Frames, (w + 1) * window_frames) * audio.Channels;
			var sum = 0.0;
			for (int i = beg; i != end; ++i)
				sum += (double)audio.Samples[i] * audio.Samples[i];

			level[w] = 10 * Math.Log10(sum / (end - beg) + 1e-20);
		}

		// A window holds sound when it is within 'RangeDb' of the peak and clearly above the background. The background is a low percentile
		// of the window levels, because most of a recording of separate sounds is the quiet between them.
		var peak = level.Max();
		var floor = level.Order().ElementAt(windows / 10);
		var threshold = Math.Max(peak - RangeDb, floor + FloorMarginDb);

		// Find the runs of loud windows, joining runs whose gap is shorter than the tail because the tail would join them anyway
		var sounds = new List<(int beg, int end)>();
		for (int w = 0; w != windows;)
		{
			// Skip quiet windows, then take the run of loud ones
			if (level[w] <= threshold)
			{
				++w;
				continue;
			}
			var beg = w;
			while (w != windows && level[w] > threshold)
				++w;

			if (sounds.Count != 0 && (beg - sounds[^1].end) * Window < tail)
				sounds[^1] = (sounds[^1].beg, w);
			else
				sounds.Add((beg, w));
		}
		sounds.RemoveAll(x => (x.end - x.beg) * Window < MinSound);

		// Pad each sound with its lead and tail, limited by the recording and the next clip's lead
		var clips = new List<(double start, double end)>(sounds.Count);
		for (int i = 0; i != sounds.Count; ++i)
		{
			var start = Math.Max(0, sounds[i].beg * Window - lead);
			var end = Math.Min(audio.Seconds, sounds[i].end * Window + tail);
			if (i + 1 != sounds.Count)
				end = Math.Min(end, sounds[i + 1].beg * Window - lead);

			clips.Add((start, end));
		}
		return clips;
	}
}
