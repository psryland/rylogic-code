using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace Rylogic.Audio.Authoring;

/// <summary>A change to the set of sound IDs that code which names sounds may need to follow.</summary>
public enum ESoundChange
{
	/// <summary>A sound was added to the catalog.</summary>
	Added,

	/// <summary>A sound's ID changed from 'Id' to 'NewId'.</summary>
	Renamed,

	/// <summary>A sound was removed from the catalog.</summary>
	Deleted,
}

/// <summary>One logged sound ID change. 'NewId' is set only for <see cref="ESoundChange.Renamed"/>.</summary>
public sealed record SoundChangeEntry
{
	/// <summary>When the change was made, in UTC.</summary>
	public required DateTimeOffset Time { get; init; }

	/// <summary>The kind of change.</summary>
	public required ESoundChange Change { get; init; }

	/// <summary>The sound ID the change applies to; for a rename, the old ID.</summary>
	public required string Id { get; init; }

	/// <summary>The new ID of a renamed sound.</summary>
	public string? NewId { get; init; }
}

/// <summary>
/// A version-controlled log of sound ID changes made in the authoring tools, so that whoever maintains the project's code can see which sounds were
/// added, renamed or deleted and update the code that names them. The log is a folder with one file per change. The tools only create new files and
/// never change existing ones; the reader acknowledges a change by deleting its file. Because each writer touches different files, the tools and the
/// reader can work at the same time without losing each other's changes.
/// </summary>
public static class SoundChangeLog
{
	/// <summary>The instruction written in each change file, so a reader that opens one knows how to use it.</summary>
	public const string Note = "A sound ID change made in the audio authoring tool. Update the code that names this sound ID, then delete this file.";

	/// <summary>The JSON shape of one change file.</summary>
	private sealed class FileData
	{
		public int Schema { get; set; } = 1;
		public string Note { get; set; } = SoundChangeLog.Note;
		public required SoundChangeEntry Entry { get; set; }
	}

	/// <summary>The change files in the log folder 'folder', oldest first. A missing folder is an empty log.</summary>
	private static IEnumerable<string> Files(string folder)
	{
		// File names start with the UTC time of the change, so name order is time order. Temporary files from atomic writes end in '.tmp' and are skipped.
		if (!Directory.Exists(folder))
			return [];

		return Directory.EnumerateFiles(folder, "*.json").Order(StringComparer.Ordinal);
	}

	/// <summary>The number of unhandled changes in the log folder 'folder'. Counts files without reading them.</summary>
	public static int Count(string folder)
	{
		// The folder may be deleted while it is listed, once every change is handled
		try
		{
			return Files(folder).Count();
		}
		catch (DirectoryNotFoundException)
		{
			return 0;
		}
	}

	/// <summary>The entries in the log folder 'folder', oldest first. A missing folder is an empty log.</summary>
	public static IReadOnlyList<SoundChangeEntry> Read(string folder)
	{
		// The reader deletes files as it handles them, possibly while the tool runs, so a file or the folder may vanish while it is read
		var entries = new List<SoundChangeEntry>();
		try
		{
			foreach (var path in Files(folder))
			{
				// Skip a change that was handled after the folder was listed
				FileData data;
				try
				{
					data = AuthoringJson.Read<FileData>(path);
				}
				catch (FileNotFoundException)
				{
					continue;
				}
				if (data.Schema != 1)
					throw new InvalidDataException($"'{path}' must be a schema 1 sound change.");

				entries.Add(data.Entry);
			}
		}
		catch (DirectoryNotFoundException)
		{
			return [];
		}
		return entries;
	}

	/// <summary>Add 'entry' to the log folder 'folder' as a new file, creating the folder if needed. Existing changes are not read or changed.</summary>
	public static void Append(string folder, SoundChangeEntry entry)
	{
		// The time prefix orders the files, and the GUID keeps names unique when two changes share a time
		var name = $"{entry.Time.UtcDateTime:yyyyMMdd'T'HHmmssfffffff'Z'}-{Guid.NewGuid():N}.json";
		AuthoringJson.Write(Path.Combine(folder, name), new FileData { Entry = entry });
	}
}